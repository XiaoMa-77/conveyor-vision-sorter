"""Python replacement for the supplied conveyor test_server.py.

GPIO is owned by one 100 Hz loop. NDJSON network traffic is bounded and never
waits for a sensor or a motor operation. Run only on the conveyor Raspberry Pi.
"""

import argparse
from dataclasses import dataclass, field
import json
import math
import selectors
import socket
import time

from .belt import BeltController


PIN_PROFILES = {
    "run_py": {"direction": 35, "start": 32, "stop": 33},
    "test_server_py": {"direction": 32, "start": 33, "stop": 35},
}


@dataclass(eq=False)
class Peer:
    sock: socket.socket
    incoming: bytes = b""
    outgoing: bytes = b""
    expired: bool = False
    last_heartbeat: float = 0.0
    last_id: int = 0
    cache: dict[int, bytes] = field(default_factory=dict)


def serve(bind: str, port: int, profile: str, *, dead_time: float = 0.3,
          debounce: float = 0.03, heartbeat_timeout: float = 0.6, gpio=None, stop_event=None, ready=None) -> None:
    if not math.isfinite(heartbeat_timeout) or heartbeat_timeout <= 0:
        raise ValueError("positive finite heartbeat timeout required")
    if gpio is None:
        import RPi.GPIO as gpio
    pins = PIN_PROFILES[profile]
    belt = BeltController(dead_time=dead_time, debounce=debounce)
    selector = selectors.DefaultSelector()
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    peers: set[Peer] = set()
    owner: Peer | None = None
    previous_direction = 0
    selected_direction = 1
    gpio.setmode(gpio.BOARD)
    inputs = [pins["direction"], pins["start"], pins["stop"], 38, 40, 26]
    outputs = [19, 21, 23, 24]
    gpio.setup(inputs, gpio.IN, pull_up_down=gpio.PUD_UP)
    gpio.setup(outputs, gpio.OUT, initial=gpio.LOW)
    # Physical buttons need debounce too; estop/stop bypass it.
    from .belt import DebouncedInput
    start_button, direction_button = DebouncedInput(debounce), DebouncedInput(debounce)
    old_start = old_direction = False
    qualified_at = time.monotonic() + max(0.1, debounce + 0.02)

    def close_peer(peer: Peer) -> None:
        nonlocal owner
        if peer is owner:
            belt.stop("network controller disconnected")
            owner = None
        selector.unregister(peer.sock)
        peer.sock.close()
        peers.discard(peer)

    def dispatch(peer: Peer, request: dict, now: float) -> bytes:
        nonlocal owner, selected_direction
        req_id = request.get("id")
        if type(req_id) is not int or req_id <= 0:
            raise ValueError("positive integer request id required")
        if req_id in peer.cache:
            return peer.cache[req_id]
        if req_id <= peer.last_id:
            raise ValueError("request id must increase")
        peer.last_id = req_id
        try:
            action = request.get("action")
            if action == "status":
                if peer is owner:
                    peer.last_heartbeat = now
            elif action == "stop":
                belt.stop("network stop")
                owner = None
            elif action in ("start", "reset"):
                if peer.expired:
                    raise RuntimeError("expired lease; reconnect before commanding motion")
                if owner is not None and owner is not peer:
                    raise RuntimeError("conveyor owned by another connection")
                if now < qualified_at:
                    raise RuntimeError("startup input qualification in progress")
                if action == "reset":
                    belt.reset()
                else:
                    direction = request.get("direction", 1)
                    belt.start(direction, now)
                    selected_direction = direction
                    owner = peer
                    peer.last_heartbeat = now
            else:
                raise ValueError("action must be status/start/stop/reset")
            result = {"id": req_id, "success": True, "state": belt.status()}
        except (ValueError, RuntimeError) as exc:
            result = {"id": req_id, "success": False, "error": str(exc)}
        response = (json.dumps(result) + "\n").encode()
        peer.cache[req_id] = response
        if len(peer.cache) > 32:
            del peer.cache[min(peer.cache)]
        return response

    try:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((bind, port))
        server.listen(8)
        server.setblocking(False)
        selector.register(server, selectors.EVENT_READ)
        print(f"Python conveyor listening on {bind}:{port}; BOARD profile={profile}", flush=True)
        if ready is not None:
            ready(server.getsockname())
        while stop_event is None or not stop_event.is_set():
            now = time.monotonic()
            belt.tick(now, front=not gpio.input(38), rear=not gpio.input(40),
                      estop=bool(gpio.input(26)), stop=not gpio.input(pins["stop"]),
                      heartbeat_ok=owner is None or now - owner.last_heartbeat <= heartbeat_timeout)
            if owner is not None and now - owner.last_heartbeat > heartbeat_timeout:
                # Keep status readable, but a late packet cannot restart the drive.
                owner.expired = True
                owner.cache.clear()
                owner = None
            start = start_button.update(not gpio.input(pins["start"]), now)
            direction = direction_button.update(not gpio.input(pins["direction"]), now)
            if direction and not old_direction:
                selected_direction = -belt.direction if belt.direction else -selected_direction
                if belt.direction:
                    try:
                        belt.start(selected_direction, now)
                    except RuntimeError:
                        pass
            if start and not old_start and owner is None and now >= qualified_at:
                try:
                    belt.start(selected_direction, now)
                except RuntimeError:
                    pass
            old_start, old_direction = start, direction
            # Process at most one 4 KB receive per peer per scan.
            for key, mask in selector.select(timeout=0):
                if key.fileobj is server:
                    conn, _ = server.accept()
                    conn.setblocking(False)
                    if len(peers) >= 8:
                        conn.close()
                        continue
                    peer = Peer(conn)
                    peers.add(peer)
                    selector.register(conn, selectors.EVENT_READ, peer)
                    continue
                peer = key.data
                try:
                    if mask & selectors.EVENT_READ:
                        chunk = peer.sock.recv(4096)
                        if not chunk:
                            close_peer(peer)
                            continue
                        peer.incoming += chunk
                        if len(peer.incoming) > 4096:
                            raise ValueError("request buffer limit exceeded")
                    # Parse at most eight requests; preserve any remainder.
                    for _ in range(8):
                        if b"\n" not in peer.incoming:
                            break
                        line, peer.incoming = peer.incoming.split(b"\n", 1)
                        request = json.loads(line)
                        if not isinstance(request, dict):
                            raise ValueError("request must be a JSON object")
                        peer.outgoing += dispatch(peer, request, now)
                    if len(peer.outgoing) > 65536:
                        raise ValueError("response backpressure limit exceeded")
                    if peer.outgoing:
                        try:
                            sent = peer.sock.send(peer.outgoing)
                            peer.outgoing = peer.outgoing[sent:]
                        except BlockingIOError:
                            pass
                    selector.modify(peer.sock, selectors.EVENT_READ |
                                    (selectors.EVENT_WRITE if peer.outgoing or b"\n" in peer.incoming else 0), peer)
                except (OSError, ValueError, UnicodeError, TypeError):
                    close_peer(peer)
            forward, reverse = belt.outputs
            if belt.direction != previous_direction:
                # Break both outputs before making either, including at startup.
                gpio.output([23, 24], [gpio.LOW, gpio.LOW])
                if forward:
                    gpio.output(23, gpio.HIGH)
                elif reverse:
                    gpio.output(24, gpio.HIGH)
                previous_direction = belt.direction
            gpio.output([19, 21], [int(forward), int(reverse)])
            time.sleep(0.01)
    finally:
        gpio.output([23, 24, 19, 21], [gpio.LOW] * 4)
        for peer in list(peers):
            peer.sock.close()
        server.close()
        selector.close()
        gpio.cleanup()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--pin-profile", choices=PIN_PROFILES, required=True)
    parser.add_argument("--dead-time", type=float, default=0.3,
                        help="minimum off time, must be validated on the motor drive")
    parser.add_argument("--heartbeat-timeout", type=float, default=0.6)
    parser.add_argument("--debounce", type=float, default=0.03)
    args = parser.parse_args()
    serve(args.bind, args.port, args.pin_profile, dead_time=args.dead_time,
          debounce=args.debounce, heartbeat_timeout=args.heartbeat_timeout)


if __name__ == "__main__":
    main()
