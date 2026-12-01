"""TCP client that talks to Unity's PythonBridge.cs, plus the three port
adapters (camera, telemetry, commander) that share one connection."""
from __future__ import annotations

import logging
import socket
import threading
import time
from typing import Optional

from drone_core.adapters.unity import protocol
from drone_core.domain.models import Frame, MultiFrame, Telemetry, VelocityCommand

log = logging.getLogger(__name__)


class UnityBridge:
    def __init__(self, host: str = "127.0.0.1", port: int = 5555, reconnect_s: float = 1.0):
        self.host, self.port, self.reconnect_s = host, port, reconnect_s
        self._sock: Optional[socket.socket] = None
        self._send_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._frame: Optional[MultiFrame] = None
        self._telem: Optional[Telemetry] = None
        self._link: Optional[dict] = None       # v5: RadioLinkView.cs geometry block
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="unity-bridge", daemon=True)
        self.connected = threading.Event()

    def start(self) -> "UnityBridge":
        self._thread.start()
        return self

    def wait_connected(self, timeout: Optional[float] = None) -> bool:
        return self.connected.wait(timeout)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2.0)
                sock.settimeout(None)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = sock
                self.connected.set()
                log.info("connected to Unity at %s:%d", self.host, self.port)
                while not self._stop.is_set():
                    msg_type, payload = protocol.read_message(sock)
                    if msg_type == protocol.MSG_FRAME:
                        frame, telem = protocol.decode_frame(payload)
                        link = protocol.decode_header(payload).get("link")
                        with self._state_lock:
                            self._frame, self._telem = frame, telem
                            if link is not None:
                                self._link = link
            except (OSError, ConnectionError, ValueError) as e:
                if not self._stop.is_set():
                    log.warning("Unity link: %s — retrying in %.1fs", e, self.reconnect_s)
            finally:
                self.connected.clear()
                if self._sock:
                    try:
                        self._sock.close()
                    except OSError:
                        pass
                    self._sock = None
            self._stop.wait(self.reconnect_s)

    def latest_multi(self) -> Optional[MultiFrame]:
        with self._state_lock:
            return self._frame

    def latest_frame(self) -> Optional[Frame]:
        m = self.latest_multi()
        return None if m is None else m.primary

    def latest_telemetry(self) -> Optional[Telemetry]:
        with self._state_lock:
            return self._telem

    def latest_link(self) -> Optional[dict]:
        with self._state_lock:
            return self._link

    def send(self, data: bytes) -> None:
        sock = self._sock
        if sock is None:
            return
        with self._send_lock:
            try:
                sock.sendall(data)
            except OSError as e:
                log.warning("send failed: %s", e)

    def close(self) -> None:
        self._stop.set()
        if self._sock:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self._thread.join(timeout=2.0)


class UnityCamera:
    def __init__(self, bridge: UnityBridge):
        self.bridge = bridge

    def read(self) -> Optional[Frame]:
        return self.bridge.latest_frame()

    def close(self) -> None:
        pass


class UnityMultiCamera:
    """All cameras the Unity drone streams (front/right/back/left), plus
    ground-truth depth when the scene sends it."""

    def __init__(self, bridge: UnityBridge):
        self.bridge = bridge

    def read_all(self) -> Optional[MultiFrame]:
        return self.bridge.latest_multi()

    def close(self) -> None:
        pass


class UnityTelemetry:
    def __init__(self, bridge: UnityBridge):
        self.bridge = bridge

    def latest(self) -> Optional[Telemetry]:
        return self.bridge.latest_telemetry()


class UnityCommander:
    def __init__(self, bridge: UnityBridge):
        self.bridge = bridge
        self._est = None
        self._link = None

    def show_link(self, status: Optional[dict]) -> None:
        """v5: what the radio link is doing (drawn by RadioLinkView.cs)."""
        self._link = status

    def show_map(self, points, resolution: float) -> None:
        """Occupied voxels of the 3-D map: drawn as blocks in Unity (X toggles)."""
        self.bridge.send(protocol.encode_map(points, resolution))

    def show_estimate(self, est) -> None:
        """Where the core thinks the target is: drawn as a ghost in Unity."""
        self._est = est

    def send_velocity(self, cmd: VelocityCommand) -> None:
        self.bridge.send(protocol.encode_command(cmd, self._est, self._link))

    def hover(self) -> None:
        self.send_velocity(VelocityCommand.hover())

    def reset_sim(self) -> None:
        self.bridge.send(protocol.encode(protocol.MSG_RESET))

    def close(self) -> None:
        self.hover()


class UnityRadioEnvironment:
    """RadioEnvironment port over Unity's FRAME "link" block (RadioLinkView.cs).

    Unity's world is ~200 m across, so distances from the pilot are stretched by
    `scale` (heights are not) to reach the ranges where radio trouble starts."""

    def __init__(self, bridge: UnityBridge, scale: float = 5.0, multipath: float = 0.3):
        self.bridge = bridge
        self.scale = scale
        self.multipath = multipath
        self._facing = 0.0
        self._pilot = (0.0, -12.0, 1.2)

    def _stretch(self, p):
        px, py, _ = self._pilot
        return (px + (p[0] - px) * self.scale, py + (p[1] - py) * self.scale, p[2])

    def _update_pilot(self, link: Optional[dict]) -> None:
        if link and "pilot" in link:
            ux, uy, uz = link["pilot"]
            self._pilot = (ux, uz, uy)
            self._facing = float(link.get("facing", 0.0))

    def geometry(self):
        from drone_core.adapters.mock.sim import BUILDING_DB, WALL_DB
        from drone_core.domain.radio import LinkGeometry
        link = self.bridge.latest_link()
        self._update_pilot(link)
        t = self.bridge.latest_telemetry()
        pos = t.position if t is not None else (0.0, 0.0, 3.0)
        link = link or {}
        loss = {}
        for band in ("2.4", "5.8"):
            loss[band] = (link.get("walls", 0) * WALL_DB[band] + link.get("buildings", 0) * BUILDING_DB[band]
                          + link.get("trees", 0) * (5.0 if band == "2.4" else 9.0))
        speed = 0.0 if t is None else float(sum(v * v for v in t.velocity_body) ** 0.5)
        n = link.get("walls", 0) + link.get("buildings", 0)
        return LinkGeometry(pilot_pos=self._pilot, drone_pos=self._stretch(pos),
                            drone_yaw=0.0 if t is None else t.yaw, drone_speed=speed,
                            obstruction_db=loss, walls=n, multipath=self.multipath)

    def interferers(self) -> tuple:
        from drone_core.domain.radio import Interferer
        out = []
        for z in (self.bridge.latest_link() or {}).get("zones", []):
            ch = int(z.get("ch", -1))
            out.append(Interferer(self._stretch((z["x"], z["z"], z["y"])), z.get("band", "2.4"),
                                  None if ch < 0 else ch, float(z.get("eirp", 20.0)), float(z.get("duty", 0.5)),
                                  0.02, z.get("kind", "wifi")))
        return tuple(out)

    def pilot(self):
        from drone_core.domain.radio import PilotConfig
        self._update_pilot(self.bridge.latest_link())
        return PilotConfig(pos=self._pilot, facing=lambda t: self._facing)

    def now(self) -> float:
        return time.monotonic()
