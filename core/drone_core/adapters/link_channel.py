"""Ground-brain wiring: wrap the drone's camera, telemetry and commander so
everything between the drone and the ground goes through the radio link.

    LinkedCamera     frames arrive late (video age), lower resolution when the
                     bitrate drops, or not at all (freeze: the same frame again)
    LinkedTelemetry  the last telemetry packet that got through
    LinkedCommander  commands reach the drone only when control packets do; the
                     drone hovers after 0.5 s without one and runs the loss
                     failsafe itself (it is the only brain left when the link is gone)
"""
from __future__ import annotations

from collections import deque
import dataclasses
from typing import Optional

import cv2

from drone_core.domain.models import Frame, MultiFrame, VelocityCommand
from drone_core.usecases.link_failsafe import FailsafeConfig, LinkFailsafe
from drone_core.usecases.link_session import LinkSession

SCALE = {"1080p": 1.0, "720p": 0.67, "480p": 0.44, "360p": 0.33}


def _degrade(f: Frame, label: str) -> Frame:
    s = SCALE.get(label, 1.0)
    if s >= 0.99:
        return f
    h, w = f.image.shape[:2]
    small = cv2.resize(f.image, (max(8, int(w * s)), max(8, int(h * s))), interpolation=cv2.INTER_AREA)
    return dataclasses.replace(f, image=cv2.resize(small, (w, h), interpolation=cv2.INTER_LINEAR))


class LinkedCamera:
    def __init__(self, inner, session: LinkSession):
        self.inner = inner
        self.session = session
        self._hist: deque = deque(maxlen=60)
        self._last = None
        self.multi = hasattr(inner, "read_all")

    def _deliver(self):
        st = self.session.state
        now = self.session._t
        if not st.video_frame_ok:
            return self._last
        want = now - st.video_age_ms / 1000.0
        pick = None
        for t, mf in self._hist:
            if t <= want + 1e-9:
                pick = mf
        if pick is None:
            return self._last
        if self._last is not None and pick.frame_id == self._last.frame_id:
            return self._last
        pick = dataclasses.replace(pick, frames={n: _degrade(f, st.video_label) for n, f in pick.frames.items()})
        self._last = pick
        return pick

    def read_all(self) -> Optional[MultiFrame]:
        if self.multi:
            mf = self.inner.read_all()
        else:
            f = self.inner.read()
            mf = None if f is None else MultiFrame({"front": f}, f.timestamp, f.frame_id)
        self.session.step()
        if mf is not None:
            self._hist.append((self.session._t, mf))
        return self._deliver()

    def close(self) -> None:
        self.inner.close()


class LinkedTelemetry:
    def __init__(self, inner, session: LinkSession):
        self.inner = inner
        self.session = session
        self._last = None

    def latest(self):
        if self._last is None or self.session.link.telem_ok:
            self._last = self.inner.latest()
        return self._last


class LinkedCommander:
    """Ground side calls send_velocity; the drone side runs in drone_tick()."""

    def __init__(self, inner, session: LinkSession, drone_telemetry, hold_s: float = 0.5,
                 failsafe_cfg: Optional[FailsafeConfig] = None):
        self.inner = inner
        self.session = session
        self.drone_telemetry = drone_telemetry      # the drone's own sensors (not through the link)
        self.hold_s = hold_s
        fixes = session.link.fixes
        self.failsafe = LinkFailsafe("ladder" in fixes,
                                     failsafe_cfg or FailsafeConfig(timeout_s=session.link.p.loss_timeout_s))
        self._queue: deque = deque()
        self._cmd = VelocityCommand.hover()
        self._cmd_t = 0.0
        self.label: Optional[str] = None             # what the drone side is doing on its own, if anything
        session.drone_side.append(self.drone_tick)
        session.on_delivered.append(lambda _button: self.failsafe.pilot_took_over())

    def send_velocity(self, cmd: VelocityCommand) -> None:
        if self.session.link.ctrl_ok:
            st = self.session.state
            self._queue.append((self.session._t + st.ctrl_latency_ms / 1000.0, cmd))

    def hover(self) -> None:
        self.send_velocity(VelocityCommand.hover())

    def drone_tick(self, now: float) -> None:
        while self._queue and self._queue[0][0] <= now + 0.05:
            _, self._cmd = self._queue.popleft()
            self._cmd_t = now
        fs = self.failsafe.step(now, self.session.state, self.drone_telemetry.latest())
        if fs is not None:
            self.label = self.session.drone_label = fs[0]
            self.inner.send_velocity(fs[1])
            return
        self.label = self.session.drone_label = None
        self.inner.send_velocity(self._cmd if now - self._cmd_t <= self.hold_s else VelocityCommand.hover())

    def close(self) -> None:
        self.inner.close()

    def __getattr__(self, name):                 # show_estimate / show_map pass straight through
        return getattr(self.inner, name)
