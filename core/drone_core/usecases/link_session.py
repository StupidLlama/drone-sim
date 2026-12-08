"""Ties the radio link into a flight: steps the link every tick, delivers the
pilot's button presses when a control packet gets through, runs the range
guard and the loss failsafe.

Two layouts ("brain"):
    onboard  tracking + avoidance run on the drone (DJI-like). FollowMission
             runs with the real camera / commander and calls on_tick(); the
             link only carries the pilot's buttons, telemetry and the video
             the pilot watches.
    ground   FollowMission runs on the ground (laptop / phone). Its camera,
             telemetry and commander are wrapped by adapters/link_channel.py,
             so frames arrive late or not at all and commands too. The
             failsafe then runs on the drone side (LinkedCommander).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from drone_core.domain.models import FollowStatus, Telemetry
from drone_core.domain.radio import LinkState
from drone_core.usecases.flight_supervisor import FOLLOW, HOLD, RTH
from drone_core.usecases.link_failsafe import FailsafeConfig, LinkFailsafe
from drone_core.usecases.link_guard import GuardConfig, RangeGuard
from drone_core.usecases.radio_link import RadioLink

BUTTONS = {"STOP": HOLD, "FOLLOW": FOLLOW, "RTH": RTH}


@dataclass
class PilotPress:
    t: float
    button: str
    delivered_t: Optional[float] = None
    latency_ms: float = 0.0


class LinkSession:
    def __init__(self, link: RadioLink, env, brain: str = "onboard", supervisor=None, walls_fn=None,
                 guard_cfg: Optional[GuardConfig] = None, failsafe_cfg: Optional[FailsafeConfig] = None):
        self.link = link
        self.env = env
        self.brain = brain
        self.supervisor = supervisor
        self.pilot = env.pilot()
        fixes = link.fixes
        self.guard = RangeGuard(link.predicted_loss_db, guard_cfg, walls_fn) if "guard" in fixes else None
        fs_cfg = failsafe_cfg or FailsafeConfig(timeout_s=link.p.loss_timeout_s)
        # onboard: the failsafe lives here and hands RTH to the supervisor; ground: LinkedCommander owns one
        self.failsafe = LinkFailsafe("ladder" in fixes, fs_cfg, supervisor) if brain == "onboard" else None
        self.presses = [PilotPress(t, b) for t, b in (self.pilot.commands or ())]
        self.state: Optional[LinkState] = None
        self.drone_side = []            # callbacks run every step on the drone (ground brain)
        self.on_delivered = []          # callbacks(button) when a press reaches the drone
        self.drone_label = None         # ground brain: what the drone side is doing on its own
        self._t = None

    def step(self, now: Optional[float] = None) -> LinkState:
        now = self.env.now() if now is None else now
        if self._t == now and self.state is not None:
            return self.state
        self._t = now
        self.pilot = self._refresh_pilot()
        self.state = self.link.step(now, self.env.geometry(), self.env.interferers(), self.pilot)
        for p in self.presses:
            if p.delivered_t is None and p.t <= now and self.link.ctrl_ok:
                p.delivered_t, p.latency_ms = now, self.state.ctrl_latency_ms
                if self.brain == "onboard":
                    self._apply(p.button)
                for cb in self.on_delivered:
                    cb(p.button)
        if self.brain == "ground":
            for p in self.presses:          # the ground brain hears the button at once
                if p.t <= now and not getattr(p, "_applied", False):
                    p._applied = True
                    self._apply(p.button)
        for cb in self.drone_side:
            cb(now)
        return self.state

    def _refresh_pilot(self):
        p = self.env.pilot()                 # Unity: the pilot can move / turn
        if p is not self.pilot and p is not None:
            p.commands = self.pilot.commands
            return p
        return self.pilot

    def hud_status(self) -> dict:
        """What the link is doing, for Unity (COMMAND "link") and the HUD."""
        st = self.state
        if st is None:
            return {}
        fs = ""
        if self.failsafe is not None and self.failsafe.mode != "OK":
            fs = self.failsafe.mode
        elif self.drone_label:
            fs = self.drone_label
        return {"band": st.band, "ch": int(st.channel), "sinr": round(st.sinr_db, 1),
                "margin": round(st.margin_db, 1), "conn": int(st.connected), "lost": round(st.lost_s, 2),
                "video": st.video_label, "mbps": round(st.video_mbps, 2), "age": round(st.video_age_ms),
                "ctrl": round(st.ctrl_latency_ms, 1), "held": int(bool(self.guard and self.guard.limited)), "fs": fs}

    def _apply(self, button: str) -> None:
        if self.supervisor is not None:
            self.supervisor.request(BUTTONS[button])
        if self.failsafe is not None:
            self.failsafe.pilot_took_over()

    def on_tick(self, now: float, telem: Optional[Telemetry], status: FollowStatus) -> FollowStatus:
        """FollowMission hook, after the supervisor and before avoidance."""
        st = self.step(now)
        if self.failsafe is not None:
            fs = self.failsafe.step(now, st, telem)
            if fs is not None:
                return FollowStatus(fs[0], status.target, fs[1], status.errors)
        flying_home = self.supervisor is not None and self.supervisor.mode == RTH
        if self.guard is not None and not flying_home:
            cmd = self.guard.filter(status.command, telem, st, self.pilot.pos, now)
            if self.guard.limited:
                status = FollowStatus(status.state, status.target, cmd, {**status.errors, "range_limit": True})
            else:
                status.command = cmd
        return status
