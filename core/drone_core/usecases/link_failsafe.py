"""What the drone does when the radio link drops. Runs ON THE DRONE (it is the
only side that still has a brain when the link is gone).

    baseline (DJI-style, Evan's choice): no control for loss_timeout_s (3 s)
              -> return home, latched until the pilot takes over again.
    ladder fix: no control for 3 s -> fly back along the breadcrumb trail to the
              last spot where the signal was good. Link back for 1 s -> resume
              the job it was doing. Still lost at the last crumb, or 20 s gone
              -> return home after all.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from drone_core.domain.models import Telemetry, VelocityCommand
from drone_core.domain.radio import LinkState
from drone_core.usecases.flight_supervisor import SupervisorConfig, goto_point

OK, RETURN_TO_SIGNAL, RTH = "OK", "RETURN_TO_SIGNAL", "RTH"


@dataclass
class FailsafeConfig:
    timeout_s: float = 3.0
    crumb_every_m: float = 3.0
    crumb_margin_db: float = 8.0      # a crumb is a spot with at least this margin
    resume_after_s: float = 1.0       # link back this long -> resume the job
    give_up_s: float = 20.0           # ladder: lost this long -> RTH anyway
    rth: SupervisorConfig = None


class LinkFailsafe:
    def __init__(self, ladder: bool = False, cfg: Optional[FailsafeConfig] = None, supervisor=None):
        self.cfg = cfg or FailsafeConfig()
        if self.cfg.rth is None:
            self.cfg.rth = SupervisorConfig(rth_altitude=30.0, rth_speed=5.0)
        self.ladder = ladder
        self.supervisor = supervisor      # onboard: hand RTH to the flight supervisor
        self.mode = OK
        self.home = None
        self.crumbs: list = []
        self.triggers = 0                 # times "signal lost" fired
        self.rth_count = 0                # ... and ended in return-home
        self.resumed = 0                  # ladder: link came back, job resumed
        self._back_since: Optional[float] = None

    def _crumb(self, telem: Telemetry, state: LinkState) -> None:
        if not state.connected or state.margin_db < self.cfg.crumb_margin_db:
            return
        p = telem.position
        if not self.crumbs or math.dist(self.crumbs[-1][:2], p[:2]) >= self.cfg.crumb_every_m:
            self.crumbs.append(tuple(p))
            self.crumbs = self.crumbs[-200:]

    def _go_rth(self) -> None:
        self.mode = RTH
        self.rth_count += 1
        if self.supervisor is not None:
            self.supervisor.force_rth("signal lost")

    def step(self, now: float, state: LinkState, telem: Optional[Telemetry]) -> Optional[tuple[str, VelocityCommand]]:
        """-> (label, command) while the failsafe flies the drone, else None."""
        if telem is None:
            return None
        if self.home is None:
            self.home = telem.position
        c = self.cfg
        if self.mode == OK:
            self._crumb(telem, state)
            if state.lost_s >= c.timeout_s:
                self.triggers += 1
                if self.ladder and self.crumbs:
                    self.mode = RETURN_TO_SIGNAL
                    self._back_since = None
                else:
                    self._go_rth()
        if self.mode == RETURN_TO_SIGNAL:
            if state.connected:
                self._back_since = now if self._back_since is None else self._back_since
                if now - self._back_since >= c.resume_after_s:
                    self.mode = OK
                    self.resumed += 1
                    return None
            else:
                self._back_since = None
            if state.lost_s >= c.give_up_s:
                self._go_rth()
            else:
                goal = self.crumbs[-1]
                cmd, arrived = goto_point(telem, goal, c.rth, altitude=max(goal[2], telem.altitude))
                if arrived and len(self.crumbs) > 1:
                    self.crumbs.pop()
                elif arrived and not state.connected and state.lost_s >= c.timeout_s + 5.0:
                    self._go_rth()
                if self.mode == RETURN_TO_SIGNAL:
                    return "RETURN_TO_SIGNAL", cmd
        if self.mode == RTH:
            if self.supervisor is not None:
                return None               # the supervisor flies RTH (latched until the pilot takes over)
            cmd, arrived = goto_point(telem, self.home, c.rth)
            if arrived:                    # over home: still climb to RTH height (link and safety)
                cmd = VelocityCommand(up=max(-1.0, min(1.0, c.rth.rth_altitude - telem.altitude)))
            return ("HOLD (home, signal lost)" if arrived else "RTH (signal lost)"), cmd
        return None

    def pilot_took_over(self) -> None:
        """The pilot pressed a mode button and it reached the drone."""
        self.mode = OK
