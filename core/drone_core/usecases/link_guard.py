"""Range guard (Evan, 2026-12-01): the drone never flies, on its own, to a spot
where it would lose the link. Only a sudden loss can trigger return-home.

Every tick it looks where the current command would take the drone in
`lookahead_s` and predicts the link margin there:

    margin(p) = margin now (measured, smoothed)
                - change in distance + ground loss   (radio model, current channel)
                - change in walls between pilot and p (the drone's own 3-D map, if any)

If the move would take the margin under `min_margin_db` AND make it worse, the
move is shortened (75 / 50 / 25 / 0 %). Moves that keep or improve the margin
pass untouched, so the drone can always come back. If the margin is already
under the line, it climbs (clears the ground reflection, trees and low
buildings), and once high, backs toward the pilot until the margin is back.

The fading margin is in `min_margin_db`: deep fades come and go, so it keeps
about 10 dB spare above the level where control packets start to drop.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Optional

from drone_core.domain.models import Telemetry, VelocityCommand
from drone_core.domain.radio import LinkState

WALL_DB_GUESS = {"2.4": 12.0, "5.8": 18.0}     # per wall the map says is in the way


@dataclass
class GuardConfig:
    min_margin_db: float = 10.0
    lookahead_s: float = 2.5
    max_alt: float = 30.0          # climb no higher than this to win margin back
    retreat_speed: float = 1.5     # m/s toward the pilot when already under the line
    climb_speed: float = 0.8


class RangeGuard:
    def __init__(self, loss_fn: Callable, cfg: Optional[GuardConfig] = None,
                 walls_fn: Optional[Callable] = None):
        """loss_fn(pilot_pos, drone_pos) -> dB (RadioLink.predicted_loss_db).
        walls_fn(pilot_pos, drone_pos) -> walls in the way (from the drone's map) or None."""
        self.loss_fn = loss_fn
        self.walls_fn = walls_fn
        self.cfg = cfg or GuardConfig()
        self.limited = False
        self.limited_s = 0.0
        self._t = None

    def _walls_db(self, pilot, pos, band) -> float:
        if self.walls_fn is None:
            return 0.0
        n = self.walls_fn(pilot, pos)
        return (n or 0) * WALL_DB_GUESS.get(band, 12.0)

    def predict(self, state: LinkState, pilot, pos_now, pos_new) -> float:
        d_loss = self.loss_fn(pilot, pos_new) - self.loss_fn(pilot, pos_now)
        d_walls = self._walls_db(pilot, pos_new, state.band) - self._walls_db(pilot, pos_now, state.band)
        return state.margin_db - d_loss - d_walls

    def filter(self, cmd: VelocityCommand, telem: Optional[Telemetry], state: Optional[LinkState],
               pilot_pos, now: float) -> VelocityCommand:
        dt = 0.0 if self._t is None else now - self._t
        self._t = now
        self.limited = False
        if telem is None or state is None or pilot_pos is None:
            return cmd
        c = self.cfg
        pos = telem.position
        y = telem.yaw
        fwd = (math.sin(y), math.cos(y))
        right = (math.cos(y), -math.sin(y))
        vx = cmd.forward * fwd[0] + cmd.right * right[0]
        vy = cmd.forward * fwd[1] + cmd.right * right[1]
        T = c.lookahead_s
        m_now = state.margin_db
        for s in (1.0, 0.75, 0.5, 0.25, 0.0):
            p = (pos[0] + s * vx * T, pos[1] + s * vy * T, max(0.5, pos[2] + s * cmd.up * T))
            m = self.predict(state, pilot_pos, pos, p)
            if m >= c.min_margin_db or m >= m_now - 0.2:
                if s < 1.0:
                    self.limited = True
                    cmd = VelocityCommand(cmd.forward * s, cmd.right * s, cmd.up * s, cmd.yaw_rate)
                break
        if m_now < c.min_margin_db - 2.0:
            # Already under the line. Climb first: height clears the ground reflection,
            # trees and low buildings. Only when already high, back toward the pilot.
            # (Keep the yaw: the camera stays on the job.)
            self.limited = True
            if pos[2] < c.max_alt - 1.0:
                cmd = VelocityCommand(0.0, 0.0, max(cmd.up, c.climb_speed), cmd.yaw_rate)
            else:
                b = math.atan2(pilot_pos[0] - pos[0], pilot_pos[1] - pos[1])
                rel = b - y
                cmd = VelocityCommand(c.retreat_speed * math.cos(rel), c.retreat_speed * math.sin(rel),
                                      0.0, cmd.yaw_rate)
        if self.limited:
            self.limited_s += dt
        return cmd
