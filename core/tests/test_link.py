"""Radio link (v5): link model, fixes, range guard, failsafe, ground-brain wiring."""
import math

import numpy as np

from drone_core.adapters.link_channel import LinkedCommander
from drone_core.adapters.mock.sim import (MockCamera, MockClock, MockCommander, MockPersonTracker, MockRadioEnvironment,
                                          MockTelemetry, MockWorld, MockWorldConfig, circle_path, link_obstruction)
from drone_core.domain.models import FOUR_CAMERA_RIG, Telemetry, VelocityCommand
from drone_core.domain.radio import PROFILES, Interferer, LinkGeometry, LinkState, PilotConfig
from drone_core.usecases.avoidance import AvoidanceConfig, AvoidanceFilter
from drone_core.usecases.flight_supervisor import HOLD, RTH, FlightSupervisor, SupervisorConfig
from drone_core.usecases.follow_mission import FollowMission
from drone_core.usecases.follow_target import FollowConfig, FollowTarget
from drone_core.usecases.link_failsafe import RETURN_TO_SIGNAL, FailsafeConfig, LinkFailsafe
from drone_core.usecases.link_guard import RangeGuard
from drone_core.usecases.link_session import LinkSession
from drone_core.usecases.radio_link import RadioLink, path_loss_db
from drone_core.usecases.target_geo import rig_geometry
from drone_core.usecases.target_selection import TargetSelector

PILOT = (0.0, 0.0, 1.2)


def _run(link, d, alt=10.0, n=100, interferers=(), pilot=None, yaw=math.pi, t0=0.0):
    out = []
    for k in range(n):
        g = LinkGeometry(PILOT, (0.0, d, alt), yaw, 2.0)
        out.append((link.step(t0 + k * 0.05, g, interferers, pilot or PilotConfig(pos=PILOT)), link.ctrl_ok))
    return out


def test_path_loss_bands_and_ground():
    # 5.8 GHz loses ~7.6 dB more than 2.4 GHz at the same distance (free space)
    d = path_loss_db(100, 5785, 30, 30) - path_loss_db(100, 2437, 30, 30)
    assert 7.0 < d < 8.2
    # low and far: beyond the two-ray crossover loss grows 40 dB/decade, not 20
    low = path_loss_db(2000, 2437, 1.2, 2.0) - path_loss_db(1000, 2437, 1.2, 2.0)
    high = path_loss_db(2000, 2437, 1.2, 60.0) - path_loss_db(1000, 2437, 1.2, 60.0)
    assert abs(low - 12.0) < 0.5 and abs(high - 6.0) < 0.5


def test_link_near_ok_far_lost():
    near = _run(RadioLink(PROFILES["novatek"], ()), 200)
    far = _run(RadioLink(PROFILES["novatek"], ()), 4000, alt=3.0)
    assert all(ok for _, ok in near) and near[-1][0].video_fresh
    assert not any(ok for _, ok in far[-40:]) and far[-1][0].lost_s > 1.5


def test_walls_block_the_line():
    loss, n = link_obstruction((0, -100, 1.2), (0, 50, 3), boxes=((-10, -20, 10, -10, 8.0),))
    assert n == 1 and loss["2.4"] == 20.0 and loss["5.8"] == 30.0
    # high enough to see over it: no loss (or only a grazing edge)
    loss, n = link_obstruction((0, -100, 1.2), (0, 50, 60), boxes=((-10, -20, 10, -10, 8.0),))
    assert n == 0 and loss["2.4"] <= 6.0


def test_hopping_escapes_a_jammed_band():
    jam = (Interferer((0.0, 200.0, 2.0), "2.4", None, 30.0, 1.0, 1.0, "jammer"),)
    fixed = _run(RadioLink(PROFILES["novatek"], ()), 220, interferers=jam, n=80)
    hop = _run(RadioLink(PROFILES["novatek"], ("hop",)), 220, interferers=jam, n=80)
    assert sum(ok for _, ok in fixed[-40:]) < 10
    assert hop[-1][0].band == "5.8" and all(ok for _, ok in hop[-40:])


def test_adaptive_bitrate_keeps_video_live_at_range():
    fixed = _run(RadioLink(PROFILES["novatek"], (), seed=2), 700, alt=3.0, n=200)
    abr = _run(RadioLink(PROFILES["novatek"], ("abr",), seed=2), 700, alt=3.0, n=200)
    f = np.mean([s.video_fresh for s, _ in fixed])
    a = np.mean([s.video_fresh for s, _ in abr])
    assert a > 0.9 and a > f + 0.3
    assert abr[-1][0].video_mbps < PROFILES["novatek"].fixed_video_mbps     # it went down a resolution


def test_diversity_gains_signal():
    one = _run(RadioLink(PROFILES["novatek"], (), seed=3), 500, n=200)
    two = _run(RadioLink(PROFILES["novatek"], ("diversity",), seed=3), 500, n=200)
    assert np.mean([s.sinr_db for s, _ in two]) > np.mean([s.sinr_db for s, _ in one]) + 2.0


def test_aim_hint_fixes_a_pilot_facing_away():
    away = PilotConfig(pos=PILOT, facing=lambda t: 180.0)          # back to the drone (drone is north)
    plain = _run(RadioLink(PROFILES["novatek"], ()), 500, pilot=away, n=100)
    aimed = _run(RadioLink(PROFILES["novatek"], ("aim",)), 500, pilot=away, n=100)
    assert np.mean([s.sinr_db for s, _ in aimed[-40:]]) > np.mean([s.sinr_db for s, _ in plain[-40:]]) + 8.0


def test_range_guard_stops_moves_out_of_range_not_back():
    link = RadioLink(PROFILES["novatek"], ())
    guard = RangeGuard(link.predicted_loss_db)
    st = LinkState(margin_db=10.2)
    tel = Telemetry(0.0, position=(0.0, 600.0, 3.0), yaw=0.0, altitude=3.0)      # facing north = away from the pilot
    out = guard.filter(VelocityCommand(forward=5.0), tel, st, PILOT, 0.0)
    assert guard.limited and out.forward < 5.0
    back = guard.filter(VelocityCommand(forward=-5.0), tel, st, PILOT, 0.1)
    assert not guard.limited and back.forward == -5.0
    # already under the line: climb first ...
    low = guard.filter(VelocityCommand(forward=3.0), tel, LinkState(margin_db=4.0), PILOT, 0.2)
    assert low.up > 0.0 and low.forward == 0.0
    # ... and once high, back toward the pilot (south = backwards here)
    high = Telemetry(0.0, position=(0.0, 600.0, 30.0), yaw=0.0, altitude=30.0)
    back2 = guard.filter(VelocityCommand(), high, LinkState(margin_db=4.0), PILOT, 0.3)
    assert back2.forward < -1.0


def test_failsafe_rth_after_timeout_and_ladder_resumes():
    tel = lambda y: Telemetry(0.0, position=(0.0, y, 10.0), yaw=0.0, altitude=10.0)
    base = LinkFailsafe(ladder=False)
    assert base.step(0.0, LinkState(connected=True, margin_db=20.0), tel(0.0)) is None
    assert base.step(1.0, LinkState(connected=False, lost_s=2.0), tel(50.0)) is None
    label, _ = base.step(2.0, LinkState(connected=False, lost_s=3.1), tel(50.0))
    assert label.startswith("RTH") and base.rth_count == 1

    lad = LinkFailsafe(ladder=True, cfg=FailsafeConfig())
    for k in range(10):
        lad.step(k * 0.5, LinkState(connected=True, margin_db=20.0), tel(k * 4.0))
    label, cmd = lad.step(6.0, LinkState(connected=False, lost_s=3.2), tel(60.0))
    assert label == RETURN_TO_SIGNAL and lad.mode == RETURN_TO_SIGNAL and cmd.forward < 0     # heads back south
    lad.step(7.0, LinkState(connected=True, margin_db=12.0), tel(50.0))
    assert lad.step(8.2, LinkState(connected=True, margin_db=12.0), tel(50.0)) is None
    assert lad.resumed == 1 and lad.rth_count == 0


class _FakeEnv:
    def __init__(self, d):
        self.d, self.t = d, 0.0

    def geometry(self):
        return LinkGeometry(PILOT, (0.0, self.d, 10.0), math.pi, 0.0)

    def interferers(self):
        return ()

    def pilot(self):
        return PilotConfig(pos=PILOT)

    def now(self):
        return self.t


def test_ground_brain_drone_hovers_then_goes_home_without_commands():
    world = MockWorld(MockWorldConfig())
    env = _FakeEnv(200.0)
    s = LinkSession(RadioLink(PROFILES["novatek"], ()), env, brain="ground")
    cmdr = LinkedCommander(MockCommander(world), s, MockTelemetry(world))
    for k in range(10):
        env.t = k * 0.05
        s.step()
        cmdr.send_velocity(VelocityCommand(forward=2.0))
    assert world.cmd.forward == 2.0
    env.d = 8000.0                                   # link gone
    for k in range(10, 30):
        env.t = k * 0.05
        s.step()
        cmdr.send_velocity(VelocityCommand(forward=2.0))
    assert world.cmd.forward == 0.0                  # no commands for 0.5 s: hover
    for k in range(30, 90):
        env.t = k * 0.05
        s.step()
    assert cmdr.failsafe.rth_count == 1 and cmdr.label.startswith(("RTH", "HOLD"))


def test_onboard_pilot_stop_reaches_the_drone():
    world = MockWorld(MockWorldConfig(target_colors=((30, 30, 220), (160, 60, 30)), target_path=circle_path(radius=6),
                                      pilot=PilotConfig(pos=(0.0, -150.0, 1.2), commands=((1.0, "STOP"),))))
    tracker = MockPersonTracker(world)
    follow = FollowTarget(TargetSelector(), FollowConfig(desired_box_height=0.30, rig=rig_geometry(FOUR_CAMERA_RIG)))
    sup = FlightSupervisor(SupervisorConfig(geofence_radius=0.0))
    s = LinkSession(RadioLink(PROFILES["novatek"], ("guard",)), MockRadioEnvironment(world), supervisor=sup)
    m = FollowMission(MockCamera(world), tracker, MockCommander(world), follow, AvoidanceFilter(AvoidanceConfig()),
                      MockTelemetry(world), MockClock(world), supervisor=sup, link=s)
    for _ in range(40):
        m.tick()
    assert sup.mode == HOLD and s.presses[0].delivered_t is not None
    assert s.presses[0].delivered_t - 1.0 < 0.2
