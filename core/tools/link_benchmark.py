"""Radio link benchmark (suite 3, v5): fly link scenarios in the mock sim with
the fixes switched on one by one, for both brains, and score them.

    python tools/link_benchmark.py --version v5                 # full ladder, both brains, saves
    python tools/link_benchmark.py --version x --only wifi_park --no-save
    python tools/link_benchmark.py --version v5 --profile air3  # another radio
    python tools/link_benchmark.py --version v5 --jobs 4        # parallel (faster)

Results: benchmarks/link-<version>.json and benchmarks/LINK_REPORT.md.
Same seeds every run, so differences come from code / fixes.

Ladder (each row adds one fix to the row above):
    none      no fixes at all (fixed channel, fixed bitrate, one antenna, RTH after 3 s)
    guard     + range guard (Evan's default: never fly out of range on its own)
    +hop      + band / channel hopping
    +abr      + adaptive video bitrate
    +diversity+ best of several drone antennas
    +aim      + aim hint for the pilot
    +ladder   + smart failsafe (back to good signal, resume)
    +bridge   + predict through dropped frames (ground brain only)

Metrics (after a 3 s warm-up):
    link %     time a control packet got through in the last 0.5 s
    outage s   longest stretch without control
    video %    time the pilot's picture is moving and under 300 ms old
    ctrl ms    control delay, 95th percentile
    cmd %      pilot button presses that reached the drone within 1 s
    on %       time locked on the real target (as in suites 1/2)
    lost RTH   times "signal lost" sent the drone home (the job is aborted)
    blind m    metres the drone flew while out of contact
    held s     time the range guard held the drone back
"""
from __future__ import annotations

import argparse
import json
import math
import os
import platform
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Callable, Optional

for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))

from drone_core.adapters.link_channel import LinkedCamera, LinkedCommander, LinkedTelemetry  # noqa: E402
from drone_core.adapters.mock.sim import (MockCamera, MockClock, MockCommander, MockPersonTracker,  # noqa: E402
                                          MockRadioEnvironment, MockTelemetry, MockWorld, MockWorldConfig,
                                          circle_path, straight_path)
from drone_core.domain.models import FOUR_CAMERA_RIG  # noqa: E402
from drone_core.domain.radio import PROFILES, Interferer, PilotConfig  # noqa: E402
from drone_core.usecases.avoidance import AvoidanceConfig, AvoidanceFilter  # noqa: E402
from drone_core.usecases.flight_supervisor import FlightSupervisor, SupervisorConfig  # noqa: E402
from drone_core.usecases.follow_mission import FollowMission  # noqa: E402
from drone_core.usecases.follow_target import FollowConfig, FollowTarget  # noqa: E402
from drone_core.usecases.link_session import LinkSession  # noqa: E402
from drone_core.usecases.radio_link import RadioLink  # noqa: E402
from drone_core.usecases.target_geo import rig_geometry  # noqa: E402
from drone_core.usecases.target_selection import TargetSelector  # noqa: E402

sys.path.insert(0, HERE)
from benchmark import BENCH_DIR, _route, start_on_target  # noqa: E402

RED, BLUE = (30, 30, 220), (160, 60, 30)

LADDER = [
    ("none", ()),
    ("guard", ("guard",)),
    ("+hop", ("guard", "hop")),
    ("+abr", ("guard", "hop", "abr")),
    ("+diversity", ("guard", "hop", "abr", "diversity")),
    ("+aim", ("guard", "hop", "abr", "diversity", "aim")),
    ("+ladder", ("guard", "hop", "abr", "diversity", "aim", "ladder")),
    ("+bridge", ("guard", "hop", "abr", "diversity", "aim", "ladder", "bridge")),
]
BRAINS = ("onboard", "ground")


@dataclass
class LinkScenario:
    name: str
    about: str
    seconds: float
    world: Callable                     # () -> MockWorldConfig (with pilot)
    seed: int = 0


def _park_wifi(cx, cy):
    """Busy park: Wi-Fi hotspots and phones around the pilot, mostly 2.4 GHz."""
    return (
        Interferer((cx + 6, cy + 4, 2.0), "2.4", 6, 20.0, 0.6, 0.02, "wifi"),
        Interferer((cx - 12, cy - 6, 3.0), "2.4", 1, 20.0, 0.5, 0.02, "wifi"),
        Interferer((cx + 15, cy + 12, 2.0), "2.4", 11, 20.0, 0.5, 0.02, "wifi"),
        Interferer((cx + 2, cy - 3, 1.2), "2.4", 6, 15.0, 0.35, 0.01, "wifi"),       # phone hotspot
        Interferer((cx - 1, cy + 1, 1.2), "2.4", None, 4.0, 0.3, 0.005, "bluetooth"),
        Interferer((cx + 30, cy + 20, 4.0), "5.8", 149, 23.0, 0.4, 0.02, "wifi"),
        Interferer((cx - 25, cy + 25, 4.0), "5.8", 157, 23.0, 0.3, 0.02, "wifi"),
    )


def _facing(segments):
    """[(t_from, deg), ...] -> facing(t)."""
    def f(t):
        d = segments[0][1]
        for t0, deg in segments:
            if t >= t0:
                d = deg
        return d
    return f


LINK_SCENARIOS = [
    LinkScenario("open_range", "target cycles away from the pilot (5 m/s) out to the edge of range, open field", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), drone_start=(0, 0, 7.0),
                                         target_path=straight_path(speed=5.0, heading_deg=0.0),
                                         pilot=PilotConfig(pos=(0.0, -1100.0, 1.2))), seed=1),
    LinkScenario("behind_building", "target walks across the far side of a 10 m high building; it comes "
                 "between drone and pilot", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), boxes=((-15, -120, 15, -90, 10.0),),
                                         drone_start=(40, 4, 3.0),
                                         target_path=_route((40, 10), (-40, 10, 1.8)),
                                         pilot=PilotConfig(pos=(0.0, -450.0, 1.2))), seed=2),
    LinkScenario("wifi_park", "busy park: Wi-Fi hotspots, phones and Bluetooth around the pilot", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), target_path=circle_path(radius=8, speed=1.5),
                                         interferers=_park_wifi(0, -420),
                                         pilot=PilotConfig(pos=(0.0, -420.0, 1.2))), seed=3),
    LinkScenario("noise_zone", "a strong 2.4 GHz noise source (jammer-like) switches on near the target's path", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), target_path=straight_path(speed=1.5, heading_deg=0.0),
                                         interferers=(Interferer((8.0, 40.0, 2.0), "2.4", None, 30.0, 1.0, 1.0,
                                                                 "jammer", 10.0, 35.0),),
                                         pilot=PilotConfig(pos=(0.0, -350.0, 1.2))), seed=4),
    LinkScenario("low_and_far", "low flight far out over a field with a tree line between drone and pilot", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), drone_start=(0, 0, 2.5),
                                         target_path=straight_path(speed=1.5, heading_deg=0.0),
                                         foliage=((-150, -480, 150, -440, 9.0),),
                                         pilot=PilotConfig(pos=(0.0, -900.0, 1.2))), seed=5),
    LinkScenario("pilot_turns_away", "pilot turns their back on the drone for 20 s (body + antenna pattern)", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), target_path=circle_path(radius=8, speed=1.5),
                                         pilot=PilotConfig(pos=(0.0, -560.0, 1.2),
                                                           facing=_facing([(0, 0.0), (12, 180.0), (32, 0.0)]))),
                 seed=6),
    LinkScenario("city_street", "street between 20 m buildings: deep fading, then the target turns into a "
                 "side street and the buildings cut the line", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), multipath=1.0,
                                         boxes=((-30, -200, -7, 50, 20.0), (-30, 62, -7, 250, 20.0),
                                                (7, -200, 30, 50, 20.0), (7, 62, 30, 250, 20.0)),
                                         target_path=_route((0, 6), (0, 56, 1.6), (60, 56, 1.6)),
                                         pilot=PilotConfig(pos=(0.0, -190.0, 1.2))), seed=7),
    LinkScenario("pilot_stop_command", "pilot presses STOP, FOLLOW, STOP while the park Wi-Fi is busy", 45,
                 lambda: MockWorldConfig(target_colors=(RED, BLUE), target_path=circle_path(radius=8, speed=1.5),
                                         interferers=_park_wifi(0, -380),
                                         pilot=PilotConfig(pos=(0.0, -380.0, 1.2),
                                                           commands=((15.0, "STOP"), (25.0, "FOLLOW"), (35.0, "STOP")))),
                 seed=8),
]


def run_link(sc: LinkScenario, brain: str, fixes, profile: str = "novatek") -> dict:
    world = MockWorld(sc.world())
    tp = world.target_pos()
    world.yaw = math.atan2(tp[0] - world.pos[0], tp[1] - world.pos[1])
    tracker = MockPersonTracker(world)
    follow = FollowTarget(TargetSelector(), FollowConfig(desired_box_height=0.30, rig=rig_geometry(FOUR_CAMERA_RIG)))
    sup = FlightSupervisor(SupervisorConfig(geofence_radius=0.0, rth_altitude=30.0, rth_speed=5.0))
    env = MockRadioEnvironment(world)
    link = RadioLink(PROFILES[profile], fixes, seed=sc.seed)
    session = LinkSession(link, env, brain=brain, supervisor=sup)
    cam, telem_src, cmdr = MockCamera(world), MockTelemetry(world), MockCommander(world)
    if brain == "ground":
        cam = LinkedCamera(cam, session)
        cmdr = LinkedCommander(cmdr, session, MockTelemetry(world))
        telem_src = LinkedTelemetry(telem_src, session)
    m = FollowMission(cam, tracker, cmdr, follow, AvoidanceFilter(AvoidanceConfig()), telem_src, MockClock(world),
                      supervisor=sup, link=session, bridge_gaps="bridge" in fixes)
    fps, warm = world.cfg.fps, 3.0
    n = n_on = n_up = n_vid = 0
    ctrl_ms, outage, longest = [], 0.0, 0.0
    blind_m, close = 0.0, 0
    prev = world.pos.copy()
    max_d = 0.0
    states: dict = {}
    stops = sorted(world.cfg.pilot.commands or ())
    def wants_follow(t):
        mode = "FOLLOW"
        for t0, b in stops:
            if t >= t0:
                mode = b
        return mode == "FOLLOW"
    n_follow = 0
    for k in range(int(sc.seconds * fps)):
        r = m.tick()
        if k < 40:                     # ground brain: the first frames arrive late
            start_on_target(follow, tracker)
        st = session.state
        moved = float(np.linalg.norm(world.pos - prev))
        prev = world.pos.copy()
        if world.t < warm or st is None:
            continue
        n += 1
        want = wants_follow(world.t)
        n_follow += want
        if r is not None and want:
            s0 = r.status.state.split(" ")[0]
            tid = r.status.target.track_id if r.status.target is not None else None
            if tid is None and s0.startswith("COASTING"):
                tid = follow.selector.locked_id
            if tid is not None and s0.startswith(("TRACKING", "COASTING", "TURNING")) and tracker.gt.get(tid) == 0:
                n_on += 1
            label = s0
        elif r is not None:
            label = r.status.state.split(" ")[0]
        else:
            label = "NO_FRAME"
        if brain == "ground" and cmdr.label:
            label = cmdr.label.split(" ")[0]
        states[label] = states.get(label, 0) + 1
        n_up += st.connected
        n_vid += st.video_fresh
        if st.connected:
            ctrl_ms.append(st.ctrl_latency_ms)
            outage = 0.0
        else:
            outage += 1.0 / fps
            longest = max(longest, outage)
            blind_m += moved
        max_d = max(max_d, st.distance_m)
        close += world.distance_to_target() < 2.0
    presses = session.presses
    cmd_ok = [p.delivered_t is not None and p.delivered_t - p.t + p.latency_ms / 1000 <= 1.0 for p in presses]
    fs = session.failsafe if brain == "onboard" else cmdr.failsafe
    clear = world.min_clearance
    out = {
        "link_pct": round(100 * n_up / n, 1),
        "outage_s": round(longest, 1),
        "video_pct": round(100 * n_vid / n, 1),
        "ctrl_p95_ms": round(float(np.percentile(ctrl_ms, 95)), 1) if ctrl_ms else None,
        "cmd_pct": round(100 * float(np.mean(cmd_ok)), 1) if presses else None,
        "cmd_delay_s": [None if p.delivered_t is None else round(p.delivered_t - p.t + p.latency_ms / 1000, 2)
                        for p in presses],
        "on_target_pct": round(100 * n_on / max(1, n_follow), 1),   # while the pilot wants FOLLOW
        "signal_lost": fs.triggers,
        "lost_rth": fs.rth_count,
        "resumed": fs.resumed,
        "blind_m": round(blind_m, 1),
        "held_s": round(session.guard.limited_s, 1) if session.guard is not None else 0.0,
        "max_dist_m": round(max_d),
        "hops": link.hops,
        "too_close_s": round(close / fps, 1),
        "clearance_m": None if not math.isfinite(clear) else round(float(clear), 2),
        "states": {k: round(v / fps, 1) for k, v in sorted(states.items())},
    }
    return out


def link_score(r: dict) -> float:
    """0-100: following (35), link up (25), live video (20), buttons obeyed (20,
    = link % when the scenario has none); -15 per signal-lost return-home (job
    aborted), up to -20 for flying blind, -5 per second too close, -50 touching
    an obstacle."""
    cmd = r["cmd_pct"] if r["cmd_pct"] is not None else r["link_pct"]
    v = 0.35 * r["on_target_pct"] + 0.25 * r["link_pct"] + 0.2 * r["video_pct"] + 0.2 * cmd
    v -= 15.0 * r["lost_rth"] + min(20.0, r["blind_m"] / 10.0) + 5.0 * r["too_close_s"]
    if r["clearance_m"] is not None and r["clearance_m"] < 0.3:
        v -= 50
    return round(max(0.0, min(100.0, v)), 1)


def _job(name, brain, label, profile):
    sc = next(s for s in LINK_SCENARIOS if s.name == name)
    fixes = dict(LADDER)[label]
    return run_link(sc, brain, fixes, profile)


def write_link_report() -> str:
    runs = []
    for f in sorted(os.listdir(BENCH_DIR)):
        if f.startswith("link-") and f.endswith(".json"):
            with open(os.path.join(BENCH_DIR, f)) as fh:
                runs.append(json.load(fh))
    runs.sort(key=lambda r: r["created"])
    L = ["# Radio link benchmark (suite 3)", "",
         "Mock-sim link scenarios, same seeds every run "
         "(`python tools/link_benchmark.py --version vN`). Each row of the ladder adds one fix to the row above.",
         "link = % time with control, outage = longest gap (s), video = % time the pilot's picture is live, "
         "cmd = % pilot buttons obeyed within 1 s, on = % time on the target, RTH = signal-lost return-homes "
         "(job aborted), blind = m flown out of contact, held = s the range guard held the drone back.", ""]
    for run in runs:
        L += [f"## {run['version']} ({run['profile']} radio): {run['notes']}", "",
              f"_{run['profile_about']}. {run['created'][:16]}, {run['machine']}_", ""]
        L += ["| fixes | " + " | ".join(f"{b} score" for b in run["brains"]) + " |",
              "|---|" + "---|" * len(run["brains"])]
        for label, _ in LADDER:
            cells = [str(run["scores"].get(b, {}).get(label, "")) for b in run["brains"]]
            if any(cells):
                L.append(f"| {label} | " + " | ".join(cells) + " |")
        L.append("")
        for sc in LINK_SCENARIOS:
            if not any(f"{sc.name}|{b}|none" in run["results"] for b in run["brains"]):
                continue
            L += [f"### {sc.name}", f"_{sc.about}_", "",
                  "| brain | fixes | score | link % | outage s | video % | ctrl p95 ms | cmd % | on % | RTH | resumed "
                  "| blind m | held s | max dist m | hops |",
                  "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
            for b in run["brains"]:
                for label, _ in LADDER:
                    x = run["results"].get(f"{sc.name}|{b}|{label}")
                    if x is None:
                        continue
                    c = lambda v: "" if v is None else v
                    L.append(f"| {b} | {label} | {link_score(x)} | {x['link_pct']} | {x['outage_s']} | {x['video_pct']} | "
                             f"{c(x['ctrl_p95_ms'])} | {c(x['cmd_pct'])} | {x['on_target_pct']} | {x['lost_rth']} | "
                             f"{x['resumed']} | {x['blind_m']} | {x['held_s']} | {x['max_dist_m']} | {x['hops']} |")
            L.append("")
    text = "\n".join(L)
    with open(os.path.join(BENCH_DIR, "LINK_REPORT.md"), "w") as fh:
        fh.write(text)
    return text


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--version", required=True)
    p.add_argument("--notes", default="")
    p.add_argument("--profile", choices=sorted(PROFILES), default="novatek")
    p.add_argument("--brain", choices=["onboard", "ground", "both"], default="both")
    p.add_argument("--fixes", default=None, help="comma-separated ladder rows to run (default: all)")
    p.add_argument("--only", default=None, help="comma-separated scenario names")
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--no-save", action="store_true")
    a = p.parse_args()
    brains = BRAINS if a.brain == "both" else (a.brain,)
    rows = [l for l, _ in LADDER] if a.fixes is None else a.fixes.split(",")
    only = None if a.only is None else set(a.only.split(","))
    todo = []
    for sc in LINK_SCENARIOS:
        if only is not None and sc.name not in only:
            continue
        for b in brains:
            for label in rows:
                if label == "+bridge" and b == "onboard":
                    continue           # bridging only changes the ground brain
                todo.append((sc.name, b, label))
    results = {}
    t_all = time.time()
    if a.jobs > 1:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(a.jobs) as pool:
            futs = {pool.submit(_job, n, b, l, a.profile): (n, b, l) for n, b, l in todo}
            for fu in futs:
                n, b, l = futs[fu]
                results[f"{n}|{b}|{l}"] = r = fu.result()
                print(f"{n:20s} {b:8s} {l:11s} score {link_score(r):5.1f}  link {r['link_pct']:5.1f}%  "
                      f"video {r['video_pct']:5.1f}%  on {r['on_target_pct']:5.1f}%  RTH {r['lost_rth']}", flush=True)
    else:
        for n, b, l in todo:
            t0 = time.time()
            results[f"{n}|{b}|{l}"] = r = _job(n, b, l, a.profile)
            print(f"{n:20s} {b:8s} {l:11s} score {link_score(r):5.1f}  link {r['link_pct']:5.1f}%  "
                  f"video {r['video_pct']:5.1f}%  on {r['on_target_pct']:5.1f}%  RTH {r['lost_rth']}  "
                  f"({time.time() - t0:.0f} s)", flush=True)
    scores = {}
    for b in brains:
        for label in rows:
            v = [link_score(r) for k, r in results.items() if k.split("|")[1] == b and k.split("|")[2] == label]
            if v:
                scores.setdefault(b, {})[label] = round(float(np.mean(v)), 1)
    print(f"\nscores ({a.profile}):")
    for b in brains:
        print(f"  {b:8s} " + "  ".join(f"{l} {s}" for l, s in scores.get(b, {}).items()))
    print(f"total {time.time() - t_all:.0f} s")
    if not a.no_save:
        rec = {"version": a.version, "notes": a.notes, "profile": a.profile,
               "profile_about": PROFILES[a.profile].about, "brains": list(brains),
               "created": datetime.now().isoformat(timespec="seconds"),
               "machine": f"{platform.system()} {platform.machine()} py{platform.python_version()}",
               "scores": scores, "results": results}
        with open(os.path.join(BENCH_DIR, f"link-{a.version}.json"), "w") as fh:
            json.dump(rec, fh, indent=1)
        write_link_report()
        print(f"saved benchmarks/link-{a.version}.json and benchmarks/LINK_REPORT.md")


if __name__ == "__main__":
    main()
