"""The pilot <-> drone radio link, step by step (every camera tick).

A link budget, not a coin flip: a fix only helps if it changes something
physical (power, noise, path, timing).

    signal   = tx power + antenna gains - path loss - walls/trees - pilot's body
               - antenna pattern (controller aim, drone heading) + fading
    noise    = thermal floor + every interferer that is on, per band and channel
    SINR     -> data rate the link can hold -> packet loss -> retries, delay
    streams  control up (50 Hz), telemetry down (10 Hz), video down (queue,
             freezes until the next keyframe when a frame breaks)

Path loss uses free space up to the two-ray crossover distance and 40 dB per
decade beyond it, so a drone flying low far away loses signal much faster
than one flying high (ground reflection), as real links do.

The fixes it owns (others live in link_guard / link_failsafe):
    hop        measure every channel, jump to the cleanest, switch bands
    abr        adaptive video bitrate + forward error correction + short GOP
    diversity  pick the best of several drone antennas, moment by moment
    aim        pilot turns to face the drone and tilts the antennas (2 s late)
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from drone_core.domain.radio import (CHANNELS, DEFAULT_FIXES, Interferer, LinkGeometry, LinkState, PilotConfig,
                                     RadioProfile, channel_freq)

# 802.11n-style rate table for 20 MHz, one stream: (SINR needed dB, Mbit/s)
MCS = ((5.0, 6.5), (8.0, 13.0), (10.0, 19.5), (13.0, 26.0), (17.0, 39.0), (21.0, 52.0), (23.0, 58.5), (25.0, 65.0))
BODY_DB = {"2.4": 10.0, "5.8": 14.0}            # pilot's body between controller and drone
WIFI_CCA_DBM = -82.0                             # Wi-Fi radios wait while they hear this much


def to_mw(dbm):
    return 10.0 ** (np.asarray(dbm, float) / 10.0)


def to_db(mw):
    return 10.0 * np.log10(np.maximum(mw, 1e-30))


def per(sinr_db: float, thr_db: float) -> float:
    """Packet error rate: 10% at the threshold, falling fast above it."""
    x = 1.2 * (sinr_db - thr_db + 1.83)
    return float(1.0 / (1.0 + math.exp(min(60.0, max(-60.0, x)))))


def path_loss_db(d3: float, f_mhz: float, h_tx: float, h_rx: float) -> float:
    """Free space to the two-ray crossover, then 40 dB/decade (ground reflection)."""
    d = max(d3, 1.0)
    fspl = 20.0 * math.log10(d) + 20.0 * math.log10(f_mhz) - 27.55
    lam = 300.0 / f_mhz
    dc = 4.0 * math.pi * max(h_tx, 0.5) * max(h_rx, 0.5) / lam
    if d > dc:
        fspl += 20.0 * math.log10(d / dc)
    return fspl


def interferer_loss_db(d3: float, f_mhz: float) -> float:
    """Interferers sit near the ground among things: a bit worse than free space."""
    d = max(d3, 1.0)
    return 22.0 * math.log10(d) + 20.0 * math.log10(f_mhz) - 27.55


def bearing(a, b) -> float:
    """Compass bearing a -> b (rad, 0 = north, clockwise)."""
    return math.atan2(b[0] - a[0], b[1] - a[1])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class _Video:
    queue_bits: float = 0.0
    freeze_until: float = -1.0
    goodput_avg: float = 0.0
    bitrate: float = 0.0


class RadioLink:
    def __init__(self, profile: RadioProfile, fixes=DEFAULT_FIXES, seed: int = 0):
        self.p = profile
        self.fixes = set(fixes)
        self.rng = np.random.default_rng(seed)
        self.band, self.channel = profile.start_band, profile.start_channel
        n_ant = profile.diversity_antennas if "diversity" in self.fixes else 1
        self.n_ant = max(1, n_ant)
        self._g = (self.rng.normal(size=self.n_ant) + 1j * self.rng.normal(size=self.n_ant)) / math.sqrt(2)
        self._on: dict = {}
        self._i_est: dict = {}           # (band, ch) -> smoothed interference mW (worse end)
        self._sinr_est: Optional[float] = None
        self._margin: Optional[float] = None
        self._last_ctrl_ok = 0.0
        self._last_telem_ok = 0.0
        self._last_hop_t = -1e9
        self._blackout_until = -1.0
        self._aim = None                 # (yaw, elev) the pilot points the controller
        self._aim_t = -1e9
        self._facing0 = None
        self._t = None
        self.video = _Video(bitrate=profile.fixed_video_mbps)
        self.state = LinkState(band=self.band, channel=self.channel)
        self.ctrl_ok = True              # a control packet got through this tick
        self.telem_ok = True
        self.hops = 0

    # --- pieces ------------------------------------------------------------
    def _freq(self, band=None, ch=None) -> float:
        return CHANNELS[band or self.band][ch if ch is not None else self.channel]

    def _noise_dbm(self) -> float:
        p = self.p
        return -174.0 + 10.0 * math.log10(p.bandwidth_mhz * 1e6) + p.noise_figure_db

    def _update_interferers(self, now: float, dt: float, interferers) -> list:
        on = []
        for i, it in enumerate(interferers):
            active = it.start_s <= now < it.end_s
            s = self._on.get(i, self.rng.random() < it.duty)
            if it.duty >= 0.999:
                s = True
            else:
                p_off = min(1.0, dt / max(it.burst_s, 1e-3))
                p_on = min(1.0, dt / max(it.burst_s * (1 - it.duty) / max(it.duty, 1e-3), 1e-3))
                s = (self.rng.random() >= p_off) if s else (self.rng.random() < p_on)
            self._on[i] = s
            on.append(active and s)
        return on

    def _interference_mw(self, rx_pos, band: str, ch: int, interferers, on) -> tuple[float, float]:
        """(interference landing in our channel mW, share of airtime a Wi-Fi radio
        would wait for co-channel traffic it can hear)."""
        f = CHANNELS[band][ch]
        tot, busy = 0.0, 0.0
        for it, is_on in zip(interferers, on):
            if it.band not in (band, "both"):
                continue
            if it.channel is None:
                overlap = 1.0
            else:
                df = abs(channel_freq(band, it.channel) - f)
                overlap = max(0.0, 1.0 - df / 20.0) + 1e-3     # adjacent channels leak a little
            d = math.dist(rx_pos, it.pos)
            p_rx = it.eirp_dbm - interferer_loss_db(d, f) + 10.0 * math.log10(overlap)
            if is_on:
                tot += float(to_mw(p_rx))
            if it.kind == "wifi" and overlap > 0.5 and p_rx > WIFI_CCA_DBM:
                busy += it.duty
        return tot, min(0.8, busy)

    def _pilot_loss_db(self, now: float, pilot: PilotConfig, geo: LinkGeometry, band: str) -> float:
        az = bearing(geo.pilot_pos, geo.drone_pos)
        horiz = math.hypot(geo.drone_pos[0] - geo.pilot_pos[0], geo.drone_pos[1] - geo.pilot_pos[1])
        elev = math.atan2(geo.drone_pos[2] - geo.pilot_pos[2], max(horiz, 0.1))
        if self._facing0 is None:
            self._facing0 = az
        facing = math.radians(pilot.facing(now)) if pilot.facing is not None else self._facing0
        if "aim" in self.fixes:
            if self._aim is None or now - self._aim_t >= pilot.reaction_s:
                self._aim, self._aim_t = (az, elev), now   # pilot turns + tilts to where the arrow pointed
            facing, aim_el = self._aim
        else:
            aim_el = 0.0                                   # antennas straight up
        off = abs(wrap(az - facing))
        loss = 3.0 * (1.0 - math.cos(off))                 # flat-panel controller antennas: weaker to the side / back
        if off > math.pi / 2:
            loss += BODY_DB[band] * (off - math.pi / 2) / (math.pi / 2)
        c = max(math.cos(elev - aim_el), 0.18)             # dipole null along its axis (overhead)
        loss += min(15.0, -20.0 * math.log10(c))
        return loss

    def _drone_gain_mw(self, geo: LinkGeometry, f_mhz: float, dt: float) -> float:
        """Antenna pattern x fading, best antenna if diversity is on, averaged over the tick."""
        rel = wrap(bearing(geo.drone_pos, geo.pilot_pos) - geo.drone_yaw)
        angles = np.array([math.pi + 2 * math.pi * k / self.n_ant for k in range(self.n_ant)])
        patt = to_mw(-2.0 * (1.0 - np.cos(rel - angles)))           # 0 .. -4 dB
        lam = 300.0 / f_mhz
        fd = (geo.drone_speed + 0.5) / lam
        rho = math.exp(-2.0 * fd * dt)
        kdb = 10.0 - 13.0 * geo.multipath                           # Rician K: open 10 dB, street -3 dB
        k = 10.0 ** (kdb / 10.0)
        los, sc = math.sqrt(k / (k + 1)), math.sqrt(1 / (k + 1))
        cn = lambda n: (self.rng.normal(size=n) + 1j * self.rng.normal(size=n)) / math.sqrt(2)
        self._g = rho * self._g + math.sqrt(1 - rho * rho) * cn(self.n_ant)
        subs = [self._g] + ([cn(self.n_ant) for _ in range(3)] if rho < 0.5 else [])
        p = [np.max(patt * np.abs(los + sc * g) ** 2) for g in subs]
        return float(np.mean(p))

    def _signal_dbm(self, now, pilot, geo, band, ch, fade_mw) -> float:
        p = self.p
        f = CHANNELS[band][ch]
        d3 = math.dist(geo.pilot_pos, geo.drone_pos)
        pl = path_loss_db(d3, f, geo.pilot_pos[2], geo.drone_pos[2])
        return (p.tx_dbm + p.pilot_gain_dbi + p.drone_gain_dbi - pl - geo.obstruction_db.get(band, 0.0)
                - self._pilot_loss_db(now, pilot, geo, band) + float(to_db(fade_mw)))

    def _rate(self, sinr_est: float) -> tuple[float, float]:
        """Rate adaptation (every Wi-Fi radio does this): (Mbit/s, threshold dB)."""
        off = self.p.mcs_offset_db
        best = (MCS[0][1] * 0.5, MCS[0][0] + off - 3.0)          # extra-robust fallback rate
        for thr, r in MCS:
            if sinr_est - 4.0 >= thr + off:
                mult = 2 if (self.p.streams >= 2 and sinr_est >= thr + off + 6.0) else 1
                best = (r * mult * self.p.bandwidth_mhz / 20.0, thr + off)
        return best

    # --- main step -----------------------------------------------------------
    def step(self, now: float, geo: LinkGeometry, interferers=(), pilot: Optional[PilotConfig] = None) -> LinkState:
        p = self.p
        pilot = pilot or PilotConfig(pos=geo.pilot_pos)
        dt = 0.05 if self._t is None else max(1e-3, now - self._t)
        self._t = now
        events = []
        on = self._update_interferers(now, dt, interferers)
        noise_mw = float(to_mw(self._noise_dbm()))

        fade = self._drone_gain_mw(geo, self._freq(), dt)
        # measure every channel we may use (a real radio scans in the gaps)
        best = None
        for band in p.bands:
            for ch in CHANNELS[band]:
                ip, bp = self._interference_mw(geo.pilot_pos, band, ch, interferers, on)
                idr, bd = self._interference_mw(geo.drone_pos, band, ch, interferers, on)
                worse = max(ip, idr)
                old = self._i_est.get((band, ch), worse)
                self._i_est[(band, ch)] = 0.85 * old + 0.15 * worse
                if band == self.band and ch == self.channel:
                    cur = (ip, idr, max(bp, bd))
                if "hop" in self.fixes:
                    s = self._signal_dbm(now, pilot, geo, band, ch, 1.0)
                    pred = s - float(to_db(noise_mw + self._i_est[(band, ch)]))
                    if best is None or pred > best[0]:
                        best = (pred, band, ch)
        i_pilot, i_drone, busy = cur
        s = self._signal_dbm(now, pilot, geo, self.band, self.channel, fade)
        sinr_down = s - float(to_db(noise_mw + i_pilot))
        sinr_up = s - float(to_db(noise_mw + i_drone))

        if "hop" in self.fixes and now - self._last_hop_t >= 0.5 and best is not None:
            s_cur = self._signal_dbm(now, pilot, geo, self.band, self.channel, 1.0)
            cur_pred = s_cur - float(to_db(noise_mw + self._i_est[(self.band, self.channel)]))
            if best[0] > cur_pred + 3.0 and (best[1], best[2]) != (self.band, self.channel):
                events.append(f"hop {self.band}/{self.channel} -> {best[1]}/{best[2]}")
                self.band, self.channel = best[1], best[2]
                self._blackout_until = now + 0.04           # retune: one short gap
                self.hops += 1
            self._last_hop_t = now
        blackout = now < self._blackout_until

        # control (up, 50 Hz, up to 3 retries) and telemetry (down, 10 Hz)
        pc = per(sinr_up, p.ctrl_threshold_db) ** 4
        n_ctrl = max(1, int(round(50 * dt)))
        self.ctrl_ok = (not blackout) and any(self.rng.random() > pc for _ in range(n_ctrl))
        if self.ctrl_ok:
            self._last_ctrl_ok = now
        pt = per(sinr_down, p.ctrl_threshold_db) ** 4
        self.telem_ok = (not blackout) and self.rng.random() > pt ** max(1, int(round(10 * dt * 2)))
        if self.telem_ok:
            self._last_telem_ok = now
        retries = sum(per(sinr_up, p.ctrl_threshold_db) ** k for k in (1, 2, 3))
        ctrl_ms = 8.0 + 2.0 * retries + 4.0 * busy + float(self.rng.exponential(1.0))

        # video (down)
        v = self.video
        est = sinr_down if self._sinr_est is None else 0.8 * self._sinr_est + 0.2 * sinr_down
        self._sinr_est = est
        rate, thr = self._rate(est)
        pv = per(sinr_down, thr)
        goodput = 0.0 if blackout else rate * (1.0 - pv) * (1.0 - busy) * 0.9
        v.goodput_avg = goodput if v.goodput_avg == 0 else 0.9 * v.goodput_avg + 0.1 * goodput
        abr = "abr" in self.fixes
        if abr:
            v.bitrate = float(np.clip(0.7 * v.goodput_avg, p.video_min_mbps, p.video_max_mbps))
        else:
            v.bitrate = p.fixed_video_mbps
        v.queue_bits += v.bitrate * dt
        v.queue_bits -= min(v.queue_bits, goodput * dt)
        age = (v.queue_bits / goodput if goodput > 1e-6 else 9.9) + (p.encoder_ms + 5.0) / 1000.0
        cap = 0.25 if abr else 0.6
        if age > cap:                                   # queue overflow: frames thrown away
            v.queue_bits = 0.0
            v.freeze_until = max(v.freeze_until, now + (0.15 if abr else self.rng.uniform(0.2, p.gop_s)))
            age = (p.encoder_ms + 5.0) / 1000.0
        resid = pv ** (3 if abr else 2)                 # FEC with abr, one retry without
        k_pk = max(1.0, v.bitrate * 1e6 / 30.0 / 12000.0)
        pf = 1.0 - (1.0 - resid) ** k_pk
        if self.rng.random() < 1.0 - (1.0 - pf) ** (30.0 * dt):
            v.freeze_until = max(v.freeze_until, now + (0.1 if abr else self.rng.uniform(0.0, p.gop_s)))
        frame_ok = (not blackout) and goodput > 0.05 and now >= v.freeze_until
        fresh = frame_ok and age < 0.3

        # Margin as a radio measures it: signal (RSSI) against the noise floor plus the
        # AVERAGE interference on the channel, not each 20 ms Wi-Fi burst.
        i_avg = self._i_est[(self.band, self.channel)]
        m = s - float(to_db(noise_mw + i_avg)) - p.ctrl_threshold_db
        self._margin = m if self._margin is None else 0.9 * self._margin + 0.1 * m
        lost = now - self._last_ctrl_ok
        b = v.bitrate
        label = ("1080p" if b >= 6 else "720p" if b >= 3 else "480p" if b >= 1.5 else "360p") if frame_ok else "frozen"
        self.state = LinkState(
            t=now, band=self.band, channel=self.channel,
            distance_m=math.dist(geo.pilot_pos, geo.drone_pos),
            rssi_dbm=s, sinr_db=sinr_down, sinr_up_db=sinr_up, margin_db=self._margin,
            connected=lost < 0.5, lost_s=lost, ctrl_latency_ms=ctrl_ms,
            video_mbps=b, video_label=label, video_age_ms=age * 1000.0, video_fresh=fresh,
            video_frame_ok=frame_ok, telem_age_s=now - self._last_telem_ok, events=events)
        return self.state

    # --- for the range guard ---------------------------------------------------
    def predicted_loss_db(self, pilot_pos, drone_pos) -> float:
        """Distance + ground loss on the current channel (no walls, no fading)."""
        return path_loss_db(math.dist(pilot_pos, drone_pos), self._freq(), pilot_pos[2], drone_pos[2])
