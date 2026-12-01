"""Radio link domain models: the pilot <-> drone link (control up, telemetry and
video down), the radios that carry it, and the things that interfere with it.

Pure data, no I/O. Units: dBm, dB, MHz, Mbit/s, metres, seconds.
World frame as everywhere else: x = east, y = north, z = up.

The radio profiles are ASSUMED numbers, picked to behave like each class of
radio (see README "Radio link"): they are not measured from real hardware.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Optional

BANDS = ("2.4", "5.8")
# Channels we may use (20 MHz wide), and their centre frequency in MHz.
CHANNELS = {
    "2.4": {1: 2412.0, 6: 2437.0, 11: 2462.0},
    "5.8": {149: 5745.0, 153: 5765.0, 157: 5785.0, 161: 5805.0, 165: 5825.0},
}


def channel_freq(band: str, channel: int) -> float:
    """Centre frequency of any Wi-Fi channel number in the band (also the ones
    interferers sit on, e.g. 2.4 GHz channel 3)."""
    if band == "2.4":
        return 2407.0 + 5.0 * channel
    return 5000.0 + 5.0 * channel


@dataclass(frozen=True)
class RadioProfile:
    """One kind of radio link. Same profile on the controller and the drone."""
    name: str
    about: str
    bands: tuple = ("2.4", "5.8")
    tx_dbm: float = 20.0                # transmit power, each end
    pilot_gain_dbi: float = 2.0         # controller / phone antenna gain
    drone_gain_dbi: float = 2.0         # one drone antenna
    noise_figure_db: float = 7.0
    bandwidth_mhz: float = 20.0
    mcs_offset_db: float = 0.0          # < 0 = better coding than plain Wi-Fi (needs less SINR)
    streams: int = 1                    # MIMO spatial streams at high SINR
    diversity_antennas: int = 1         # drone antennas usable when the diversity fix is on
    ctrl_threshold_db: float = 4.0      # SINR where a control packet is lost 10% of the time
    video_max_mbps: float = 8.0         # best the encoder can do
    video_min_mbps: float = 1.0         # least it can go down to (adaptive bitrate)
    fixed_video_mbps: float = 6.0       # bitrate without the adaptive-bitrate fix
    encoder_ms: float = 40.0            # camera chip compression delay
    gop_s: float = 1.0                  # keyframe interval: a broken frame freezes the picture until the next
    start_band: str = "2.4"             # band / channel used when hopping is off
    start_channel: int = 6
    loss_timeout_s: float = 3.0         # no control for this long = "signal lost" (failsafe)


PROFILES = {
    # DJI Air 3-like: O4-style dual band, strong robust coding, 2 tx / 4 rx antennas.
    "air3": RadioProfile("air3", "Air 3-style dual-band link (O4-like), 2 streams, 4 drone antennas",
                         tx_dbm=26.0, pilot_gain_dbi=3.0, drone_gain_dbi=2.0, noise_figure_db=5.0,
                         mcs_offset_db=-3.0, streams=2, diversity_antennas=4, ctrl_threshold_db=-1.0,
                         video_max_mbps=20.0, video_min_mbps=1.0, fixed_video_mbps=12.0, encoder_ms=30.0,
                         gop_s=0.5),
    # Toy / cheap drone: 2.4 GHz Wi-Fi straight to a phone.
    "wifi": RadioProfile("wifi", "Cheap 2.4 GHz Wi-Fi drone streaming to a phone",
                         bands=("2.4",), tx_dbm=16.0, pilot_gain_dbi=-2.0, drone_gain_dbi=1.0,
                         noise_figure_db=8.0, streams=1, diversity_antennas=2, ctrl_threshold_db=4.0,
                         video_max_mbps=6.0, video_min_mbps=0.8, fixed_video_mbps=4.0, encoder_ms=60.0),
    # Novatek camera chip (H.265 encoder) + a separate dual-band Wi-Fi module.
    # Novatek makes the camera SoC, not the radio (see the Novatek research doc).
    "novatek": RadioProfile("novatek", "Novatek camera SoC (H.265) + dual-band 2x2 Wi-Fi module",
                            tx_dbm=18.0, pilot_gain_dbi=0.0, drone_gain_dbi=2.0, noise_figure_db=7.0,
                            streams=2, diversity_antennas=2, ctrl_threshold_db=4.0,
                            video_max_mbps=12.0, video_min_mbps=1.0, fixed_video_mbps=8.0, encoder_ms=80.0),
}

FIXES = ("hop", "abr", "diversity", "aim", "guard", "ladder", "bridge")
FIX_ABOUT = {
    "hop": "band and channel hopping: jump to the cleanest channel, switch 2.4 <-> 5.8 GHz",
    "abr": "adaptive video bitrate + error correction; control always goes first",
    "diversity": "use the best of several drone antennas each moment",
    "aim": "app arrow tells the pilot where to point the controller; pilot follows after ~2 s",
    "guard": "range guard: never fly on its own to a spot predicted to lose the link",
    "ladder": "smart failsafe: on loss fly back to the last good-signal spot, resume if the link returns",
    "bridge": "ground brain: predict the target through dropped video frames",
}
DEFAULT_FIXES = ("guard",)   # Evan 2026-12-01: never fly out of range on its own


@dataclass(frozen=True)
class Interferer:
    """Something else transmitting. channel None = spreads over the whole band
    (Bluetooth hopping, a jammer, a power line's noise)."""
    pos: tuple                          # (x, y, z)
    band: str = "2.4"                   # "2.4" | "5.8" | "both"
    channel: Optional[int] = 6
    eirp_dbm: float = 20.0
    duty: float = 0.5                   # fraction of time on
    burst_s: float = 0.05               # mean length of one "on" burst
    kind: str = "wifi"                  # wifi | bluetooth | powerline | jammer
    start_s: float = 0.0
    end_s: float = 1e9


@dataclass
class PilotConfig:
    """Where the pilot stands and what they do. facing: compass deg the pilot
    (and the controller) faces, as a function of time; None = faces the drone's
    start position and keeps facing that way."""
    pos: tuple = (0.0, 0.0, 1.2)
    facing: Optional[Callable[[float], float]] = None
    commands: tuple = ()                # ((t, "STOP" | "FOLLOW" | "RTH"), ...)
    reaction_s: float = 2.0             # how fast they react to the aim hint


@dataclass(frozen=True)
class LinkGeometry:
    """What the world says about the path between pilot and drone right now."""
    pilot_pos: tuple
    drone_pos: tuple
    drone_yaw: float                    # rad
    drone_speed: float                  # m/s
    obstruction_db: dict = field(default_factory=dict)   # band -> dB lost to walls, trees, pillars
    walls: int = 0                      # how many solid things the line crosses
    multipath: float = 0.0              # 0 open field .. 1 city street (fading depth)


@dataclass
class LinkState:
    """The link right now, as both ends see it."""
    t: float = 0.0
    band: str = "2.4"
    channel: int = 6
    distance_m: float = 0.0
    rssi_dbm: float = -50.0             # signal at the controller
    sinr_db: float = 30.0               # downlink (video / telemetry), at the controller
    sinr_up_db: float = 30.0            # uplink (control), at the drone
    margin_db: float = 30.0             # smoothed uplink SINR above what control needs
    connected: bool = True              # a control packet got through in the last 0.5 s
    lost_s: float = 0.0                 # time since the last control packet got through
    ctrl_latency_ms: float = 10.0
    video_mbps: float = 0.0             # bitrate the encoder is using
    video_label: str = "-"              # 1080p / 720p / 480p / 360p / frozen
    video_age_ms: float = 0.0           # how old the picture on the pilot's screen is
    video_fresh: bool = True            # picture moving and under 300 ms old
    video_frame_ok: bool = True         # this tick's frame reached the ground
    telem_age_s: float = 0.0
    events: list = field(default_factory=list)   # "hop 2.4/6 -> 5.8/157" etc. this tick
