# Link guard: handheld link-loss prototype

A real, physical version of the sim's range guard, built from Evan's sketch (6 pages,
2026-12-12). A **stick plays the drone**: a person walks it around while the
**controller** warns *before* the radio link is lost, points at the best path to the
drone, and shows what the drone does once the link is gone. A **PC** shows a 3-D signal
map of the room, the live signal, and the drone's last camera picture.

![PC view, fake mode](results/pc_view_fake.png)

## What it does (from the sketch)

| Sketch | Built as |
|---|---|
| Stick with a board, a receiver, a directional antenna and a camera | ESP32-CAM (omni receiver + camera) + aim board (directional sender on a pan-tilt servo) |
| Controller with a joystick, UP/DOWN, a screen and an antenna, sending to the PC | ESP32 + 2.8" screen + joystick + 2 buttons (omni receiver) + aim board (directional sender on servos), USB to the PC |
| Signal bars: green low, yellow medium + 3-D arrow, red "!" high (the user moves or the drone returns), grey crossed out lost (show last seen) | Same 4 bars and colours. Yellow means "you will be short of signal soon", not just "weak now" (see *Predicting* below) |
| 3-D arrow toward the best direct path or wall bounce | The aim board finds it by listening through its directional antenna, and the screen draws it as a 3-D arrow ("RIGHT 40 UP 10") |
| Lost signal: enough battery = idle + arrow; low battery = return to the user's last spot + arrow | The stick's LEDs say HOVER (yellow blink) or RETURN (red fast blink). On the PC map, the drone flies back along its breadcrumb trail. The arrow stays on the last direction it was seen in, greyed out |
| PC: signal strength map, live signal, cache of the last camera view | `pc/linkguard_view.py`: a 3-D particle map you can rotate, a 40 s graph, and the last JPEG ("LAST SEEN 12 s ago") |
| Directional sender + omni receiver on each unit; the sender points at the last received signal and only scans when the signal is lost (Evan, 2026-12-12) | Two ESP32s per unit, see below |

### Why two ESP32s per unit

An ESP32 has **one radio and one antenna port**, so it can't have a separate sending
antenna and receiving antenna. The other option is an RF switch that flips one radio
between two antennas on every packet. That needs RF soldering and microsecond timing,
and the modules are hard to buy here. So each unit has:

- **Main board, omni antenna:** RECEIVES the other unit, and runs the screen, the logic and the camera.
- **Aim board, directional antenna on a pan-tilt servo:** SENDS what the main board passes it over a
  3-wire serial link. It also listens through its directional antenna, because only a
  directional antenna can tell which way the signal comes from, and that is how it knows where to point.

Bonus: the omni main board keeps listening while the aim board sweeps. If an aim board
isn't connected yet, the main board sends through its own antenna, **so you can build
everything without servos first**.

### Predicting (the sim's RangeGuard, ported)

The meter keeps about **10 dB of spare signal ("margin")** above the level where packets start to drop.
It works out the margin from the worse direction of the two (controller to drone, drone to controller).
The floor is learned from where packets really drop.
- **Trend:** a straight-line fit over 8 s. Yellow comes on when the margin is *forecast* to cross 10 dB within 5 s,
  and red when it is forecast to hit 0 dB. The forecast can add at most 6 dB on top of "now", and it must hold for 1 s,
  because signal wobbles by itself (see the tests).
- **Map forecast (PC):** the PC sends the controller the weakest margin it has recorded along where the drone
  is heading in the next 3 s (`F,<dB>`). The second time you walk toward a bad doorway, the warning comes
  *before* the signal drops. This is the RangeGuard's "predicted margin at the next position".
- The screen also shows a countdown: "yellow in ~6 s".

## Test results (no hardware: `firmware/test_host/`, full output in `results/host_tests.txt`)

**Warning time before the link actually drops** (300 simulated walks per row, median / worst 10 %):

| Walk | Yellow: plain 10 dB line → with trend | Red: plain → with trend |
|---|---|---|
| Open field | 30.1 → **34.7 s** | 14.9 → 15.0 s |
| Open field, body blocking | 19.9 → **22.9 s** | 9.1 → 9.7 s |
| Indoors, through 2 walls | 5.9 → 6.6 s | 1.7 → 2.3 s |
| Brisk walk, 2 m/s | 14.7 → **16.5 s** | 7.4 → 8.0 s |

There was no case where the link dropped with no warning at all. Being honest about it: most of the warning comes from keeping **10 dB spare**.
The trend adds 1 to 5 s of yellow. Walls make the signal drop in a single step, so indoors the
trend can't see it coming. That is what the **map forecast** is for: it knows the wall from your last visit.
The trend costs nuisance yellows when standing with 20 dB spare (0.3 → 1.0 per minute).

**Servo-aimed sender** (200 simulated 2-minute walks; the other unit walks around, and sometimes
goes behind a wall for 2 to 5 s):

| Sender | Controller (pilot faces the drone) | Stick (the walker faces where they walk) |
|---|---|---|
| Omni | 2.0 dB | 2.0 dB |
| Directional, fixed | 6.1 dB | −4.7 dB |
| **Directional on servo (this design)** | **5.6 dB** | −1.1 dB (180° servo) / **2.0 dB (270° servo)** |
| Servo + send through omni while sweeping | 5.0 dB | 1.3 dB |

- **Controller:** aiming gives **+3.6 dB over omni** (about 1.5x the range in open air), as good as a pilot holding a
  fixed directional antenna perfectly on target, but hands-free and including wall bounces.
- **Stick:** the walker often has the pilot behind them, so a 180° servo can't reach. With a **270° servo**
  it only matches omni. **Buy a 270° servo for the stick's pan axis.** The firmware also sends through the omni antenna
  while the stick sweeps.
- After a blackout, the servo points within 30° again after a median of 1.6 s (90 % within 5.2 s).

Earlier version of the arrow, aimed by hand: after two slow sweeps it pointed within 11° median of the best path, and
498 of 500 runs landed inside the antenna's beam (`lg_pointer.h`, still used for the arrow maths).

## Parts list (both units)

Prices are rough NT$ estimates for Shopee / Ruten / Guanghua (光華) in Dec 2026. Check before you buy.

**Controller**
| # | Part | Search for | NT$ |
|---|---|---|---|
| 1 | ESP32 DevKit (WROOM-32, CP2102 or CH340): main | ESP32 開發板 WROOM-32 | 150–250 |
| 1 | ESP32 **WROOM-32U** DevKit (IPEX antenna socket): aim | ESP32-WROOM-32U 開發板 | 250–400 |
| 1 | 2.4 GHz small panel/patch antenna, 7–9 dBi, SMA, **under 60 g** | 2.4G 平板天線 定向 SMA | 200–450 |
| 1 | IPEX (U.FL) to SMA pigtail, 10–15 cm | IPEX轉SMA 轉接線 | 30–60 |
| 1 | Pan-tilt bracket + 2× SG90 (or MG90S) | SG90 雲台 支架 | 120–250 |
| 1 | MPU-6050 (GY-521) | GY-521 MPU6050 | 50–90 |
| 1 | 2.8" ILI9341 SPI TFT 240×320 | 2.8吋 TFT ILI9341 SPI | 250–400 |
| 1 | Joystick module KY-023 | 搖桿模組 | 25–50 |
| 2 | 12 mm push buttons | 輕觸開關 12mm | 10–20 |
| 1 | Active buzzer module (high-level trigger) | 有源蜂鳴器模組 高電平 | 15–30 |
| 1 | 470–1000 µF capacitor (servo power) | 電解電容 1000uF | 5–10 |

**Stick ("drone")**
| # | Part | Search for | NT$ |
|---|---|---|---|
| 1 | ESP32-CAM (AI-Thinker, OV2640) **+ ESP32-CAM-MB** USB board | ESP32-CAM MB | 250–400 |
| 1 | ESP32-WROOM-32U DevKit: aim | ESP32-WROOM-32U 開發板 | 250–400 |
| 1 | Panel antenna + IPEX-SMA pigtail (as above) | | 230–510 |
| 1 | **270° servo** for pan (micro size) + 1× SG90 for tilt + pan-tilt bracket | 270度 舵機 MG90S / SG90 雲台 | 200–350 |
| 1 | MPU-6050 (GY-521) | | 50–90 |
| 1 | WS2812B 8-LED stick | WS2812B 8位 燈條 | 30–60 |
| 1 | Active buzzer module | | 15–30 |
| 1 | Capacitor 470–1000 µF | | 5–10 |
| 1 | Stick: selfie stick / 20 mm PVC pipe (特力屋) / broom handle | | 50–150 |

**Shared:** 2 power banks with 2 USB outputs each (you probably have them), 2 breadboards or perfboards (NT$60–120),
2 packs of dupont wires M-F and F-F (NT$60–100), 4 USB **data** cables, one per board (NT$150–250), plus zip ties,
velcro and double-sided tape (NT$100).

**Total: about NT$2,800–4,800** plus power banks.

## Wiring

Servos take power from the **power bank's 5 V, not the ESP32's pin**. Put the 1000 µF capacitor
across the servo 5 V and GND, and **join all the grounds** in each unit.
Link wires cross over: TX goes to RX.

**Controller main board (ESP32 DevKit)**
| Part | Pin → ESP32 |
|---|---|
| TFT ILI9341 | VCC→3V3, GND→GND, CS→**5**, RESET→3V3, DC→**4**, SDI/MOSI→**23**, SCK→**18**, LED→3V3, SDO/MISO→19 (optional) |
| Joystick | +5V pin → **3V3** (not 5 V), GND, VRx→**34**, VRy→**35**, SW→**32** |
| UP / DOWN buttons | **25** ↔ GND, **26** ↔ GND |
| Buzzer module | VCC→3V3, GND, I/O→**27** |
| Link to aim board | **16** (RX) ← aim 17, **17** (TX) → aim 16, GND ↔ GND |
| PC | USB cable |

**Aim board (ESP32-WROOM-32U), same in both units**
| Part | Pin |
|---|---|
| Pan servo signal (orange) | **25** |
| Tilt servo signal | **26** |
| Servo red / brown | power bank 5 V / GND (+ capacitor) |
| MPU-6050 | VCC→3V3, GND, SDA→**21**, SCL→**22**. Mount it flat, with its printed **Y arrow pointing to the unit's front** |
| Antenna | IPEX pigtail → panel antenna on the bracket |
| Link to main | **16** (RX) ← main TX, **17** (TX) → main RX, GND |
| Power | USB from the power bank |

**Stick main board (ESP32-CAM)**
| Part | Pin |
|---|---|
| WS2812 stick | 5V→5V, GND, DIN→**13** |
| Buzzer module | VCC→3V3, GND, I/O→**2** (if flashing fails, unplug this wire while uploading) |
| Link to aim board | **14** (RX) ← aim 17, **15** (TX) → aim 16, GND |
| Power | 5 V from the power bank (or the MB board's USB while testing) |

## Build and flash (VS Code + PowerShell)

1. Install the **PlatformIO IDE** extension in VS Code. Plug in a board. If no COM port appears, install the
   CP210x or CH340 USB driver.
2. **File → Open Folder** → `hardware\link-guard\firmware`. The first build downloads the ESP32 tools (about 10 min).
3. Terminal (Ctrl+`):
   ```powershell
   pio device list                                    # find the COM ports
   pio run -e controller -t upload --upload-port COM5
   pio run -e stick -t upload --upload-port COM6      # ESP32-CAM sitting on its MB board
   pio run -e aim_controller -t upload --upload-port COM7
   pio run -e aim_stick -t upload --upload-port COM8
   ```
   If `pio` isn't found, use the PlatformIO sidebar (Project Tasks → env → Upload) or
   `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"`.
4. PC app:
   ```powershell
   cd hardware\link-guard\pc
   python -m venv .venv; .venv\Scripts\Activate.ps1
   pip install -r requirements.txt
   python linkguard_view.py --fake        # try it now, no hardware
   python linkguard_view.py --port COM5   # the controller
   ```
   Close the PlatformIO serial monitor first: only one program can use the COM port.

**Build order (each step works on its own):**
1. **Day 1:** two main boards only. They send through their own omni antennas. Check that the bars, the PC graph, the camera picture and the lost behaviour all work.
2. **Day 2:** add the aim boards and servos. Power up **holding each unit still** for 1 s (gyro check).
   If a servo turns the wrong way, add `-DPAN_SIGN=-1` or `-DTILT_SIGN=-1` to that env's `build_flags`.
   The aim board's LED on GPIO 2 (most DevKit clones have one) is solid while it tracks and blinks while it sweeps.
3. Point the controller at the far wall of the room and short-press the joystick (zero heading),
   so the arrow on the PC map lines up with the room.

**Controller buttons:**
- Joystick short press: zero the heading.
- Joystick held 2 s: next TX power (2, 5, 8.5, 13, 19.5 dBm).
- DOWN held 3 s: demo "drone battery low".
- UP + DOWN held 2 s: antenna aiming on or off (to show the difference).

**PC keys:** H (pilot is here), C (clear the map), S (screenshot), L / P / A / Z (same as the buttons).

**Range:** at full power, ESP-NOW reaches 100 m or more outdoors. It starts at **2 dBm**, so the edge of range
falls inside a building. Raise the power if the edge is too close.

## Demo script (about 5 minutes)

1. **The problem (30 s).** Drones lose their link behind walls and at the edge of range, and today's apps only warn once the signal is already weak.
2. **Map the room (1 min).** Pilot at the table, stick walker in the room, joystick flies the marker on the PC and the walker follows it.
   The room fills with green particles.
3. **Predict (1 min).** Walk toward the door or wall. The screen counts down "yellow in ~6 s" and turns yellow before red, and the stick's LED goes yellow.
   Come back, then walk toward the same spot again: the **map forecast** warns *before* the signal drops (the orange forecast line on the PC turns red).
4. **Smart antenna (1 min).** The walker circles the pilot and both servos follow. Hold UP+DOWN to fix the antennas straight:
   the margin drops by several dB. Turn aiming back on.
5. **Lost link (1.5 min).** Walk out of range. The bars go grey and crossed out, the arrow stays greyed on the "last seen" direction,
   the PC shows **LAST SEEN n s ago** with the last picture, and the stick blinks yellow (**hovering**, the walker stands still).
   Hold DOWN 3 s (battery low): the stick blinks red (**returning**), the PC marker flies back along the breadcrumbs, the walker follows it,
   the link comes back, and the stick chirps green.
6. **Numbers (30 s).** Show the test tables above.

Record a backup video of the demo in the real room the day before.

## Limits (as of now)

- **Firmware has not been compiled for a real ESP32 yet.** The cloud machine can't download PlatformIO's ESP32 tools.
  It was checked against stub headers (no errors with Arduino core 3 or 2), and all the logic runs in the host tests,
  but expect small fixes on the first build. Paste the errors and I'll fix them.
- **The stick's position isn't measured.** The joystick flies a virtual marker and the walker follows it. A real fix is UWB modules
  (DW3000 ×4, about NT$3,000) later.
- **Heading comes from the gyro only** (MPU-6050 has no compass). It drifts a few degrees a minute, so short-press the joystick to re-zero.
  A BNO085 (about NT$500) would fix this.
- RSSI is coarse (1 dB) and the ESP32's floor varies by board: the meter learns it while running.
- Camera pictures are 160×120 every 2 s (ESP-NOW packets are 250 bytes). A lost chunk drops that picture, and the PC keeps the last good one.

## Files

```
firmware/platformio.ini           4 envs: controller, stick, aim_controller, aim_stick
firmware/lib/linkguard/
  lg_danger.h     danger levels + forecast (RangeGuard port)      plain C++, host-tested
  lg_aim.h        servo aiming: TRACK (wiggle + parabola) / SCAN  plain C++, host-tested
  lg_failsafe.h   stick: FLYING / BACK OFF / HOVER / RETURN       plain C++, host-tested
  lg_pointer.h    3-D maths (+ the hand-aimed sky map)            plain C++, host-tested
  lg_protocol.h   radio packets + main<->aim serial frames
  lg_radio.h      ESP-NOW (core 3 and core 2), link stats
  lg_aimlink.h    main board side of the aim link (+ omni fallback)
firmware/src/{controller,stick,aim}/main.cpp
firmware/test_host/sim_walk.cpp   warning time, nuisance warnings, arrow accuracy
firmware/test_host/sim_aim.cpp    servo aiming vs omni / fixed
pc/linkguard_view.py              PC dev view (--fake to try without hardware)
results/                          test output, PC screenshot
```

Run the host tests (any machine with g++):
```
cd firmware/test_host
g++ -O2 -std=c++17 -I ../lib/linkguard sim_walk.cpp -o sim_walk && ./sim_walk
g++ -O2 -std=c++17 -I ../lib/linkguard sim_aim.cpp -o sim_aim && ./sim_aim
```
