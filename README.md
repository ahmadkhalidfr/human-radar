# Human Radar — People Tracking with the TI IWR6843ISK mmWave Sensor

A real-time human detection and tracking radar built with the **Texas Instruments IWR6843ISK** 60 GHz mmWave sensor and Python.
The sensor connects to a computer over USB; the program reads the radar data, works out where each person is, gives every person a stable ID and shows them live on a radar-style screen.

![Radar display](docs/screenshot.png)

*Each person is shown as a coloured box with their ID (P1, P2, …), distance from the sensor and a trail of their recent movement.*

---

## Contents
- [Features](#features)
- [How it works](#how-it-works)
- [Requirements](#requirements)
- [Project structure](#project-structure)
- [Setup before connecting the sensor](#setup-before-connecting-the-sensor)
- [Setup after connecting the sensor](#setup-after-connecting-the-sensor)
- [Running the program](#running-the-program)
- [Command-line options](#command-line-options)
- [Sensor placement](#sensor-placement)
- [Troubleshooting](#troubleshooting)
- [Testing and known limitations](#testing-and-known-limitations)
- [Raspberry Pi](#raspberry-pi)
- [Future improvements](#future-improvements)
- [License](#license)
- [Acknowledgements](#acknowledgements)

---

## Features
- Detects and tracks **up to 3 people** (configurable) in real time, about 20 updates per second.
- **Stable IDs:** people keep their ID when they cross paths, stand close together or are briefly hidden.
- People who stop being detected stay on screen at their last position and **get their own ID back** when they move again.
- Filters out noise and "ghost" reflections (maximum number of people, room limits, noise filter).
- **Static mode** to keep tracking people who stand or sit completely still.
- **Demo mode** to try the program without a sensor.
- Works on **Linux, Windows and macOS**, and on a **Raspberry Pi**.

## How it works
The IWR6843ISK is an **FMCW radar**: it sends out radio waves (60–64 GHz) and listens for the echoes.

| What it measures | How |
|---|---|
| **Distance** | How long an echo takes to come back. |
| **Speed** | How much the echo changes as the person moves (Doppler effect). |
| **Direction** | The echo reaches each of the board's antennas at a slightly different moment. |

The sensor removes still objects such as walls and furniture (*clutter removal*) and sends the computer a **point cloud**: a list of reflection points with an x, y, z position and a speed, 20 times per second.

The program then:
1. **Reads** the data from the USB serial port (`RadarReader`, `parse_frame`).
2. **Converts** the points to room coordinates using the sensor's height and tilt (`to_world`).
3. **Tracks** people (`RoomTracker`): predicts where each person is going, gives each point to the nearest person inside a human-sized box (0.8 m), updates their position, removes duplicate IDs and creates new people only from groups of points seen for several frames.
4. **Draws** the radar screen with `pygame` (`RadarDisplay`).

> The radar does not "see" humans — it sees **human-sized things that move**. See [known limitations](#testing-and-known-limitations).

## Requirements

### Hardware
| Item | Notes |
|---|---|
| **TI IWR6843ISK** mmWave sensor board (tested on Rev D) | Used stand-alone (no MMWAVEICBOOST carrier board needed). |
| **Micro-USB data cable** | Must be a **data** cable — many cables are charge-only. |
| Computer | Linux PC (tested), Windows, macOS or Raspberry Pi 3B+ or newer. |

### Sensor firmware
The board must run **TI's mmWave SDK Out-Of-Box (OOB) demo firmware** for the xWR68xx (tested with **SDK 3.5**). This is the firmware the board normally ships with.
If the board has different firmware, flash the OOB demo with TI **UniFlash** (from a Windows or x86 Linux PC).

### Software
- **Python 3.8+**
- **pyserial** – talks to the sensor over USB
- **pygame** – draws the radar display
- Linux / Windows: the **Silicon Labs CP210x** USB-to-UART driver (built into Linux; on Windows install it from Silicon Labs if the sensor doesn't appear as two COM ports)

All other libraries used (`struct`, `threading`, `math`, `argparse`, `json`, `collections`) are part of Python.

## Project structure
```
human_radar/
├── human_radar.py        # main program: reads the sensor, tracks people, draws the radar
├── radar.cfg             # sensor settings – motion mode (default, 20 frames/s)
├── radar_static.cfg      # sensor settings – static mode (people standing still)
├── radar_sensitive.cfg   # optional: more sensitive detection (more points, 10 frames/s)
├── diagnose.py           # checks that the sensor responds and sends data
├── install_pi.sh         # one-step installer for Raspberry Pi
├── requirements.txt      # Python libraries
└── docs/screenshot.png   # screenshot used in this README
```

---

## Setup before connecting the sensor

### 1. Get the code
```bash
git clone https://github.com/<your-username>/<your-repo>.git
cd <your-repo>
```

### 2. Install the Python libraries

**Linux (Ubuntu / Debian / Raspberry Pi OS)** – recommended:
```bash
sudo apt install python3-serial python3-pygame
```
<details>
<summary>Or with a virtual environment / on Windows / macOS</summary>

```bash
python3 -m venv venv
source venv/bin/activate            # Windows: venv\Scripts\activate
pip install -r requirements.txt
```
</details>

> Plain `pip install` on newer Linux versions gives an **"externally-managed-environment"** error — use `apt` or a virtual environment as above.

### 3. Allow access to the USB serial ports (Linux, once)
```bash
sudo usermod -a -G dialout $USER
```
**Log out and back in** (or reboot) for this to take effect.

### 4. Test the display without a sensor
```bash
python3 human_radar.py --demo
```
A window with three simulated people should open. Press **Esc** to close it.

### 5. Set the switches on the sensor board
Set the **S1** DIP switch block to **functional mode**:

| Switch | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| **Position** | OFF | OFF | **ON** | **ON** | OFF | – |

> If the switches are in flashing mode or MMWAVEICBOOST mode, the sensor will not answer and the radar will show **frames 0**.

## Setup after connecting the sensor

### 1. Plug in the sensor
Connect the board's micro-USB port to the computer. The board's LEDs should light up.

### 2. Check that the computer sees it
```bash
lsusb                      # should list: Silicon Labs CP2105 Dual UART Bridge
ls /dev/ttyUSB*            # should show /dev/ttyUSB0 and /dev/ttyUSB1
```
- `/dev/ttyUSB0` – **configuration port** (115200 baud)
- `/dev/ttyUSB1` – **data port** (921600 baud)

On Windows, Device Manager shows two COM ports: *Enhanced* = configuration, *Standard* = data.

### 3. Check that the sensor responds (optional)
Press the board's **reset button**, then:
```bash
python3 diagnose.py
```
One port should reply with something like `mmWave SDK Version: 03.05.00.04`. If both say **NO RESPONSE**, see [Troubleshooting](#troubleshooting).

---

## Running the program

**Basic (sensor on a desk, 2 people):**
```bash
python3 human_radar.py --max-people 2 --height 0.8
```
The terminal lists every configuration line with **ok**, then the radar window opens and the **frames** counter starts climbing.

**Sensor mounted high on a wall (2.2 m, tilted 15° down):**
```bash
python3 human_radar.py --max-people 2 --height 2.2 --tilt 15
```

**Ignore reflections from outside the room** (room 4 m wide, 5 m deep, sensor in the middle of one wall):
```bash
python3 human_radar.py --max-people 2 --height 0.8 --room-width 4 --room-depth 5
```

**Static mode – keep tracking people who stand or sit still:**
```bash
python3 human_radar.py --static --max-people 2 --height 0.8
```
The first time, the screen says **LEAVE THE ROOM**: step out, and the program scans the empty room for 10 seconds and saves it to `background.json`. Walls and furniture are then ignored, and anyone else — moving or not — is tracked. Press **C** to re-scan if you move furniture or the sensor.

**If the ports are not found automatically:**
```bash
python3 human_radar.py --max-people 2 --cli-port /dev/ttyUSB0 --data-port /dev/ttyUSB1
# Windows: --cli-port COM3 --data-port COM4
```

### Keys
| Key | Action |
|---|---|
| `Esc` / `Q` | Quit |
| `R` | Reset all people |
| `C` | Re-scan the empty room (static mode) |

### What the screen shows
- **Coloured box** – a person detected now, with their ID and distance.
- **Faded box with "still?"** – a person who is not being detected at the moment (usually standing still). They keep their ID and position.
- **Top left** – number of people, frames received, frame rate.

## Command-line options

| Option | Default | Description |
|---|---|---|
| `--max-people N` | 3 | Maximum number of people / IDs. **Set this to the real number of people** – it is the best protection against ghost detections. |
| `--height M` | 1.0 | Height of the sensor above the floor, in metres. |
| `--tilt DEG` | 0 | How many degrees the sensor is tilted downwards. |
| `--room-width M`, `--room-depth M` | – | Room size; reflections outside the room are ignored. |
| `--static` | off | Static mode (see above). |
| `--calibrate` | off | Re-scan the empty room at start-up (static mode). |
| `--cfg FILE` | radar.cfg | Sensor configuration file to use. |
| `--box M` | 0.8 | Size of the human box, in metres. |
| `--min-pts N` | 2 | Radar points needed to create a new person. Raise to reduce false people. |
| `--confirm N` | 4 | Frames a new person must be seen before getting an ID. Raise to reduce false people. |
| `--cluster-size M` | 0.6 | Maximum gap between points of one new person. |
| `--forget S` | 0 | Remove a missing person after S seconds (0 = never). |
| `--show-points` | off | Draw the raw radar points. |
| `--range M`, `--fov DEG` | 6, 120 | Range and field of view shown on screen. |
| `--fullscreen`, `--size WxH` | off, 1200x800 | Window settings. |
| `--no-config` | off | Don't send the configuration (sensor already running). |
| `--demo` | off | Simulated people, no sensor needed. |

Run `python3 human_radar.py --help` for the full list.

### Sensor configuration files
| File | Use |
|---|---|
| `radar.cfg` | **Default.** 20 frames/s, detection threshold 12 dB, clutter removal **on**. |
| `radar_static.cfg` | Used automatically with `--static`. Clutter removal **off**. |
| `radar_sensitive.cfg` | More points per person (threshold 10 dB, 32 chirps, 10 frames/s). Use with `--cfg radar_sensitive.cfg`. If `sensorStart` gives an error, change `32` back to `16` in its `frameCfg` line. |

## Sensor placement
- Stand the board **upright**, antenna side (gold patches) facing the room, with nothing in front of it.
- **Best:** mounted high, **2–2.5 m**, tilted **10–20° down**, in a corner or the middle of a wall. People are less likely to block each other, and the sensor sees over furniture.
- **On a desk:** at the edge of the desk, `--height 0.8 --tilt 0` (use your real height).
- Keep people **0.5–5 m** from the sensor and within about **±60°** of straight ahead.
- Keep **metal objects, fans, curtains and doors** out of view – they cause false detections.
- Always give the program the correct `--height` and `--tilt`.

---

## Troubleshooting

| Problem | Likely cause | Fix |
|---|---|---|
| `lsusb` doesn't show *Silicon Labs CP2105*; no `/dev/ttyUSB*` | Charge-only cable, faulty USB port, or no power | Use a known **data** cable, try another USB port, check that the board's LEDs are on. |
| `Could not find the sensor` | Ports not detected | Check `ls /dev/ttyUSB*` and pass `--cli-port` / `--data-port`. |
| `could not open port … Permission denied` | No permission for serial ports | `sudo usermod -a -G dialout $USER`, then log out and back in. |
| `could not open port … No such file or directory` | Sensor unplugged or port name changed | Re-plug the sensor and check `ls /dev/ttyUSB*`. |
| Config lines show **NO REPLY**; `diagnose.py` says NO RESPONSE on both ports | S1 switches in the wrong mode, or no firmware | Set S1 to **1 OFF, 2 OFF, 3 ON, 4 ON, 5 OFF**, press reset. If it still doesn't answer, flash the OOB demo with UniFlash. |
| `sensorStart … Error: Full configuration must be provided` | Config doesn't match the firmware | Use the included `.cfg` files (they contain the `bpmCfg` line SDK 3.5 needs). Press reset and run again. |
| Radar opens but **frames 0** | Sensor didn't start, or ports swapped | Check the terminal for `ERROR` lines; press reset; try swapping `--cli-port` and `--data-port`. |
| `error: externally-managed-environment` | Newer Linux blocks system-wide pip | `sudo apt install python3-serial python3-pygame`, or use a virtual environment. |
| `Access denied` on a COM port (Windows) | Another program has the port open | Close TI mmWave Visualizer or any serial terminal. |
| **Extra / ghost people** | Reflections from walls, metal or moving objects | Set `--max-people` to the real number, add `--room-width/--room-depth`, raise `--confirm 8` and `--min-pts 3`, move metal objects away. |
| A person **disappears when standing still** | Clutter removal hides non-moving people | Use `--static`. |
| One person **briefly shows as 2 IDs** | Body splits into two groups of points, or a wall reflection | Usually clears within a few seconds; `--max-people` and a high mount reduce it. |
| People **mirrored** left/right | Board mounted upside down | Rotate the board 180°. |
| Positions look wrong | Wrong `--height` / `--tilt` | Measure and set them correctly. |

---

## Testing and known limitations

### Passed tests
| # | Test | Result |
|---|---|---|
| 1 | Two people cross each other's paths | Correct IDs kept after crossing ✅ |
| 2 | Two people stand very close together | Both detected with correct IDs ✅ |
| 3 | A person stops / hides behind another, then moves again | Correct original ID restored ✅ |
| 4 | Three people move randomly and cross each other | All three tracked correctly ✅ |

### Failed tests (known issues)
| # | Test | Result |
|---|---|---|
| 1 | A person leaves the room while others stay | The person who left can be confused with someone still in the room, briefly showing one person as two ❌ |
| 2 | Only one person in the room | Sometimes given two IDs for 2–3 seconds ❌ |
| 3 | Holding a jacket right beside you | The jacket is detected as another person ❌ |

### Limitations
- Radar can't tell **what** an object is: moving jackets, bags, doors, fans or pets can be detected as people.
- Reflections from walls and metal surfaces can create **ghost** targets.
- People **completely still** fade out in motion mode (use `--static`).
- 60 GHz waves don't pass through the body: a person **directly behind** another can be hidden, especially with a desk-height sensor.
- Range about **6 m**, field of view about **±60°**.

## Raspberry Pi
The program also runs on a Raspberry Pi 3B+ or newer (Raspberry Pi OS **with desktop**):
```bash
bash install_pi.sh             # installs libraries, serial access and a desktop shortcut
sudo reboot
python3 ~/human_radar/human_radar.py --max-people 2 --height 0.8
```
Use `bash install_pi.sh --autostart` to start the radar automatically at boot. Use the official 5 V / 2.5 A power supply (the sensor is powered from the Pi's USB).

## Future improvements
- Forget a person's ID when they leave through a known doorway area.
- Merge duplicate IDs faster.
- Reject objects using the height profile of the points.
- Support TI's **3D People Tracking** firmware for on-chip tracking and detecting very small movements such as breathing.
- Combine with a camera or a second radar to remove blind spots.

## License
<!-- Choose a license (e.g. MIT) and add a LICENSE file: https://choosealicense.com -->
Add a license before publishing.

## Acknowledgements
- [Texas Instruments mmWave SDK and IWR6843ISK documentation](https://www.ti.com/tool/IWR6843ISK)
- [pySerial](https://pyserial.readthedocs.io) and [pygame](https://www.pygame.org)
