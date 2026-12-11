# MPFC Studio — Windows flasher, PID tuner & telemetry ground station

A desktop Windows application for the **ESP8266 + MPU6050 coreless-motor mini
quad** firmware in this repository. It replaces juggling between PlatformIO CLI,
`esptool.py`, `tools/telemetry.py --set ...` and a serial monitor with one
professional, dark-themed window.

**Run it as a standalone `MPFCStudio.exe` (recommended — no Python needed), or
from source with Python 3.10+ and `tkinter`** (the standard python.org Windows
installer includes tkinter).

| Tab | What it does |
|---|---|
| **Flash Firmware** | COM-port discovery, chip probe, PlatformIO build, esptool flash/erase with live log + progress bar, SHA-256 of the image, boot-mode checklist |
| **PID Tuning** | All 25 live parameters (rate/angle/yaw PID, Mahony, notch/LPF, motor deadband, battery, failsafe, per-motor trims) grouped in tabs with sliders, bounds-checked numeric entry, read/apply, read-all, write-changed, EEPROM save, JSON profiles |
| **Live Telemetry** | 20 Hz UDP decoder with attitude / motor-duty / battery strip charts, arming-block diagnostics, state, LQ, RSSI, loop time, packet rate and optional CSV logging |
| **Console / Log** | Colour-coded esptool output, transactions and errors; save or clear |

---

## 1. Get the app — two options

### Option A — Standalone `MPFCStudio.exe` (no Python required)

Build the single-file windowed executable once on any Windows 10/11 PC that has
Python 3.10+:

```bat
tools\mpfc_studio\build_exe.bat
```

This produces **`tools\mpfc_studio\dist\MPFCStudio.exe`** — a self-contained app
with the version resource and the headless self-test baked in. Copy the `.exe`
anywhere (Desktop, USB stick); double-click to run. **Python is not needed to run
the exe**, only to build it.

- Keep the `.exe` inside this repository checkout (or under `tools\mpfc_studio\`)
  if you want *Build with PlatformIO* to find `firmware/platformio.ini`.
  Otherwise just use **Browse…** in the Flash tab to pick a prebuilt `.bin`.
- Flashing still needs an esptool on the PC (`pip install esptool` or PlatformIO
  Core); PID tuning / telemetry over WiFi need nothing extra.
- `MPFCStudio.exe --self-test` runs the 20 headless checks (exit code 0 = pass).

### Option B — Run from source (Python)

1. Install **Python 3.10+** from python.org, tick *Add python.exe to PATH* and
   enable *tcl/tk and IDLE*.
2. Install flashing helpers (one of the two is enough):
   ```bat
   py -3 -m pip install -r tools\mpfc_studio\requirements.txt
   ```
   or install **PlatformIO Core** (`pio`) — its bundled `esptool.py` is detected
   automatically. `pyserial` only improves COM-port descriptions.
3. Double-click **`tools/mpfc_studio/start.bat`**, or:
   ```bat
   py -3 tools\mpfc_studio\mpfc_studio.py
   ```

Either way, install the USB-UART driver (**CH340** or **CP210x**, depending on
the board) before flashing.

Try it with no hardware at all:

```bat
py -3 tools\mpfc_studio\mpfc_studio.py --demo
```

Demo Mode starts a simulated firmware on `127.0.0.1` (parameter port 14550,
telemetry port 14551), streams telemetry and answers GET/SET/SAVE exactly like
the real drone. Run the headless checks with `--self-test` (20 tests over wire
format, firmware bounds, esptool command generation, profiles and UDP
integration).

---

## 2. Flashing the drone

1. **Remove all propellers.**
2. Connect the USB-UART to the ESP-12E/F. For a bare module, hold **GPIO0 LOW**
   during reset (flash-boot), keep **GPIO15 LOW**, **GPIO2 HIGH**, **CH_PD HIGH**
   — `docs/WIRING.md` §1. NodeMCU / Wemos D1 mini boards auto-enter boot mode.
3. In *Flash Firmware*: **↻ Refresh**, pick the COM port and baud (460800 is a
   good default; 115200 if the adapter is flaky). Click **Detect chip** to verify.
4. Choose the image:
   - **Build with PlatformIO** → compiles `firmware/` (`esp12e` @ 160 MHz) and
     selects `firmware/.pio/build/esp12e/firmware.bin`, or
   - **Browse…** → select an existing `.bin`. Size and SHA-256 are shown.
5. Tick *Erase whole flash first* only when you want to clear stored PID/EEPROM
   parameters. Flash size `4MB`, `--flash_mode dout`, `--after hard_reset`.
6. **FLASH FIRMWARE** → confirm. The Console/Log tab shows the exact esptool
   command and its percentage output. **Cancel** safely terminates the process.
7. After reboot, Serial @115200 prints the drone STA MAC, WiFi channel, IMU
   calibration and `Vbat` (needed by the ESP-NOW transmitter sketch).

The generated command is:

```
esptool.py --chip esp8266 --port COM3 --baud 460800 write_flash
           --flash_mode dout --flash_size 4MB --after hard_reset 0x00000 firmware.bin
```

---

## 3. Connecting for tuning & telemetry

The drone brings up SoftAP **`MPFC-DRONE` / `mpfc1234`** on the ESP-NOW channel
(default 1) when telemetry is enabled, at `192.168.4.1:14550`. Connect the PC's
WiFi to that network, then:

- *PID Tuning* → **↻ READ ALL** (drone IP `192.168.4.1`, port `14550`).
- *Live Telemetry* → **▶ START LISTENING** on UDP `14550`. The firmware unicasts
  20 Hz telemetry to the PC only while a station is associated; no laptop
  connected = zero UDP airtime during pure ESP-NOW flight.
- `tools/telemetry.py --listen` uses the same port — do not run both at once.

Wire format (implemented in `mpfc_core.py`, verified against
`tools/telemetry.py` and `firmware/src/link/protocol.h`):

| Packet | Size | Layout |
|---|---|---|
| Telemetry | 25 B | `<BBhhhHHHHHbBBBH` + CRC-8, magic `0x5A` |
| Parameter cmd/reply | 8 B | `<BBBf` + CRC-8, magic `0x5B`, GET=1 SET=2 SAVE=3 ACK=4 ERR=5 |

---

## 4. Safe PID tuning workflow

1. Props **OFF**, enable `MPFC_FLAG_BENCH_CAP` in
   `tools/espnow_transmitter/espnow_transmitter.ino`, and verify motor direction
   with the checklist in `docs/WIRING.md` §5.
2. Start telemetry so the banner shows **✓ DISARMED**. Orange numeric fields mark
   edits that have **not** been written yet.
3. Change **one gain at a time, by small steps**: *slider* (quantized to the
   parameter's resolution) or *numeric entry*, then **Apply** or
   **↑ WRITE CHANGED**. `SET` takes effect immediately via
   `apply_live_params()`, but both the GUI and firmware reject it unless the
   craft is **DISARMED**. Props must remain off during editing.
4. Watch the attitude/motor charts and `LOOP TIME` for oscillation. Use
   **Export JSON** to save a known-good tune, **Import JSON** to review it
   (import never writes automatically).
5. **💾 SAVE TO EEPROM** commits the live values to flash — deliberately blocked
   unless telemetry shows `DISARMED` (flash erase/write stalls the CPU for
   several ms; the firmware rejects SAVE while armed anyway).
6. Re-test each saved change, progressing from the bench to a tethered hover
   and then free hover only after every earlier gate passes. Disarm before each
   further edit and log flights with *CSV log* for offline review.
   `Restore defaults` only loads the editor, it does not transmit.

Parameter limits come straight from `firmware/src/config/params.cpp`
(`params_set_by_id()`); the test suite parses that file and fails if the GUI
limits ever drift from the firmware.

---

## 5. Troubleshooting

| Symptom | Fix |
|---|---|
| `Windows protected your PC` (SmartScreen) when launching the exe | The exe is unsigned, so SmartScreen warns on first run. Click **More info → Run anyway**. To distribute without the warning, sign the exe with a code-signing certificate (see below) |
| No COM ports | Install CH340/CP210x driver, check Device Manager, click ↻ Refresh (`F5`); Studio falls back to the Windows serial-port registry when `pyserial` is absent |
| `esptool not found` | `py -3 -m pip install esptool` or install PlatformIO Core |
| `Chip probe failed` | Re-enter flash-boot (GPIO0 LOW during reset), lower baud to 115200, check 3.3 V LDO and bulk cap |
| `No reply from 192.168.4.1:14550` | Join SoftAP `MPFC-DRONE`, disable mobile-data/VPN/firewall blocking UDP, ensure `telem_enable` is 1 and another `--listen` tool is not hogging the port |
| Charts flat / 0 pkt/s | Telemetry is sent only when at least one station is associated with the SoftAP; send a parameter command once so the drone learns the PC IP |
| `SAVE TO EEPROM` disabled | Start telemetry and disarm; cycle the ARM switch OFF → ON after a failsafe (`ARM_SWITCH_LATCHED`) |
| WiFi clutter on channel 1 | Change `g_params.wifi_channel` in firmware AND the transmitter sketch to the same channel |

**Signing the exe (optional):** an unsigned exe triggers SmartScreen and some
antivirus heuristics. To distribute it cleanly, sign `dist\MPFCStudio.exe` with a
code-signing certificate (and optionally set `upx=False` in `mpfc_studio.spec`,
since UPX compression can increase false positives):

```bat
signtool sign /fd sha256 /tr http://timestamp.digicert.com /td sha256 /a dist\MPFCStudio.exe
```

---

## 6. Files

```
mpfc_studio.py      GUI (tkinter, lazy import so headless tests work)
mpfc_core.py        wire format, param catalogue, UDP client/receiver,
                    esptool runner, profiles, settings, demo firmware
test_studio.py      20 headless unit + UDP integration tests
start.bat           run-from-source Windows launcher
build_exe.bat       build the standalone MPFCStudio.exe (PyInstaller)
mpfc_studio.spec    single-file windowed exe definition
gen_version_info.py regenerates version_info.txt from mpfc_core.VERSION
version_info.txt    Windows version resource embedded in the exe
requirements.txt    optional esptool / pyserial / pyinstaller
```

`build_exe.bat` regenerates `version_info.txt`, runs PyInstaller, then verifies
the result with `dist\MPFCStudio.exe --self-test`.

Settings are persisted to `%APPDATA%\MPFCStudio\settings.json`
(host, ports, COM port, baud, last firmware image, erase option).
