# BeamPilot – Autonomous 4G Antenna Alignment System

> A motorised Yagi antenna mount that finds, holds and keeps the best 4G signal direction by itself. It reads the 4G router's own signal measurements, turns the antenna, and re-aligns automatically when the signal degrades.

![BeamPilot unit](docs/images/unit_closeup.jpg)

**Course:** EE356 – Product Design Project, Department of Electrical and Electronic Engineering, University of Peradeniya · **Duration:** Sep 2026 – Nov 2026 · **Team:** Group 14 (3 members)
**My role:** PCB design (KiCad), hardware build and ESP32 firmware.

---

## Problem
Many homes, especially in rural areas, depend on a 4G home router. Distance, hills, trees and walls weaken the signal. An external directional (Yagi) antenna can recover it, but only when it points the right way. Today that means climbing up, turning the antenna a little, checking the router and repeating, and doing it all again when the signal changes.

The router already measures signal quality every second. BeamPilot uses those measurements as the antenna's eyes: it turns the antenna with a motor, reads the router, and keeps the best direction.

## How it works

```
 4G tower  ~~~~~~~~>  Yagi antenna (1800–2700 MHz)
                          │ coax                 ▲ turns the mast
                          ▼                      │
                     4G router  ── Wi-Fi ──>  BeamPilot unit (ESP32 + stepper)
                     (Huawei / ZTE)  RSRP, SINR, RSRQ   │
                                                        └── BeamPilot Wi-Fi ──> phone / laptop
```

1. **Read the router:** the ESP32 joins the router's Wi-Fi and reads **RSRP, SINR and RSRQ** from its web API about once a second. It supports Huawei HiLink (SHA-256 / base64 token login) and ZTE routers.
2. **Score each direction:** `score = RSRP + 0.3 × SINR − 0.1 × failed reads (%)`, averaged over 6–10 s per angle. Each angle is blended with its neighbours (50 / 25 / 25), so one lucky reading cannot win.
3. **Search:** a coarse sweep every 30° across the allowed range, a fine search every 10° around the best angle, then a verify step that re-measures and checks the runner-up.
4. **Hold and monitor:** the unit checks the signal every 2 s. If it stays 8 dB below the peak for about 30 s, it runs a local search (±45°) first, and a full sweep only if that fails.
5. **Never twist the cable:** the antenna only moves within the allowed range and always returns the way it came.

**ESP-NOW point-to-point mode (building to building):** the Yagi connects straight to the aligning ESP32, which turns it towards a fixed ESP32 beacon on the other building, scoring each direction by RSSI and packet loss. Firmware for both units is in `firmware/espnow_building_link/`.

## Firmware features (v2.5)
- Search and monitoring logic described above, with the web server running in its own FreeRTOS task (core 0) so the unit stays responsive while the motor moves.
- **On-device web page** over the unit's own Wi-Fi (`http://192.168.4.1`): live status and signal, Re-align and Go-to-0° buttons, event list and CSV log download. No app needed.
- **Settings page:** router type, Wi-Fi and login, allowed rotation range and device password, all saved in flash (`Preferences`).
- **Wireless firmware updates (OTA)**, password-protected, so the sealed outdoor box never needs opening.
- Position saved after every move, so the unit remembers where it is after power-off.
- **Low-battery protection:** stops and parks the antenna below 9.9 V, then deep-sleeps.
- OLED status screen, status LED and a single control button.

## Hardware
| Part | Purpose |
|---|---|
| ESP32-WROOM-32U | Controller (external-antenna module) |
| NEMA-17 stepper + A4988 driver (1/16 microstep, direct drive) | Pan rotation of the Yagi mast |
| 4G Yagi antenna, 1800–2700 MHz | Directional antenna, connected to the router's external antenna port |
| SSD1306 OLED (I²C) | Status display |
| 3-cell Li-ion pack with BMS + buck regulation | Portable 12 V supply, battery voltage sensed on GPIO35 |
| Custom PCB (KiCad) | Controller, driver and power board |
| 3D-printed pan mount (PETG) | Two 608 bearings on an M8 shaft, flexible coupler to the motor, mast hub for the Yagi |

**Pin map:** STEP GPIO25, DIR GPIO26, EN GPIO27 (LOW = on), button GPIO14, LED GPIO13, OLED SDA 21 / SCL 22, battery sense GPIO35 (100 k / 22 k divider).

### PCB
I designed two versions of the board in KiCad:
- **Single-layer (final)** `hardware/pcb_single_layer/`: single-sided board with wire links, so it can be made in-house. Gerber and drill files are in `gerber/`.
- **Double-layer (v1)** `hardware/pcb_double_layer_v1/`: the first two-layer layout.

| Single-layer layout | Single-layer 3D view | Double-layer v1 |
|---|---|---|
| ![Layout](docs/images/pcb_single_layer_layout.png) | ![3D](docs/images/pcb_single_layer_3d_1.png) | ![Double layer](docs/images/pcb_double_layer_3d_1.png) |

### Pan mount (mechanical)
The antenna turns on a 3D-printed pan mechanism: two 608 bearings carry the antenna's weight and wind loads, so the stepper only has to turn the shaft. The OpenSCAD source, STL files for every part, a printable drill template and the full parts list with assembly steps are in `mechanical/pan_mount_v3/`.

<img src="mechanical/pan_mount_v3/section_view.png" alt="Pan mount cross-section" width="380">

## Results
BeamPilot was demonstrated at the EE356 final evaluation in November 2026, aligning a 4G Yagi through a home router with live status on the web page and the PC dashboard. Measured field-test results will be added here.

| Demo setup | PC dashboard |
|---|---|
| ![Demo](docs/images/demo_setup.jpg) | ![Dashboard](docs/images/pc_dashboard.jpg) |

## Future work
- Tilt axis, and a slip ring for continuous rotation.
- Use the limit switches (fitted on the PCB, not used by v2.5) for automatic homing.
- A learned angle-prediction model to shorten the search.

## Repository structure
```
├── firmware/
│   ├── beam_pilot_main/        # v2.5 firmware: 4G router mode + ESP-NOW mode
│   ├── espnow_building_link/   # building-to-building set: beacon (tx) + aligning unit (rx)
│   └── v1_espnow_prototype/    # first ESP-NOW-only prototype (aligner + beacon)
├── hardware/
│   ├── pcb_single_layer/       # final KiCad project, DRC report, Gerber + drill
│   ├── pcb_double_layer_v1/    # first two-layer KiCad project
│   └── Beam_Pilot_PCB_Shopping_List.docx
├── mechanical/
│   └── pan_mount_v3/           # OpenSCAD source, STLs, drill template, BOM + assembly
└── docs/
    ├── BeamPilot_User_Manual.pdf
    ├── BeamPilot_Final_Evaluation.pptx
    ├── BeamPilot_box_front.pdf
    └── images/
```

## How to run
1. Install the Arduino IDE with **ESP32 board support 3.x** and the **Adafruit SSD1306** and **Adafruit GFX** libraries.
2. Open `firmware/beam_pilot_main/beam_pilot_main.ino`, set `SIGNAL_SOURCE` and `ROUTER_TYPE` if needed, and flash it to the ESP32-WROOM-32U.
3. Power on with the antenna pointing at 0°. Join the **BeamPilot** Wi-Fi (factory default password `12345678`, change it in Settings) and open `http://192.168.4.1/settings`.
4. Enter your router's Wi-Fi name, Wi-Fi password and web login. The firmware ships with no router credentials; they are stored only on the device.
5. Press Re-align, or wait for the automatic search.

**Building-to-building (ESP-NOW):** flash `beampilot_tx` to the fixed ESP32 and `beampilot_rx` to the aligning unit, power the transmitter first, then set the allowed range in Settings. See `firmware/espnow_building_link/README.txt`.

The full user manual is in [`docs/BeamPilot_User_Manual.pdf`](docs/BeamPilot_User_Manual.pdf).

## Acknowledgements
EE356 Group 14 teammates, and the EE356 course staff, Department of Electrical and Electronic Engineering, University of Peradeniya. The Windows PC dashboard (Python, PySide6) was built by a teammate and is released at [github.com/Vensh14/BeamPilot](https://github.com/Vensh14/BeamPilot).
