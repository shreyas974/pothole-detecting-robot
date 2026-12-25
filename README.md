# Pothole Detecting Robot — Full Build Guide

A 4WD robot that drives down a road, finds potholes and humps with a downward-facing
ultrasonic sensor, feels rough patches with an MPU6050, tags each one with GPS, sounds a
warning through a relay, and photographs it with an ESP32-CAM. You can watch everything
on a phone dashboard: live video, a map link for each hazard, and manual driving.

![Pothole detecting robot circuit diagram (Cirkit Designer)](circuit/circuit-diagram.png)

*Full circuit. Open it in [Cirkit Designer](https://app.cirkitdesigner.com/project/c698acef-d970-4b9e-9ab7-b6de86c6a973) to zoom in on each pin. Every module connects to the L293D shield. The UNO is drawn next to it with no wires because the shield plugs straight onto it. Wire colours are explained in section 4.9.*

```
            ┌───── 12 V 2600 mAh (3S Li-ion) ─────────┐
            │                                         │
      L293D shield EXT_PWR                    Buck converter → 5.0 V rail
       (motors only)                                  │
            │                 ┌──────────┬──────────┬─┴────────┬─────────┬──────────┐
     M1 M2 M3 M4         Shield 5V    ESP32-CAM   HC-SR04    MPU6050    NEO-6M     Relay
                              │          ▲  │       A0/A1     A4/A5     TX→D0      IN←A2
                              └─ D10 ────┘  └── D9 (SoftwareSerial link, 38400)
```

## 1. Files

| File | What it is |
|---|---|
| `PotholeRobot/PotholeRobot.ino` | Arduino UNO firmware: driving, sensing, GPS, relay, link to the camera |
| `PotholeCam/PotholeCam.ino` | ESP32-CAM firmware: Wi-Fi dashboard, live video, photos and CSV log on microSD |
| `circuit/circuit-diagram.png` | Picture of the full circuit (PNG, 3892 × 3645) |
| `circuit/PotholeRobot_12V.ckt` | Cirkit Designer circuit file (File → Import in Cirkit Designer) |
| `README.md` | This guide |

**Circuit diagram (Cirkit Designer):** <https://app.cirkitdesigner.com/project/c698acef-d970-4b9e-9ab7-b6de86c6a973>

The circuit uses the JQC3F-05VDC-C 1-channel relay and the 4-pin GY-NEO6MV2 GPS board. Its wiring matches the connection list in section 4.8.

## 2. Parts list

| # | Part | Notes |
|---|---|---|
| 1 | Arduino UNO R3 | |
| 1 | L293D Motor Driver Shield (Adafruit v1 / HW-130 clone) | Plugs on top of the UNO |
| 1 | ESP32-CAM (AI-Thinker, OV2640) | + ESP32-CAM-MB USB programmer board (recommended) |
| 1 | 1-channel 5 V relay module | Switches the warning load |
| 1 | HC-SR04 ultrasonic sensor | Mounted at the front, pointing **down** |
| 1 | LM2596 buck converter | Set to **5.0 V** before connecting anything |
| 1 | 4WD chassis + 4 × TT gear motors + wheels | |
| 1 | NEO-6M GPS (GY-NEO6MV2) with antenna | Antenna facing the sky |
| 1 | MPU6050 (GY-521) | Mounted flat, near the centre |
| 1 | 12 V 2600 mAh battery pack (3S Li-ion, with BMS) | 12.6 V full, ~11.1 V nominal, ~9.6 V empty |
| 1 | 3–5 A fuse (blade or glass) | Right after the battery + terminal |
| 1 | SPST power switch | In the battery + line |
| 1 | 5 V active buzzer and/or LED beacon | The relay's load (or a 12 V siren / paint marker, see §4.7) |
| 1 | microSD card (≤ 32 GB, FAT32) | For the ESP32-CAM photo log (optional) |
| 1 | 1 kΩ + 2 kΩ resistors (2.2 kΩ works too) | 5 V → 3.3 V divider on the ESP32-CAM RX line |
| 4 | 100 nF ceramic capacitors | One across each motor's terminals (reduces noise) |
| — | Jumper wires, small breadboard or perfboard for the 5 V/GND rails | |

## 3. Power design (read this first)

- **Motors** run straight from the battery through the shield's `EXT_PWR` terminal.
- **Everything else** runs from the buck converter's 5 V rail (the UNO through its `5V` pin).
- **Remove the shield's `PWR` jumper.** This keeps motor noise away from the logic and
  stops the UNO resetting when the motors start.
- **All grounds are joined:** battery −, buck IN−/OUT−, shield `EXT_PWR −`, UNO GND and every module's GND.
- Turn the buck's trimmer until its output reads **5.0–5.1 V on a multimeter _before_** connecting any module.
- The ESP32-CAM needs good current (up to ~300 mA peaks). Feed it straight from the buck output, not through the shield's headers.
- If USB is plugged in while the battery is on, the USB 5 V and the buck 5 V are joined. That's fine for short debugging sessions, but switch the battery **off** while uploading.

Typical current draw: motors 4 × 250 mA cruising; ESP32-CAM ~180 mA (300 mA peak); relay ~70 mA; GPS ~45 mA; UNO ~50 mA; HC-SR04 and MPU6050 < 20 mA.

### 12 V battery notes

- **The TT gear motors are rated 3–6 V.** On 12 V the firmware caps the motor PWM with
  `#define MAX_MOTOR_PWM 150` (in `PotholeRobot.ino`). With the L293D's ~2 V drop, that
  gives about 6 V average at full speed and ~4.5–5 V at `CRUISE_SPEED`. **Don't raise it above 150**,
  or the motors will overheat and the L293D will run hot.
- The L293D (4.5–36 V) and the LM2596 (up to 40 V in) are both fine on 12.6 V.
- Use a pack with a built-in BMS (low-voltage cutoff ~9 V). Recharge when it drops to about 10.5 V under load.
- **Runtime:** about 0.6–0.8 A average while patrolling, so expect roughly **2.5–3 hours** from 2600 mAh.
  Plan on about 2 hours with lots of turning and manual driving.
- If you later switch to 6 V motors with a 12 V-rated gearbox, you can raise `MAX_MOTOR_PWM` toward 255.

## 4. Wiring

### 4.1 Pin map (on the L293D shield)

Plug the shield onto the UNO, then wire every module to the **shield**. No wire goes to the UNO itself.
A0–A5, +5V and Gnd are the 3-row block in the shield's corner. D0, D9 and D10 are in the top row of pads.
Many shields come without header pins there, so solder pins or wires on.

The shield uses **D3, D4, D5, D6, D7, D8, D11 and D12** internally. Don't use them.

| Shield pin | Connects to | Notes |
|---|---|---|
| D0 (RX) | NEO-6M **TX** | Hardware serial, 9600 baud. **Unplug while uploading.** Use the pad marked 0 on the shield |
| D1 (TX) | (USB only) | Serial Monitor shows the debug lines |
| D9 | ESP32-CAM **U0T** (GPIO1) | Use the pad marked 9 (also the signal pin of one servo header). SoftwareSerial RX |
| D10 | ESP32-CAM **U0R** (GPIO3) **through the divider** | Use the pad marked 10 (also the signal pin of the other servo header). SoftwareSerial TX |
| A0 | HC-SR04 **TRIG** | |
| A1 | HC-SR04 **ECHO** | |
| A2 | Relay **IN** | |
| A3 | — | Spare |
| A4 | MPU6050 **SDA** | |
| A5 | MPU6050 **SCL** | |
| +5V | Buck 5 V rail | Feeds the shield logic and, through the headers, the UNO |
| Gnd | Common ground | Any Gnd pin on the shield |

### 4.2 Motors (L293D shield terminals)

| Terminal | Motor |
|---|---|
| M1 | Front-left |
| M2 | Rear-left |
| M3 | Rear-right |
| M4 | Front-right |
| EXT_PWR + / − | Battery + (after the switch) / battery − |

If a wheel turns the wrong way, either swap that motor's two wires or set its `INV_xx` flag in `PotholeRobot.ino`.

### 4.3 ESP32-CAM

| ESP32-CAM pin | Connects to |
|---|---|
| 5V | Buck 5 V rail |
| GND (next to 5V, or next to VCC) | Shield Gnd. **Don't use the pin marked `GND/R`**: on many boards it is reset, and grounding it stops the ESP32-CAM from starting |
| U0R (GPIO3) | Middle node of the divider: **shield D10 → 1 kΩ → node → 2 kΩ → GND** |
| U0T (GPIO1) | Shield D9 (direct; 3.3 V is read as HIGH by the UNO) |

### 4.4 HC-SR04 ultrasonic

| HC-SR04 | Connects to |
|---|---|
| VCC | 5 V |
| TRIG | A0 |
| ECHO | A1 |
| GND | GND |

**Mounting:** at the very front, on a bracket that sticks out **8–10 cm ahead of the front wheels**, pointing straight down, **6–10 cm above the road**. The robot then sees the hole before its wheels reach it.

### 4.5 MPU6050 (GY-521)

| MPU6050 | Connects to |
|---|---|
| VCC | 5 V (the GY-521 has its own 3.3 V regulator) |
| GND | GND |
| SCL | A5 |
| SDA | A4 |
| AD0, INT, XDA, XCL | Not connected |

### 4.6 NEO-6M GPS

Board pins (GY-NEO6MV2, left to right): **VCC, RX, TX, GND** (some boards also have **PPS**).

| NEO-6M | Connects to |
|---|---|
| VCC | 5 V (the board has its own 3.3 V regulator, so 3.3–5 V is fine) |
| GND | GND |
| TX | Shield D0 (RX). Its 3.3 V signal is high enough for the UNO to read |
| RX | Not connected. Never connect it to UNO D1/TX: that sends 5 V and debug text into the GPS |
| PPS | Not connected |

The first fix outdoors can take 1–5 minutes (cold start). The blue LED blinks once a second once it has a fix.

### 4.7 Relay and warning load

For the 1-channel 5 V module with a **JQC3F-05VDC-C** (SRD-05VDC-SL-C style) relay:

| Relay module | Connects to |
|---|---|
| DC+ (VCC) | 5 V from the buck converter (the coil draws ~70–90 mA, too much for an Arduino pin) |
| DC− (GND) | GND |
| IN | A2 |
| COM | 5 V |
| NO | Buzzer / LED beacon **+** (its − goes to GND) |
| NC | Not connected (it would sound the buzzer all the time) |

**Trigger jumper (H / L):** the firmware is set for `RELAY_ACTIVE_LOW true`, so put the
jumper on **L (low-level trigger)**. If you put it on **H**, or your board has no jumper and
turns on with a HIGH signal, set `#define RELAY_ACTIVE_LOW false`.
Check it like this: at power-on the robot clicks the relay 3 times and then it must stay **off** (the buzzer is silent).
If the buzzer stays on, the setting is the wrong way round.

To drive a 12 V siren, a spray-paint marker or a pump instead, put that load and its own supply on COM/NO. The relay keeps it isolated from the logic.

### 4.8 Complete connection list (what to draw in Cirkit Designer)

The finished drawing is the [Cirkit Designer project](https://app.cirkitdesigner.com/project/c698acef-d970-4b9e-9ab7-b6de86c6a973), also saved as `circuit/PotholeRobot_12V.ckt`.

```
BATTERY+  → SWITCH → SHIELD EXT_PWR+ , BUCK IN+
BATTERY−  → SHIELD EXT_PWR− , BUCK IN−
BUCK OUT+ (5.0 V) → SHIELD +5V, ESP32-CAM 5V, HC-SR04 VCC, MPU6050 VCC, NEO-6M VCC, RELAY DC+, RELAY COM
BUCK OUT− → SHIELD Gnd, ESP32-CAM GND, HC-SR04 GND, MPU6050 GND, NEO-6M GND, RELAY DC−, BUZZER−, R2 (2k) end
SHIELD A0 → HC-SR04 TRIG          SHIELD A1 ← HC-SR04 ECHO
SHIELD A2 → RELAY IN              RELAY NO → BUZZER+
SHIELD A4 ↔ MPU6050 SDA           SHIELD A5 → MPU6050 SCL
SHIELD D0 ← NEO-6M TX
SHIELD D9 ← ESP32-CAM U0T (GPIO1)
SHIELD D10 → R1 1k → node → ESP32-CAM U0R (GPIO3);  node → R2 2k → GND
SHIELD M1 → front-left motor   M2 → rear-left   M3 → rear-right   M4 → front-right
ARDUINO UNO: no wires, the shield plugs onto it
```

### 4.9 Wire colours and wiring order

The drawing uses one colour per job. Using the same colours on the robot makes it easy to check.

| Colour in the drawing | Used for |
|---|---|
| Orange | 12 V battery + |
| Red | 5 V |
| Black | Ground (including battery −) |
| Yellow / grey | The two wires of each motor |
| Blue | HC-SR04 TRIG → A0 |
| Cyan | HC-SR04 ECHO → A1 |
| Purple | Relay IN → A2 |
| Dark green | MPU6050 SDA → A4 |
| Light green | MPU6050 SCL → A5 |
| Brown | GPS TX → D0 |
| Pink | ESP32-CAM U0T → D9 |
| Teal | D10 → R1 → ESP32-CAM U0R, and R2 |
| Magenta | Relay NO → buzzer + |

Wire in this order, with the battery **disconnected** until step 8:

1. Plug the shield onto the UNO and remove the shield's `PWR` jumper.
2. Motors to M1–M4 (yellow, grey).
3. Battery, fuse, switch, `EXT_PWR` and buck input (orange, black). Leave the buck output empty.
4. Connect the battery, set the buck to **5.0 V** with a multimeter, then disconnect the battery again.
5. Buck output to the shield's 5V and Gnd, and to the ESP32-CAM (red, black).
6. HC-SR04, relay, buzzer, MPU6050 and GPS: red and black first, then the signal wires.
7. ESP32-CAM signal wires with R1 and R2 (pink, teal).
8. Check every wire against the drawing, check that 5 V and Gnd are not shorted, then connect the battery.

## 5. Software setup

### 5.1 Arduino UNO
1. Arduino IDE → **Library Manager** → install **"Adafruit Motor Shield library"** (the V1 library, `AFMotor.h`) and **"TinyGPSPlus"** (Mikal Hart).
2. Open `PotholeRobot/PotholeRobot.ino`, Board = **Arduino Uno**.
3. **Unplug the GPS TX → D0 wire**, then upload. Plug it back in afterwards.
4. Serial Monitor at **9600** shows the `$ST`/`$PH` lines and the calibration result.

### 5.2 ESP32-CAM
1. Boards Manager → install **"esp32 by Espressif Systems"** (2.0.x or 3.x).
2. Board = **AI Thinker ESP32-CAM**, Partition = **Huge APP (3MB No OTA)**, PSRAM = **Enabled**.
3. Unplug the ESP32-CAM's U0R/U0T wires from the robot. Seat it on the **ESP32-CAM-MB** board and upload `PotholeCam/PotholeCam.ino`. With an FTDI adapter instead, hold GPIO0 to GND during reset.
4. Put the board back in the robot and reconnect U0R/U0T.
5. Optionally insert a FAT32 microSD card for photos and `potholes.csv`.

## 6. Using it

1. Place the robot on **normal, flat road** and switch on. **Don't move it for about 3 seconds**: it measures the normal ground distance and the gravity/tilt baseline.
2. Three relay clicks mean it's about to move. Then it patrols forward on its own (`AUTO_START true`).
3. On a phone, join the Wi-Fi **PotholeBot** (password **pothole123**) and open **http://192.168.4.1**.
4. When a pothole is found, the robot:
   **stops → alarm (relay) → GPS-tagged report → ESP32-CAM photo → reverses → turns (alternating left/right) → carries on.**
5. Dashboard controls: *Auto patrol, Pause, Resume, Manual*, a drive pad (or arrow keys/WASD), speed ±, *Recalibrate*, *Test alarm*, *Snapshot* and flash mode. Manual driving uses a dead-man timer: release the button and it stops within 0.6 s.
6. **Download CSV log** gives one row per hazard: time, type, depth, shock, latitude/longitude, photo file and a Google Maps link.

### Hazard types

| Type | Detected by | Meaning |
|---|---|---|
| POTHOLE | HC-SR04 | Ground at least `POTHOLE_DEPTH_CM` further away than normal, or no echo at all (very deep, or an edge) |
| HUMP | HC-SR04 | Ground at least `HUMP_HEIGHT_CM` closer than normal (speed breaker or obstacle) |
| ROUGH | MPU6050 | A shock bigger than `JOLT_THRESHOLD_G` while driving |
| TILT | MPU6050 | Robot tipped past `TILT_LIMIT_DEG`. Motors stop until it's level for 2 s |
| MANUAL | Dashboard | A photo you took with *Snapshot* |

## 7. Tuning (top of `PotholeRobot.ino`)

| Setting | Default | Raise it if… / lower it if… |
|---|---|---|
| `POTHOLE_DEPTH_CM` | 3.0 | Raise it if cracks and texture cause false potholes; lower it to catch shallow holes |
| `HUMP_HEIGHT_CM` | 3.0 | Same idea for bumps |
| `NO_ECHO_IS_POTHOLE` | true | Set false if a dark, soft or wet surface loses the echo |
| `JOLT_THRESHOLD_G` | 0.55 | Raise it if motor vibration alone triggers ROUGH |
| `CRUISE_SPEED` | 150 | Lower it if the robot doesn't stop before the hole |
| `STOP_MS / REVERSE_MS / TURN_MS` | 2000/600/550 | Adjust the avoidance move for your chassis |
| `RELAY_ACTIVE_LOW` | true | false for active-HIGH relay boards |

## 8. Troubleshooting

| Symptom | Fix |
|---|---|
| Upload to the UNO fails | Unplug the GPS TX → D0 wire |
| UNO resets when the motors start | Shield `PWR` jumper still fitted, or a weak or flat battery. Add the 100 nF motor capacitors |
| "Baseline … 0/25 echoes" in the Serial Monitor | HC-SR04 too close to the ground (< 3 cm) or not pointing straight down |
| Dashboard says "no data from Arduino" | Check D9 ↔ U0T and D10 → divider → U0R, the common ground, and that both sketches use 38400 baud |
| ESP32-CAM keeps rebooting / "Brownout detector" | Its 5 V supply is weak: use short, thick wires from the buck. As a last resort, set `DISABLE_BROWNOUT 1` |
| Camera image upside down | `set_vflip(s, 1)` in `initCamera()` |
| GPS shows "searching…" | Go outdoors with the antenna facing the sky and wait a few minutes |
| IMU "NOT FOUND" | SDA/SCL swapped, or the module isn't powered. Check A4 = SDA and A5 = SCL |
