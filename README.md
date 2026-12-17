# 5-DOF Arduino Robotic Arm (PCA9685 + Record/Playback + Serial API)

A 5-degree-of-freedom (base, shoulder, elbow, wrist, gripper) robotic arm controlled by an **Arduino Uno** and **PCA9685 16-channel I²C PWM driver**. Supports smooth non-blocking joint interpolation, per-joint collision limits, manual potentiometer control, **EEPROM-backed record & playback**, and a **Serial command parser** for PC or web-dashboard control.

## Highlights

- **Non-blocking smooth motion:** Uses `millis()` linear/stepped interpolation per joint so servos glide smoothly instead of snapping at full speed.
- **Software collision limits:** Every joint enforces calibrated `minDeg` / `maxDeg` bounds before writing to the PCA9685.
- **Dual control + automation:** Switch between live potentiometer control, Serial commands (`SET`, `SAVE`, `PLAY`, `STOP`, `HOME`, `STATUS`, `CLEAR`), and automatic playback of recorded waypoints stored in EEPROM (survives power cycles).
- **Safe first-power-up calibration sketch:** Dedicated `calibration_first_boot.ino` centers one joint at a time at 90° so mechanical linkages don't bind or snap on initial assembly.
- **Dedicated servo power rail:** External 5V–6V high-current supply powers the PCA9685 `V+` terminal with a shared common ground to the Arduino.

## Bill of Materials (BOM)

| Component | Qty | Specification / Notes |
| --- | --- | --- |
| Microcontroller | 1 | Arduino Uno R3 (ATmega328P) |
| PWM Servo Driver | 1 | PCA9685 16-channel 12-bit I²C module (`0x40` default address) |
| Heavy-Duty Servos | 3 | MG996R metal-gear servos (Base, Shoulder, Elbow) |
| Light-Duty Servos | 2 | SG90 or MG90S micro servos (Wrist pitch, Gripper) |
| Potentiometers | 5 | 10 kΩ linear rotary pots (manual joint control) |
| Pushbuttons | 2 | Tactile switches (Mode toggle + Record waypoint; uses `INPUT_PULLUP`) |
| External Servo Supply | 1 | Regulated **5V–6V, 5A–6A** DC power supply (e.g., 5V 6A barrel adapter or UBEC from 2S LiPo) |
| Decoupling Capacitor | 1 | 1000 µF, 16V electrolytic cap across PCA9685 `V+` / `GND` screw terminal |
| Mechanical Kit | 1 | 5-DOF aluminum/acrylic robotic arm frame + M3 hardware |

## Torque & Current Budget

Do **not** power MG996R servos from the Arduino Uno 5V pin (which can only safely supply ~300–400 mA).

| Joint | Servo | Typical Torque (5V–6V) | Idle Current | Moving (No Load) | Stall Current (Peak) |
| --- | --- | --- | --- | --- | --- |
| Base | MG996R | ~9.4–11 kg·cm | ~10 mA | 300–500 mA | ~2.5 A |
| Shoulder | MG996R | ~9.4–11 kg·cm | ~10 mA | 400–600 mA | ~2.5 A |
| Elbow | MG996R | ~9.4–11 kg·cm | ~10 mA | 350–500 mA | ~2.5 A |
| Wrist | SG90 / MG90S | ~1.8–2.2 kg·cm | ~10 mA | 150–250 mA | ~0.7 A |
| Gripper | SG90 / MG90S | ~1.8–2.2 kg·cm | ~10 mA | 150–250 mA | ~0.7 A |
| **Total Peak** | **5 Servos** | — | **~50 mA** | **~1.35–2.1 A** | **~8.9 A (all stalled)** |

**Recommended power supply:** Regulated **5V–6V at 5A minimum** (6A–8A ideal if lifting heavier objects). Under normal sequential/interpolated motion, average draw stays well under 2.5 A, and the 1000 µF cap absorbs brief acceleration spikes.

## Wiring & Pinout Table

### Arduino Uno ↔ PCA9685 & Controls
| Arduino Uno Pin | Connected Module / Pin | Function |
| --- | --- | --- |
| A4 (SDA) | PCA9685 `SDA` | I²C data |
| A5 (SCL) | PCA9685 `SCL` | I²C clock |
| 5V | PCA9685 `VCC` | Logic power for PCA9685 chip ONLY (not servos) |
| GND | PCA9685 `GND` | **Common ground** shared with external servo supply |
| A0 | Potentiometer 1 wiper | Base manual angle |
| A1 | Potentiometer 2 wiper | Shoulder manual angle |
| A2 | Potentiometer 3 wiper | Elbow manual angle |
| A3 | Potentiometer 4 wiper | Wrist manual angle |
| A6* / D11 | See note below | *Uno has no A6; use 4 pots on A0–A3 + Serial for gripper, OR Arduino Nano (has A6)* |
| D2 | Button 1 → GND | Toggle MANUAL / PLAYBACK mode (`INPUT_PULLUP`) |
| D3 | Button 2 → GND | Save current pose to EEPROM sequence (`INPUT_PULLUP`) |
| D4 | Button 3 → GND | Clear recorded EEPROM sequence (hold 2 s) / optional |
| D13 | Onboard LED | Solid = MANUAL, blinking = PLAYBACK |

> **Potentiometer Note for Arduino Uno:** Because the Uno shares A4/A5 with I²C (`PCA9685`), it leaves 4 free analog pins (`A0`–`A3`). The firmware reads `A0`–`A3` for Base, Shoulder, Elbow, and Wrist, and lets you toggle the Gripper via a button (`D5`) or Serial command (`SET ...`). If you switch to an **Arduino Nano** or **Mega**, uncomment `USE_FIFTH_POT` to wire the 5th potentiometer to `A6` or `A7`.

### PCA9685 Servo Channels
| PCA9685 Channel | Joint | Servo | Safe Default Limits |
| --- | --- | --- | --- |
| CH0 | Base | MG996R | `10°` – `170°` (Home: `90°`) |
| CH1 | Shoulder | MG996R | `25°` – `155°` (Home: `90°`) |
| CH2 | Elbow | MG996R | `20°` – `160°` (Home: `90°`) |
| CH3 | Wrist | SG90 / MG90S | `15°` – `165°` (Home: `90°`) |
| CH4 | Gripper | SG90 / MG90S | `35°` (open) – `115°` (closed) (Home: `60°`) |

**External Power Terminal (`V+` / `GND` screw block on PCA9685):** Connect your regulated **5V–6V, 5A+** supply here, and double-check polarity before powering on. Verify that the **external supply GND** and **Arduino GND** are connected together.

## Safe First-Power-Up Calibration Routine

Never bolt all five horns onto the arm frame and power it up cold—if a servo sits at `15°` when code commands `90°`, it will snap at full torque and can bend brackets or strip gears.

1. **Detach all servo horns** from the arm linkages.
2. Flash `firmware/calibration_first_boot/calibration_first_boot.ino`.
3. Connect the external 5V–6V supply. All 5 servos move to their neutral center (`90°`, gripper `60°`) unloaded.
4. Power off (or leave powered holding center), then bolt each horn onto the frame with the arm positioned in its neutral upright/centered pose.
5. Open Serial Monitor at `115200` baud and test one joint at a time (`0 90`, `0 45`, `0 135`) to record exact mechanical limits without hitting the table or frame.
6. Enter those verified bounds into `JOINT_MIN[]` and `JOINT_MAX[]` in `robotic_arm_5dof_pca9685.ino`, then upload the main firmware.

## Serial Command API (`115200` baud)

Every line ends with `\n`. You can send commands from Arduino Serial Monitor, Python (`tools/arm_serial_cli.py`), or a browser WebSerial dashboard.

| Command | Example | Description |
| --- | --- | --- |
| `SET b,s,e,w,g` | `SET 90,110,75,90,60` | Smoothly move all 5 joints (clamped to safe limits) |
| `HOME` | `HOME` | Smoothly return all joints to safe home pose |
| `SAVE` | `SAVE` | Save current target pose as next waypoint in EEPROM (max 24 steps) |
| `PLAY` | `PLAY` | Start looping automated playback of saved EEPROM waypoints |
| `STOP` | `STOP` | Pause playback and return to manual/idle control |
| `CLEAR` | `CLEAR` | Wipe saved waypoint count in EEPROM |
| `STATUS` | `STATUS` | Print JSON-style line with mode, current angles, and waypoint count |

### Example Python CLI Usage
```bash
pip install pyserial
python tools/arm_serial_cli.py --port COM4
```

## Required Libraries

- `Adafruit PWM Servo Driver Library` (install via Arduino IDE Library Manager)
- Built-in `Wire` and `EEPROM`

## License

MIT License — see `LICENSE`.

## 🎥 Project Demonstration

[Watch my 5-DOF Arduino Robotic Arm in action](https://youtube.com/shorts/bMDvLXa83EM)
