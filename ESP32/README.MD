# ESP32 Micromouse Line Follower

<p align="center">
  <img src="media/images/orthograph_view.png" alt="ESP32 micromouse PCB orthographic view" width="750"/>
  <br><em>New ESP32 PCB v2.1 orthographic 3D assembly</em>
</p>

<p align="center">
  <strong>ESP32-based line-following and maze-navigation platform</strong>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ESP32-DevKit_V1-E7352C?logo=espressif&logoColor=white" alt="ESP32"/>
  <img src="https://img.shields.io/badge/KiCad-PCB_Design-blue" alt="KiCad"/>
  <img src="https://img.shields.io/badge/Status-Developing-orange" alt="Developing"/>
  <img src="https://img.shields.io/badge/PCB-Design_Completed-brightgreen" alt="PCB Design Completed"/>
</p>

## Project Status

> **Current phase: Developing — PCB Design Completed**

The ESP32 hardware revision **v2.1** has a complete KiCad schematic and PCB layout. Firmware integration and final hardware validation are still in progress.

| Area | Status |
|---|---|
| ESP32 PCB schematic | Completed |
| ESP32 PCB layout v2.1 | Completed |
| 3D PCB assembly model | Completed |
| ESP32 QTR sensor test code | Available |
| Motor, OLED, IMU, and button integration | In development |
| On-board firmware validation | Pending |

---

## Overview

This repository branch is an ESP32 upgrade of a micromouse-style autonomous line follower. It uses an eight-channel reflectance sensor array for position feedback, a TB6612FNG dual motor driver for differential drive, and an ESP32 DevKit V1 for sensing, control, user interface, and future navigation logic.

The PCB also provides room for an OLED display, an MPU6050 inertial sensor, menu buttons, battery monitoring, protection, and separate 5 V / 6 V regulated supplies.

<p align="center">
  <img src="media/images/top_view.png" alt="ESP32 micromouse top view" width="650"/>
  <br><em>Top layout of the ESP32 Micromouse with motors and PCB v2.1</em>
</p>

<p align="center">
  <img src="media/images/pcb_v2.1.png" alt="ESP32 micromouse PCB v2.1" width="650"/>
  <br><em>New PCB v2.1 assembly render</em>
</p>

---

## Main Features

- Eight-channel analog line sensing with the Pololu QTR-8A
- ESP32-WROOM-32 / ESP32 DevKit V1 control
- TB6612FNG dual H-bridge motor driver
- Differential N20 geared-motor support
- 0.96-inch I2C OLED display
- MPU6050 6-axis IMU
- Three-button user interface
- Status LED indication
- 2S LiPo battery input and reverse-polarity protection
- Dedicated 5 V and 6 V buck-converter circuitry
- Battery-voltage sensing
- KiCad schematic, PCB layout, footprints, and 3D model

---

## Hardware

| Subsystem | Component / Module |
|---|---|
| Controller | ESP32-WROOM-32 / ESP32 DevKit V1 |
| Line sensor | QTR-8A, 8-channel reflectance array |
| Motor driver | TB6612FNG dual H-bridge |
| Motors | GA12-N20 geared motors |
| IMU | GY-521 / MPU6050 |
| Display | DM-OLED096-636, 0.96-inch 128×64 OLED |
| Power input | 2S 7.4 V LiPo battery |
| Buck converters | MP1584EN-based 5 V and 6 V outputs |
| Protection | AO4407A MOSFET circuit, PTC fuse, SPDT switch |
| UI | Three push buttons and one status LED |

### PCB v2.1

The `pcb_v2.0` directory contains the complete KiCad PCB v2.1 project:

- `pcb_v2.0/pcb_v2.1.kicad_sch` - top-level schematic
- `pcb_v2.0/pcb_v2.1.kicad_pcb` - board layout
- `pcb_v2.0/pcb_v2.1.kicad_pro` - KiCad project
- `pcb_v2.0/pcb_v2.1.step` - 3D STEP model
- Separate subsystem schematics for power, protection, sensors, display, IMU, motor control, I/O, and battery monitoring

Open the project in **KiCad 10 or a compatible newer release**.

---

## System Architecture

```text
2S LiPo Battery
      │
      ├── Protection and power switch
      ├── 6 V regulated rail ──► TB6612FNG ──► Left / Right N20 motors
      └── 5 V buck output ─────► ESP32 and peripherals
                                      │
                                      ├── QTR-8A analog sensor array
                                      ├── MPU6050 over I2C
                                      ├── OLED display over I2C
                                      └── Menu buttons / status LED
```

---

## ESP32 Pin Configuration

The current pin allocation is documented in detail in [pin_config.md](media/images/pin_config.md).

| Function | ESP32 GPIO |
|---|---|
| QTR-8A sensors | GPIO26, 25, 33, 32, 35, 34, 39, 36 |
| OLED SDA / MPU6050 SDA | GPIO21 |
| OLED SCL / MPU6050 SCL | GPIO22 |
| MPU6050 interrupt | GPIO12 — strapping pin, verify startup behavior |
| TB6612FNG PWMA / PWMB | GPIO4 / GPIO19 |
| TB6612FNG AIN1 / AIN2 | GPIO14 / GPIO13 |
| TB6612FNG BIN1 / BIN2 | GPIO23 / GPIO18 |
| TB6612FNG STBY | GPIO27 |
| Menu buttons | GPIO15, 16, 5 |
| Status LED | GPIO2 / GPIO12 — verify PCB wiring |

> GPIO12, GPIO5, and GPIO15 are ESP32 strapping pins or boot-sensitive pins. Verify every pull-up, pull-down, and external peripheral during cold boot and reset before final fabrication.

---

## Firmware and Test Code

The ESP32 sensor test sketch is located at:

```text
testing_phase_code/ESP32_test_code/qtrSensor.ino
```

It is a low-level 8-channel analog sensor test that:

- reads all eight QTR channels over ADC
- runs at 12-bit ADC resolution
- prints tab-separated values over serial
- toggles the IR control signal on GPIO4

Project-wide Arduino Nano firmware and experiments are available in:

- [`micromouse_v1/`](../micromouse_v1/)
- [`testing_phase_code/`](../testing_phase_code/)

The Nano PlatformIO firmware includes sensor calibration, PID line following, intersection detection, left/right-hand path selection, path recording, and path simplification.

---

## Getting Started

### 1. Open the PCB

1. Install a KiCad release compatible with the project.
2. Open `pcb_v2.0/pcb_v2.1.kicad_pro`.
3. Review the schematic and PCB layout before producing manufacturing files.
4. Use the STEP model for enclosure and mechanical clearance checks.

### 2. Test Sensor Hardware

The ESP32 test sketch assumes the QTR outputs are connected through suitable signal conditioning or resistor dividers so that ESP32 ADC inputs remain within specification.

Example setup:

1. Select an ESP32 DevKit V1 board in the Arduino IDE.
2. Open `testing_phase_code/ESP32_test_code/qtrSensor.ino`.
3. Upload the sketch.
4. Open Serial Monitor at `115200` baud.
5. Sweep the robot over the line and check that readings change consistently.

### 3. Hardware Checklist

- [ ] Confirm exact DevKit and module footprints
- [ ] Verify all ground connections are common
- [ ] Verify 3.3 V, 5 V, and 6 V rail levels
- [ ] Check LiPo connector polarity
- [ ] Verify motor supply and TB6612 current limits
- [ ] Verify QTR outputs never exceed ESP32 ADC limits
- [ ] Verify I2C addresses and pull-ups
- [ ] Test strapping-pin circuits through repeated cold boots
- [ ] Run sensor, motor, OLED, IMU, and button tests independently
- [ ] Confirm motor and PWM trace widths for the required stall current

---

## Project Gallery

### ESP32 PCB v2.1

<p align="center">
  <img src="media/images/orthograph_view.png" alt="PCB orthographic 3D view" width="470"/>
  <br><em>Orthographic 3D assembly — ESP32, OLED, IMU, sensor interface, motor driver, and GA12-N20 motors</em>
</p>

<p align="center">
  <img src="media/images/top_view.png" alt="PCB top 3D view" width="470"/>
  <img src="media/images/pcb_v2.1.png" alt="PCB v2.1 3D assembly view" width="470"/>
</p>

<p align="center">
  <em>Top layout (left) and complete PCB v2.1 assembly render (right)</em>
</p>

### ESP32 Video

- [Watch the ESP32 development recording](media/video/Recording%202026-11-27%20234506.mp4)

### Previous Robot Revision

<p align="center">
  <img src="../media/V1/bot_top_view.jpg" alt="Previous revision top view" width="450"/>
  <img src="../media/V1/bot_isometric_view.jpg" alt="Previous revision isometric view" width="450"/>
</p>

- [V1 assembled PCB](../media/V1/pcb_after_component_assembly.jpg)
- [V1 PCB after etching](../media/V1/PCB_After_etching.jpg)
- [V1 demonstration video](../media/V1/Demo_video.mp4)

---

## Project Structure

```text
ESP32/
├── library/                 # KiCad symbols, footprints, and 3D models
├── media/
│   ├── images/              # PCB renders and pin documentation
│   └── video/               # Development recordings
├── pcb_v2.0/
│   ├── pcb_v2.1.kicad_pro   # KiCad project
│   ├── pcb_v2.1.kicad_sch   # Top-level schematic
│   ├── pcb_v2.1.kicad_pcb   # PCB layout
│   └── *.kicad_sch          # Subsystem schematics
└── README.MD
```

---

## Development Roadmap

- [ ] Complete ESP32 firmware for line following
- [ ] Add sensor calibration and ADC filtering
- [ ] Implement PID tuning and motor PWM control
- [ ] Add OLED menu and diagnostic display
- [ ] Add MPU6050 heading and motion feedback
- [ ] Validate battery monitoring
- [ ] Add intersection and maze-navigation logic
- [ ] Fabricate and assemble PCB v2.1
- [ ] Run end-to-end hardware tests
- [ ] Tune the robot on the final chassis

---

## Safety and Design Notes

- Never connect a battery with reversed polarity.
- Keep motor power and digital signal grounds common where required, but route motor current away from sensor traces.
- Do not power motors directly from ESP32 logic rails.
- Use appropriate decoupling near the ESP32, motor driver, converters, and sensor modules.
- Keep QTR analog traces short and away from PWM and high-current paths.
- Maintain RF-clearance requirements around the ESP32 antenna.
- Confirm the real breakout-board pull-ups and strapping-pin behavior before soldering the final assembly.

---

## License

See the repository license and component datasheets for applicable terms.