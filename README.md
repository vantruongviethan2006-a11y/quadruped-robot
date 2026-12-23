<div align="center">

# 🐕 Quadruped Robot

**An ESP32-based quadruped robot dog with autonomous ultrasonic target-following, Bluetooth / Wi-Fi control, and MuJoCo sim-to-real gait tuning.**

![Platform](https://img.shields.io/badge/platform-ESP32-blue)
![Framework](https://img.shields.io/badge/framework-Arduino%20(C%2FC%2B%2B)-teal)
![Simulation](https://img.shields.io/badge/simulation-MuJoCo-orange)
![Servos](https://img.shields.io/badge/servos-9%20(6%C3%97MG90S%20%2B%203%C3%97SG90)-brightgreen)
![License](https://img.shields.io/badge/license-MIT-green)

<img src="assets/robot-1.jpg" alt="Quadruped Robot" width="720">


<div align="center">
<img src="assets/robot-2.jpg" alt="Quadruped Robot electronics" width="350">
<img src="assets/robot-3.jpg" alt="Quadruped Robot top view" width="350">
<img src="assets/robot-4.jpg" alt="Quadruped Robot wiring" width="350">
<img src="assets/robot-5.jpg" alt="Quadruped Robot battery and driver" width="350">
<img src="assets/robot-6.jpg" alt="Quadruped Robot overview" width="350">
</div>

*Course project Đồ án cơ sở 4 — Computer Engineering, Vietnam–Korea University of Information and Communication Technology (VKU), University of Danang.*
*Author: **Đào Văn Trường***

</div>

---

## Table of Contents

- [Overview](#overview)
- [Features](#features)
- [Specifications](#specifications)
- [Hardware](#hardware)
- [Wiring](#wiring)
- [Getting Started](#getting-started)
- [Control](#control)
- [How It Works](#how-it-works)
- [MuJoCo Simulation](#mujoco-simulation)
- [Repository Layout](#repository-layout)
- [Results](#results)
- [Roadmap](#roadmap)
- [References](#references)
- [License](#license)

## Overview

This quadruped robot is a four-legged robot built from scratch around an **ESP32** and a **PCA9685** 16-channel PWM driver. Nine servos drive the legs (2 DOF per leg) and a radar-style neck that sweeps an **HC-SR04** ultrasonic sensor to find and follow a target autonomously. The same robot can be driven manually over **Bluetooth Classic**, through a **Wi-Fi web controller**, or with a **PS3 gamepad** web UI.

Locomotion is a diagonal **Trot Gait** coordinated by a **finite state machine**, and the gait parameters are tuned in a **MuJoCo** physics simulation before being transferred to the real hardware (sim-to-real). A **dual power architecture** keeps the logic rail stable when all eight leg servos lift the body at once — the classic brown-out failure of small quadrupeds.

## Features

- 🤖 **Autonomous target following** — neck radar sweeps 35°–145°; the robot turns toward, approaches, holds a 10–16 cm safe distance from, or backs away from a target detected within 32 cm
- 📱 **Bluetooth manual control** — single-character commands from any Android Bluetooth Serial app
- 🌐 **Wi-Fi web controller** (optimised firmware) with OLED status display and MPU6050 IMU
- 🎮 **PS3 gamepad web UI** included in [`controller/`](controller/)
- 🦿 **Trot Gait** with diagonal pairs 180° out of phase, mirror compensation and differential steering
- 🌊 **Smooth motion** — `walkBlend` amplitude ramping and cubic Smoothstep posture interpolation, no jerking
- ⚡ **Non-blocking sensing** — HC-SR04 echo timed by hardware interrupt, EMA-filtered, zero `delay()` in the sensing path; the control loop stays at a regular 40 Hz
- 🧪 **MuJoCo sim-to-real** — gait training/optimisation scripts for walk, turn and smoothness
- 🔋 **Dual power rails** with 470 µF bulk capacitors; hip PWM is cut while scanning to save power

## Specifications

| | |
|---|---|
| **Controller** | ESP32 DevKit V1 (dual-core Xtensa LX6, 240 MHz) |
| **Servo driver** | PCA9685, 16-channel 12-bit PWM, I2C `0x40`, 50 Hz |
| **Actuators** | 6× MG90S metal-gear (hips + rear knees), 3× SG90 (front knees + neck) |
| **Degrees of freedom** | 8 leg DOF (2 per leg) + 1 neck DOF |
| **Sensor** | HC-SR04 ultrasonic on the neck axis (radar sweep 35°–145°) |
| **IMU / display** | MPU6050 + SSD1306 OLED (optimised firmware) |
| **Control links** | Bluetooth Classic SPP, Wi-Fi web UI, PS3 gamepad web UI |
| **Power** | 3× 18650 Li-ion, dual rails, Type-C charge + 5 V/2 A boost |
| **Frame** | Formex sheet chassis |
| **Control loop** | 25 ms (40 Hz), non-blocking |

## Hardware

| Component | Qty | Notes |
|---|---|---|
| ESP32 DevKit V1 | 1 | Central controller, Bluetooth + Wi-Fi on chip |
| PCA9685 module | 1 | 16-channel PWM over I2C (SDA GPIO 21, SCL GPIO 22) |
| MG90S servo | 6 | High-load joints: 4 hips + 2 rear knees |
| SG90 servo | 3 | Front knees + neck radar axis |
| HC-SR04 | 1 | TRIG GPIO 18, ECHO GPIO 19 (interrupt) |
| MPU6050 + SSD1306 OLED | 1 + 1 | Auxiliary I2C bus (GPIO 32/33), optimised firmware |
| 18650 cells + Type-C 5 V/2 A boost | 3 + 1 | Dual power architecture |
| 470 µF capacitors | 3 | Bulk filtering on both rails |

> ⚠️ **Power warning:** never power the servos from the ESP32. The leg servos run from their own rail into the PCA9685 `V+` terminal, and the neck servo's +5 V wire is routed separately from the boost module. See [docs/hardware.md](docs/hardware.md) for the full design.

## Wiring

| Leg | Hip (channel) | Knee (channel) | Stand angles (hip / knee) |
|---|---|---|---|
| Rear Right | MG90S (0) | MG90S (1) | 55° / 40° |
| Front Right | MG90S (2) | SG90 (3) | 83° / 38° |
| Rear Left | MG90S (4) | MG90S (5) | 125° / 155° |
| Front Left | MG90S (6) | SG90 (7) | 115° / 95° |
| Neck | SG90 (12) | — | 90° centre, sweeps 35°–145° |

Full channel map, pin table and power design: **[docs/hardware.md](docs/hardware.md)**

## Getting Started

```bash
git clone https://github.com/vantruongviethan2006-a11y/quadruped-robot.git
```

1. **Wire the robot** following [docs/hardware.md](docs/hardware.md).
2. **Install Arduino IDE** with the ESP32 board package (Espressif).
3. **Install libraries** from the Library Manager: `Adafruit PWM Servo Driver`, and for the optimised firmware also `Adafruit GFX` + `Adafruit SSD1306`. (`Wire.h`, `BluetoothSerial.h` ship with the ESP32 core.)
4. **Flash a firmware:**
   - [`firmware/stable/`](firmware/stable/) — stable version: Bluetooth control + autonomous radar following
   - [`firmware/optimized/`](firmware/optimized/) — MuJoCo-tuned gait, Wi-Fi web controller, OLED + IMU
5. **Power on** — the robot smoothly rises from sit to stand. Pair with the robot over Bluetooth or open the web controller.
6. **Debug the gait** with the Arduino Serial Plotter at 115200 baud (hip/knee pulse waveforms are streamed live).

## Control

Single ASCII characters over Bluetooth Serial (USB Serial accepts the same commands):

| Command | Action | | Command | Action |
|---|---|---|---|---|
| `0` | Sit | | `L` / `R` | Turn left / right |
| `1` | Stand / hold | | `A` | Toggle autonomous following |
| `F` / `B` | Walk forward / backward | | `+` / `-` / `I` | Step amplitude up / down / reset |

Autonomous behaviour by target distance:

| Distance | Behaviour |
|---|---|
| Not detected / > 32 cm | Stand, sweep neck radar, hip PWM cut to save power |
| 16–32 cm | Turn toward target and walk forward |
| 10–16 cm | Hold safe distance |
| < 10 cm | Back away |

## How It Works

```mermaid
flowchart LR
    Phone["📱 Phone / gamepad"] -- "Bluetooth · Wi-Fi" --> ESP32
    subgraph Robot
        ESP32["ESP32<br/>FSM + Trot Gait · 40 Hz"]
        HC["HC-SR04<br/>interrupt-timed echo"]
        PCA["PCA9685<br/>I2C 0x40 · 50 Hz"]
        Legs["8 leg servos · ch 0–7"]
        Neck["Neck servo · ch 12"]
    end
    HC -- distance --> ESP32
    ESP32 -- I2C --> PCA
    PCA --> Legs
    PCA --> Neck
```

- **FSM** — Sit / Stand / Radar Scan / Follow / Manual states; manual commands always pre-empt autonomy instantly.
- **Trot Gait** — diagonal pairs (FR+RL, FL+RR) oscillate 180° out of phase; hips follow `-cos(phase)`, knees lift on the positive half of `sin(phase)`; left/right mirror signs and differential amplitude handle steering.
- **Sensing** — echo pulse measured in an ISR, sampled every 60 ms, validity window 3–80 cm, confirmation counter + EMA filter reject phantom readings under servo load.

Details: **[docs/control-algorithm.md](docs/control-algorithm.md)**

## MuJoCo Simulation

<div align="center">
<img src="assets/mujoco-model-3d.png" alt="MuJoCo model of the Quadruped Robot" width="640">
</div>

The gait is tuned in MuJoCo (`simulation/quadruped_robot.xml`) before deployment:

| Script | Purpose |
|---|---|
| `train_gait.py` | Trot gait parameter training |
| `train_walk_mujoco.py` | Forward-walk optimisation |
| `train_turn_mujoco.py` | Turning optimisation |
| `train_sim2real_mujoco.py` | Smoothness / sim-to-real transfer (50 Hz C2-smooth gait) |
| `sim_auto_follow.py` | Autonomous following logic simulation |
| `xem_huan_luyen_mujoco.py` | Visualise training results |

<div align="center">
<img src="assets/ket_qua_mo_phong_di_va_re_mujoco.png" alt="MuJoCo walk and turn simulation result" width="640">
</div>

Requires MuJoCo 4.0.1 (download separately from the MuJoCo project and place it next to the scripts) plus Python with NumPy and Pillow.

## Repository Layout

```
quadruped-robot/
├── firmware/
│   ├── stable/            # Stable: Bluetooth + radar following
│   └── optimized/  # Tuned gait, Wi-Fi UI, OLED, IMU
├── simulation/          # MuJoCo model + gait training scripts
├── controller/          # PS3 gamepad web controller
├── assets/              # Photos and simulation renders
├── docs/
│   ├── hardware.md          # BOM, wiring, channel map, power design
│   └── control-algorithm.md # FSM, Trot Gait, radar following, sensing
├── README.md
└── LICENSE
```

## Results

Tested on flat flooring with a moving target at 5–40 cm:

- ✅ No brown-outs or resets even with all 8 leg servos lifting the body (dual power architecture)
- ✅ Seamless switching between autonomous and manual modes without rebooting
- ✅ Clean distance readings under servo load; lower heat/current while scanning
- ⚠️ Small Formex feet can slip on glossy tile; best on flat ground (no slope compensation yet)

## Roadmap

- [ ] IMU-based PID body stabilisation on slopes
- [ ] 12-DOF legs with inverse kinematics for lateral stepping
- [ ] ESP32-CAM owner recognition
- [ ] Wi-Fi / MQTT control beyond Bluetooth range

## 🇻🇳 Giới thiệu ngắn

Robot chó 4 chân hai chế độ: **tự hành bám mục tiêu** bằng cảm biến siêu âm HC-SR04 quét Radar trên khớp cổ, và **điều khiển qua Bluetooth / Wi-Fi / tay cầm PS3**. Hệ thống dùng ESP32, module PCA9685 điều khiển 9 servo, giải thuật dáng đi chéo Trot Gait, máy trạng thái FSM, kiến trúc nguồn kép chống sụt áp và mô phỏng MuJoCo để tối ưu dáng đi trước khi nạp xuống robot thật. Sản phẩm Đồ án cơ sở 4, ngành Kỹ thuật Máy tính, trường Đại học Công nghệ Thông tin và Truyền thông Việt – Hàn (VKU).

## References

- Espressif — *ESP32 Series Datasheet & Technical Reference Manual*
- NXP — *PCA9685 16-channel PWM controller datasheet*; Adafruit PWM Servo Driver library
- MuJoCo physics engine documentation
- HC-SR04, MG90S and SG90 technical documentation

## License

Released under the [MIT License](LICENSE).
