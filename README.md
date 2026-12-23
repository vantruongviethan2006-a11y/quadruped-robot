# 🐕 Quadruped Robot — ALBERT_DOG

**A four-legged robot dog with two operating modes: autonomous target-following with an ultrasonic "radar" head, and manual control over Bluetooth.**

![ALBERT_DOG robot](assets/robot-model.jpg)

Built on the **ESP32** with a **PCA9685** 16-channel PWM driver driving **9 servos** (8 leg joints + 1 neck), a **Trot Gait** locomotion algorithm, a **finite state machine (FSM)** controller, and a **dual power architecture** that keeps the logic rail stable under heavy servo loads.

![Platform](https://img.shields.io/badge/platform-ESP32-blue)
![Framework](https://img.shields.io/badge/framework-Arduino%20(C%2FC%2B%2B)-teal)
![Servos](https://img.shields.io/badge/servos-9%20(6%C3%97MG90S%20%2B%203%C3%97SG90)-orange)
![Control](https://img.shields.io/badge/control-Bluetooth%20Classic%20SPP-lightgrey)
![License](https://img.shields.io/badge/license-MIT-green)

> Course project *Đồ án cơ sở 4* (Computer Engineering), Vietnam–Korea University of Information and Communication Technology (VKU), University of Danang.
> Author: **Đào Văn Trường** · Advisor: **Dr. Vương Công Đạt**

---

## ✨ Features

- **🤖 Autonomous target following** — the neck servo sweeps an HC-SR04 ultrasonic sensor from 35° to 145° like a radar. When a target is detected within 32 cm, the robot turns toward it, walks forward, holds a safe distance of 10–16 cm, and backs away if the target gets closer than 10 cm.
- **📱 Bluetooth manual control** — connects to any Android Bluetooth Serial app as **`ALBERT_DOG`** (Bluetooth Classic SPP). Single-character commands for sit, stand, forward, backward, turn left/right, and step-amplitude tuning.
- **🦿 Trot Gait locomotion** — diagonal leg pairs move 180° out of phase, driven by continuous trigonometric waveforms with left/right mirror compensation and differential steering.
- **🌊 Smooth motion blending** — `walkBlend` ramps gait amplitude in/out and cubic Smoothstep interpolation moves between sit/stand postures, so the robot never jerks or browns out the supply.
- **⚡ Non-blocking sensing** — the HC-SR04 echo pulse is measured with a hardware interrupt (`echoISR`), sampled every 60 ms with EMA noise filtering. Zero `delay()` in the sensing path keeps the 40 Hz control loop perfectly regular.
- **🔋 Dual power architecture** — separate rails for the 8 leg servos and for logic + neck servo, with 470 µF bulk capacitors, eliminating ESP32 resets when all legs lift the body at once.
- **🧪 MuJoCo sim-to-real tuning** — gait parameters are optimised in a MuJoCo physics simulation (walk/turn/smoothness training scripts in [`simulation/`](simulation/)) before being flashed to the real robot.
- **🌐 Wi-Fi web controller + OLED + IMU** — the optimised firmware adds a browser-based controller, an SSD1306 status display and MPU6050 attitude sensing; a PS3 gamepad web UI is included in [`controller/`](controller/).
- **💤 Power saving** — while scanning for a target, PWM to the 4 hip servos is cut, reducing static current draw and heat.

## 🧠 System Architecture

```mermaid
flowchart LR
    Phone["📱 Android app<br/>(Bluetooth Serial)"] -- "Bluetooth Classic SPP<br/>'ALBERT_DOG'" --> ESP32
    subgraph Robot
        ESP32["ESP32 DevKit V1<br/>FSM + Trot Gait<br/>40 Hz control loop"]
        HC["HC-SR04 ultrasonic<br/>TRIG GPIO18 · ECHO GPIO19 (interrupt)"]
        PCA["PCA9685 PWM driver<br/>I2C 0x40 · SDA 21 · SCL 22<br/>50 Hz, 12-bit"]
        Legs["8 leg servos<br/>channels 0–7<br/>6× MG90S + 2× SG90"]
        Neck["Neck servo SG90<br/>channel 12<br/>radar sweep 35°–145°"]
        P1["Power rail 1<br/>2× 18650 + 2× 470 µF<br/>→ PCA9685 V+"]
        P2["Power rail 2<br/>1× 18650 + Type-C 5V/2A boost<br/>+ 470 µF → ESP32, HC-SR04, neck"]
    end
    HC -- distance --> ESP32
    ESP32 -- I2C --> PCA
    PCA --> Legs
    PCA --> Neck
    P1 --> Legs
    P2 --> ESP32
    P2 --> Neck
```

### Finite State Machine

```mermaid
stateDiagram-v2
    [*] --> Stand
    Stand --> Sit: '0'
    Sit --> Stand: '1'
    Stand --> Manual: 'F' 'B' 'L' 'R'
    Manual --> Stand: '1'
    Stand --> RadarScan: 'A' (autoFollow)
    RadarScan --> Follow: target ≤ 32 cm
    Follow --> RadarScan: target lost
    Follow --> Manual: manual command
    RadarScan --> Manual: manual command
    Manual --> Sit: '0'
```

## 🔩 Hardware

| Component | Qty | Role |
|---|---|---|
| ESP32 DevKit V1 | 1 | Central controller, Bluetooth Classic, FSM + gait math |
| PCA9685 16-channel PWM module | 1 | 50 Hz servo pulses over I2C (0x40) |
| MG90S metal-gear servo | 6 | 4 hips + 2 rear knees (high load joints) |
| SG90 servo | 3 | 2 front knees + neck radar axis |
| HC-SR04 ultrasonic sensor | 1 | Target distance sensing on the neck |
| 18650 Li-ion cells | 3 | Dual power rails |
| Type-C charging + 5 V/2 A boost module | 1 | Regulated logic rail |
| 470 µF electrolytic capacitors | 3 | Bulk filtering against servo current spikes |
| Formex frame | 1 set | Lightweight mechanical chassis |

Full wiring and channel allocation: **[docs/hardware.md](docs/hardware.md)**

## 🎮 Bluetooth Command Set

Connect to **`ALBERT_DOG`** from any Bluetooth Serial terminal app and send single ASCII characters:

| Command | Action |
|---|---|
| `0` | Sit down |
| `1` | Stand up / hold position |
| `F` | Walk forward |
| `B` | Walk backward |
| `L` | Turn left |
| `R` | Turn right |
| `A` | Toggle autonomous radar target-following |
| `+` / `-` | Increase / decrease step amplitude |
| `I` | Reset step amplitude |

### Autonomous behaviour zones

| Distance to target | Behaviour |
|---|---|
| > 32 cm or not detected | Stand still, sweep neck radar 35°–145°, hip PWM cut to save power |
| 16–32 cm | Turn toward target (neck angle) and walk forward |
| 10–16 cm | Stand still, hold safe distance |
| < 10 cm | Walk backward |

## 🚀 Getting Started

1. **Wire the robot** following [docs/hardware.md](docs/hardware.md). Pay attention to the dual power rails — the neck servo's +5 V wire must come from the boost module, **not** from the PCA9685.
2. **Install Arduino IDE** and the ESP32 board package (Espressif).
3. **Install the library** `Adafruit PWM Servo Driver` from the Library Manager. (`Wire.h` and `BluetoothSerial.h` ship with the ESP32 core.)
4. **Open the firmware** in [`firmware/Albert_Integrated/`](firmware/Albert_Integrated/) (stable Bluetooth version) or [`firmware/Albert_Integrated_Optimized/`](firmware/Albert_Integrated_Optimized/) (MuJoCo-tuned gait, Wi-Fi web controller, OLED + MPU6050) and upload to the ESP32 DevKit V1 at 115200 baud.
5. **Power on**: the robot smoothly rises from sit to stand. Pair your phone with **`ALBERT_DOG`** and send commands from the table above.
6. **Debug the gait** with the Arduino Serial Plotter at 115200 baud — hip (Servo0) and knee (Servo1) pulse values are streamed in real time.

## 🦿 How the Trot Gait Works

- Diagonal pairs **(FR + RL)** and **(FL + RR)** oscillate **180° out of phase**.
- **Hip joints** follow `-cos(phase)` (front amplitude 18.0°, rear 23.08°); **knee joints** lift only on the positive half of `sin(phase)` (23.08°), so feet lift while swinging forward and stay planted while pushing.
- Left/right servos are mirror-mounted, so sign coefficients (`sideHipSign`, `sideKneeLiftSign`) normalise rotation direction per side.
- Turning uses differential amplitude: inner legs scale ×0.3, outer legs ×1.2.
- `walkBlend ∈ [0, 1]` multiplies all gait offsets before they are added to the calibrated standing angles, giving smooth start/stop transitions.

Algorithm details: **[docs/control-algorithm.md](docs/control-algorithm.md)**

## 🧪 MuJoCo Simulation

![MuJoCo model](assets/mujoco_albert_dog_3d.png)

The robot is modelled in MuJoCo (`simulation/albert_dog.xml`) and its gait is tuned in simulation before deployment:

| Script | Purpose |
|---|---|
| `train_gait.py` | Trot gait parameter training |
| `train_walk_mujoco.py` | Forward-walk optimisation |
| `train_turn_mujoco.py` | Turning optimisation |
| `train_sim2real_mujoco.py` | Smoothness / sim-to-real transfer (50 Hz C2-smooth gait) |
| `sim_auto_follow.py` | Autonomous target-following logic simulation |
| `xem_huan_luyen_mujoco.py` | Visualise training results |

![Simulation result](assets/ket_qua_mo_phong_di_va_re_mujoco.png)

Requires MuJoCo 4.0.1 (download separately from the MuJoCo project) placed next to the scripts, plus Python with NumPy and Pillow.

## 📊 Results

Tested on flat flooring with a moving target in the 5–40 cm range, monitored via Serial Plotter:

- ✅ Stable operation with **no brown-outs or resets**, even with all 8 leg servos lifting the body — thanks to the dual power architecture.
- ✅ Seamless switching between autonomous and manual modes at any time, without rebooting.
- ✅ Clean distance readings under servo load (interrupt-based sensing + EMA filter), no phantom jumps.
- ✅ Noticeably lower heat and current draw while waiting, from cutting hip PWM during radar scan.

### Known limitations

- Small Formex feet on glossy tile can slip slightly, reducing walking speed (2 DOF per leg).
- No IMU yet — best on flat ground; body tilt on steep slopes is not compensated.

## 🗺️ Roadmap

- [ ] IMU (MPU6050/BMI160) + PID body stabilisation and an OLED status display
- [ ] 12-DOF legs with inverse kinematics for lateral stepping
- [ ] ESP32-CAM owner recognition
- [ ] Wi-Fi / MQTT remote control beyond Bluetooth range

## 📁 Repository Structure

```
quadruped-robot/
├── firmware/
│   ├── Albert_Integrated/            # Stable firmware: Bluetooth + radar following
│   └── Albert_Integrated_Optimized/  # MuJoCo-tuned gait, Wi-Fi web UI, OLED, IMU
├── simulation/          # MuJoCo model (albert_dog.xml) + gait training scripts
├── controller/          # PS3 gamepad web controller
├── assets/              # Robot photos and simulation renders
├── docs/
│   ├── hardware.md          # BOM, wiring, servo channel map, power design
│   ├── control-algorithm.md # FSM, Trot Gait, radar following, sensing
│   ├── Bao-cao-Do-an-co-so-4.docx                  # Full course report (Vietnamese)
│   └── Slide_Bao_Cao_Do_An_Co_So_4_Albert_Dog_v2.pptx
├── README.md
└── LICENSE
```

## 🇻🇳 Giới thiệu ngắn

Robot chó 4 chân hai chế độ: **tự hành bám mục tiêu** bằng cảm biến siêu âm HC-SR04 quét Radar trên khớp cổ, và **điều khiển qua Bluetooth** (tên thiết bị `ALBERT_DOG`). Hệ thống dùng ESP32, module PCA9685 điều khiển 9 servo, giải thuật dáng đi chéo Trot Gait, máy trạng thái FSM và kiến trúc nguồn kép chống sụt áp. Đây là sản phẩm Đồ án cơ sở 4, ngành Kỹ thuật Máy tính, trường Đại học Công nghệ Thông tin và Truyền thông Việt – Hàn (VKU).

## 📚 References

- Espressif — *ESP32 Series Datasheet & Technical Reference Manual*
- NXP — *PCA9685 16-channel PWM controller datasheet*; Adafruit PWM Servo Driver library
- HC-SR04, MG90S and SG90 technical documentation

## 📄 License

Released under the [MIT License](LICENSE).
