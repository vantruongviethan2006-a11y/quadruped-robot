# Hardware Design

## Bill of Materials

| Component | Qty | Notes |
|---|---|---|
| ESP32 DevKit V1 | 1 | Dual-core Xtensa LX6 @ 240 MHz, Bluetooth Classic + Wi-Fi on chip |
| PCA9685 module | 1 | 16-channel, 12-bit PWM, I2C address `0x40` |
| MG90S servo (metal gear) | 6 | ~2.2 kg·cm @ 6 V; pulse range calibrated to 110–500 ticks |
| SG90 servo | 3 | ~9 g; pulse range calibrated to 115–490 ticks |
| HC-SR04 ultrasonic sensor | 1 | 40 kHz sonar, mounted on the neck axis |
| 18650 Li-ion cell | 3 | 3.7 V nominal, 4.2 V full |
| Type-C charge + boost module | 1 | 5 V / 2 A regulated output |
| 470 µF electrolytic capacitor | 3 | Bulk filtering on both power rails |
| Formex sheet frame | 1 set | Chassis and leg links |

## Servo Channel Map (PCA9685)

| Leg | Joint | Servo | Channel | Sit angle | Stand angle |
|---|---|---|---|---|---|
| Rear Right (RR) | Hip | MG90S | 0 | 0° | 55° |
| Rear Right (RR) | Knee | MG90S | 1 | 180° | 40° |
| Front Right (FR) | Hip | MG90S | 2 | 0° | 83° |
| Front Right (FR) | Knee | SG90 | 3 | 180° | 38° |
| Rear Left (RL) | Hip | MG90S | 4 | 180° | 125° |
| Rear Left (RL) | Knee | MG90S | 5 | 10° | 155° |
| Front Left (FL) | Hip | MG90S | 6 | 180° | 115° |
| Front Left (FL) | Knee | SG90 | 7 | 0° | 95° |
| Neck (radar axis) | Yaw | SG90 | 12 | — | 90° centre, sweeps 35°–145° |

MG90S servos sit on the highest-load joints (all 4 hips + 2 rear knees). SG90 servos are used on the front knees to reduce swing weight, and on the neck.

## Wiring

| Module | Pin | Connects to | Notes |
|---|---|---|---|
| PCA9685 | SDA | ESP32 GPIO 21 | I2C bus, 400 kHz, address `0x40` |
| PCA9685 | SCL | ESP32 GPIO 22 | 50 Hz PWM output |
| PCA9685 | VCC / GND | ESP32 3.3 V / GND | Logic supply for the IC |
| Neck servo (SG90) | Signal (orange) | PCA9685 channel 12 (S) | Radar sweep 35°–145° |
| Neck servo (SG90) | +5 V (red) | Boost module +5 V output | **Routed separately from PCA9685 to prevent brown-outs** |
| Neck servo (SG90) | GND (brown) | PCA9685 channel 12 GND | Common ground across the whole system |
| HC-SR04 | TRIG | ESP32 GPIO 18 | 10 µs trigger pulse every 60 ms |
| HC-SR04 | ECHO | ESP32 GPIO 19 | Hardware interrupt (`echoISR`) |
| Power rail 1 | 2× 18650 | PCA9685 V+ / GND terminals | 2× 470 µF in parallel (940 µF total) |
| Power rail 2 | 1× 18650 + 5 V/2 A boost | ESP32 VIN (5 V) / GND | 1× 470 µF; also feeds HC-SR04 and neck servo |

## Dual Power Architecture

When all 8 leg servos lift the body or reverse direction together, instantaneous current spikes cause severe voltage sag on a shared rail — enough to reset the ESP32. The design therefore splits power into two independent rails with a common ground:

- **Rail 1 (heavy load):** 2× 18650 cells with 2× 470 µF capacitors feed the PCA9685 `V+` terminal directly, powering the 8 leg servos.
- **Rail 2 (logic):** 1× 18650 through a Type-C charge/boost module (5 V/2 A) with a 470 µF capacitor powers the ESP32, the HC-SR04, and — separately routed — the neck servo's +5 V wire (channel 12 load isolation).

Result: no hangs or spontaneous resets during stand-up, walking, or mode switching.

## PWM Parameters

- Frequency: **50 Hz** (20 ms period), standard for RC servos
- Resolution: **12-bit** (4096 ticks per period)
- MG90S calibration: 110 ticks ≈ 0°, ~305 ticks ≈ 90°, 500 ticks ≈ 180°
- SG90 calibration: 115 ticks ≈ 0°, ~305 ticks ≈ 90°, 490 ticks ≈ 180°
