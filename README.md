# EN2533 Zeven – Autonomous 5-Bar Linkage Quadruped Robot

![Platform](https://img.shields.io/badge/Platform-ESP32--S3-red.svg)
![Framework](https://img.shields.io/badge/Framework-Arduino%20%2F%20ESP--IDF-blue.svg)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20Dual--Core-green.svg)
![Kinematics](https://img.shields.io/badge/Kinematics-5--Bar%20Planar%20Linkage-orange.svg)
![Department](https://img.shields.io/badge/ENTC-University%20of%20Moratuwa-blueviolet.svg)

**Zeven** is an autonomous quadruped robot developed for the **EN2533 Robot Design and Competition** module at the Department of Electronic and Telecommunication Engineering, University of Moratuwa.

The robot features an **eight-actuator 5-bar linkage leg mechanism**, direct ESP32-S3 LEDC PWM timing, dual isolated I2C sensor buses, closed-loop PID line tracking, active dual-color detection, autonomous ball manipulation, and an embedded real-time web dashboard powered by a binary WebSocket telemetry protocol.

---

## 📑 Table of Contents

- [System Architecture](#system-architecture)
- [Kinematics & Gait Generation](#kinematics--gait-generation)
- [Hardware & Pin Mapping](#hardware--pin-mapping)
- [Dual I2C & Sensor Subsystems](#dual-i2c--sensor-subsystems)
- [FreeRTOS Multi-Core Firmware Design](#freertos-multi-core-firmware-design)
- [Binary Telemetry & Web Dashboard](#binary-telemetry--web-dashboard)
- [Building & Flashing](#building--flashing)
- [Simulation & Kinematic Analysis](#simulation--kinematic-analysis)

---

## 🏛️ System Architecture

```
                                  +---------------------------------------+
                                  |         ESP32-S3 Dual-Core MCU        |
                                  +---------------------------------------+
                                         /                         \
                             Core 1 (Real-Time Control)        Core 0 (Networking & UI)
                                     /         \                           |
                +-------------------+   +--------------------+     +-------------------+
                |   motionTask      |   |    sensorTask      |     |   telemetryTask   |
                | (50 Hz Kinematics)|   | (50 Hz I2C & ADCs) |     | (10 Hz WebSocket) |
                +-------------------+   +--------------------+     +-------------------+
                         |                       |                         |
               10x Direct LEDC PWM       Dual I2C + ADCs           Gzipped Web Dashboard
                         |                       |                 Binary Protocol Frame
       +-----------------+----------------+      |                         |
       | 8x Leg Servos (5-Bar Linkages)   |      |                         v
       | 1x Gripper Servo (Ball Pick/Drop)|      |               Browser UI (Phone/PC)
       | 1x Auxiliary Servo               |      |
       +----------------------------------+      |
                                                 v
                      +--------------------------------------+
                      | I2C0: Bosch BMI160 IMU + 3x VL53L0X   |
                      | I2C1: Yahboom 8-Ch Line Tracker      |
                      | ADCs: Dual WS2812B + LDR Color Unit  |
                      | GPIO: Active Buzzer (Pin 38)         |
                      +--------------------------------------+
```

---

## 🦿 Kinematics & Gait Generation

Each of Zeven's four legs utilizes a **symmetrical 5-bar planar linkage** driven by two high-torque metal-gear servos positioned coaxially along the motor base:

- **Motor Base Separation ($B_x$):** $12.2\text{ mm}$ ($D$ at $x = -6.1$, $A$ at $x = +6.1$, $y = 0$)
- **Proximal Links ($L_1$):** $44.62\text{ mm}$
- **Distal Links ($L_2$):** $64.00\text{ mm}$
- **Nominal Ground Clearance ($C_y$):** $-54.4\text{ mm}$
- **Dynamic Stride Length:** Adjustable $20\text{ mm}$ to $100\text{ mm}$
- **Swing Clearance:** $20\text{ mm}$ sinusoidal lift apex

### Inverse Kinematics (IK)
Given Cartesian foot coordinates $(x, z)$ relative to the hip center:
$$\text{Motor Angle } \theta = \alpha \pm \beta$$
Where $\alpha$ resolves the distance to the foot point and $\beta$ accounts for the link triangle closure, configured in an **Elbow-Out** geometry. Clamping is enforced on the cosine domain $[-1.0, 1.0]$ to guard against singularities.

### Supported Gaits
- **Trot Gait:** Diagonal pairs (FL+RR, FR+RL) alternate in stance/swing ($\Delta \phi = 0.5$).
- **Pace Gait:** Lateral pairs (FL+RL, FR+RR) step synchronously.
- **Wave / Crawl Walk:** Four-beat sequential gait with $\Delta \phi = 0.25$ phase distribution for stability.
- **Ramping & Slew Protection:** $500\text{ ms}$ soft-start ramp with max angular velocity of $400^\circ/\text{s}$ ($0.40^\circ/\text{ms}$) to prevent power rail voltage dips.

---

## 🔌 Hardware & Pin Mapping

The system has eliminated external I2C PWM expanders (PCA9685) to avoid bus arbitration bottlenecks, driving all servos directly via the ESP32-S3 hardware **LEDC** peripheral.

### Servo Actuators (50 Hz PWM, 500–2500 µs)
| Channel | Joint Name | Physical Location | ESP32-S3 GPIO | LEDC Channel |
|:---:|:---|:---|:---:|:---:|
| 0 | `CH_FL1` | Front-Left Motor 1 (Front link) | **GPIO 6** | Channel 0 |
| 1 | `CH_FL2` | Front-Left Motor 2 (Rear link) | **GPIO 5** | Channel 1 |
| 2 | `CH_RL1` | Rear-Left Motor 1 (Front link) | **GPIO 7** | Channel 2 |
| 3 | `CH_RL2` | Rear-Left Motor 2 (Rear link) | **GPIO 17** | Channel 3 |
| 4 | `CH_FR1` | Front-Right Motor 1 (Front link) | **GPIO 2** | Channel 4 |
| 5 | `CH_FR2` | Front-Right Motor 2 (Rear link) | **GPIO 1** | Channel 5 |
| 6 | `CH_RR1` | Rear-Right Motor 1 (Front link) | **GPIO 48** | Channel 6 |
| 7 | `CH_RR2` | Rear-Right Motor 2 (Rear link) | **GPIO 47** | Channel 7 |
| 8 | `CH_GRAB` | Ball Gripper Mechanism | **GPIO 4** | Channel 8 |
| 9 | `CH_AUX` | Auxiliary Servo Channel | **GPIO 41** | Channel 9 |

---

## 📡 Dual I2C & Sensor Subsystems

To eliminate latency and address contention, two independent hardware I2C engines are deployed:

### 1. I2C Bus 0 (`Wire`): Navigation & Ranging
- **SDA:** `GPIO 8` | **SCL:** `GPIO 18` (Standard 400 kHz Fast-Mode)
- **Bosch BMI160 6-Axis IMU:** Direct lightweight register driver at `0x68`. Provides pitch/roll feedback for body auto-leveling and gait stabilization.
- **3× Adafruit VL53L0X Laser ToF Sensors:**
  - **Front ToF:** Remapped to `0x32` (always enabled, no XSHUT pin needed).
  - **Left ToF:** `XSHUT` on `GPIO 14`, dynamically remapped to `0x31`.
  - **Right ToF:** `XSHUT` on `GPIO 13`, dynamically remapped to `0x30`.

### 2. I2C Bus 1 (`Wire1`): Ground Line Tracking
- **SDA:** `GPIO 16` | **SCL:** `GPIO 15`
- **Yahboom 8-Channel Infrared Line Tracker:** Address `0x12`, register `0x30`.
- Bitmask centroid calculation produces real-time lateral error values ($\text{error\_mm}$) fed directly into the closed-loop steering PID controller.

### 3. Dual Optical Color Sensors
- **Sensor 1 (Left/Front):** LDR on `GPIO 9` (`ADC1_CH8`), WS2812B LED Data on `GPIO 11`.
- **Sensor 2 (Right/Status):** LDR on `GPIO 10` (`ADC1_CH9`), WS2812B LED Data on `GPIO 3` *(Reassigned from GPIO 12 for reliable signal integrity)*.
- Active sequential RGB illumination with ambient baseline subtraction.

### 4. Audio Feedback
- **Active Buzzer:** `GPIO 38`.

---

## ⚡ FreeRTOS Multi-Core Firmware Design

The firmware runs on a multi-threaded FreeRTOS pipeline spanning both Xtensa LX7 cores:

1. **`motionTask` (Core 1, Priority 5):**
   - Runs at a strict **50 Hz** ($20\text{ ms}$) loop matching the servo PWM period.
   - Computes 5-bar inverse kinematics, gait trajectories, PID line steering, and soft-start ramping.
   - Commits joint angles directly to the hardware LEDC registers.
2. **`sensorTask` (Core 1, Priority 3):**
   - Runs at **50 Hz** ($20\text{ ms}$).
   - Queries I2C0 (BMI160 + ToF array) and I2C1 (Yahboom line tracker).
   - Updates the thread-safe telemetry mailbox protected by a spinlock (`portENTER_CRITICAL`).
3. **`telemetryTask` (Core 0, Priority 2):**
   - Runs at **10 Hz** ($100\text{ ms}$) to prevent Wi-Fi stack saturation.
   - Formats and broadcasts binary telemetry frames over WebSocket to connected dashboard clients.
4. **`loop()` Supervisor (Core 1, Priority 1):**
   - WebSocket client housekeeping, watchdog management, and heartbeat memory/stack monitoring.

---

## 🌐 Binary Telemetry & Web Dashboard

The ESP32-S3 hosts a self-contained single-page control dashboard embedded into flash storage as Gzip-compressed bytecode (`web_ui_gz.h`).

### Binary Telemetry Frame (`ArrayBuffer`)
To maintain minimum CPU overhead and sub-millisecond network packets, telemetry is pushed using a 43-byte binary frame:

| Byte Offset | Type | Field | Description |
|:---:|:---:|:---|:---|
| `0..1` | `uint8[2]` | `Header` | Magic sync bytes `0xAA 0x01` |
| `2..17` | `int16[8]` | `Angles` | Joint angles $\times 10$ ($0.1^\circ$ precision) |
| `18..19` | `int16` | `GrabDeg` | Gripper angle $\times 10$ |
| `20` | `uint8` | `GrabState` | Gripper state machine flag |
| `21` | `uint8` | `IRMask` | 8-bit Yahboom line sensor bitmask |
| `22..27` | `uint16[3]`| `ToF` | Front, Left, and Right distances in mm |
| `28..39` | `int16[6]` | `IMU` | 3-axis Accel ($mg$) & 3-axis Gyro ($m^\circ/\text{s}$) |
| `40` | `uint8` | `ColorId` | Detected Color (0=Red, 1=Green, 2=Blue) |
| `41..42` | `int16` | `LineErr` | Line tracking error $\times 10$ ($0.1\text{ mm}$) |

### Key Dashboard Features
- **Virtual Dual-Axis Joystick:** Direct speed and steering control.
- **Live 3D Telemetry & Visualizer:** Real-time visual feedback of all 8 joint angles and gripper.
- **Hardware Servo Trim Calibration:** Individual servo trims ($\pm 15^\circ$) saved permanently to NVS flash (`Preferences`).
- **One-Click Auto-Leveling:** Uses live BMI160 pitch/roll data to adjust neutral trims.
- **Autonomous Wall Following:** Integrated 3-ToF sensor logic (Auto/Left/Right) with corridor centering, dynamic corner negotiation, and real-time open-area classification (>16 cm open area, <10 mm out-of-range clamping).
- **Interactive PID & Gait Tuning:** Real-time adjustment of $K_p$, $K_i$, $K_d$, stride length, and ground clearance.

---

## 🛠️ Building & Flashing

Firmware is built with **PlatformIO**.

### 1. Main Robot Firmware
Full FreeRTOS dual-core pipeline, Web UI dashboard, line tracking, wall following, and binary telemetry:
```bash
# Navigate to the ESP32 project directory
cd ESP32

# Build and flash main firmware
pio run -e esp32-s3 -t upload -t monitor
```

### 2. Standalone Dedicated Test Environments
Specialized lightweight environments for quick testing without Wi-Fi/Web UI overhead:

- **Pure Forward Motion Test (`test_forward`):**
  Continuous forward locomotion using 2x speed Trot gait (400 ms cycle), 1.2x stride (60 mm), and interactive keyboard tuning:
  ```bash
  pio run -e test_forward -t upload -t monitor
  ```

- **Autonomous Wall Following Test (`test_wall_following`):**
  Direct 50 Hz closed-loop wall following with 3x VL53L0X ToF sensors and front obstacle avoidance:
  ```bash
  pio run -e test_wall_following -t upload -t monitor
  ```

- **Color Sensor LED Diagnostic (`test_color_led`):**
  Verifies WS2812B LEDs on GPIO 11 and GPIO 3:
  ```bash
  pio run -e test_color_led -t upload -t monitor
  ```

- **Full Hardware Diagnostic Suite (`hardware_test`):**
  Full component-by-component diagnostic (servos, IMU, ToFs, buzzer, ADCs):
  ```bash
  pio run -e hardware_test -t upload -t monitor
  ```

---

## 💻 Simulation & Kinematic Analysis

The `Simulation/` directory provides Gazebo models and simulation tools:

- `five-bar-leg-simulator.html`: Browser-based 5-bar linkage simulator for visualizing singular configurations and trajectories.
- `robot_monitor.html`: Standalone telemetry and monitor interface.
- `walk_robot.py`: Gazebo simulation gait controller implementing the identical kinematic equations as the ESP32 firmware.
- `rl_tuner.py`: Reinforcement learning script for optimizing line-following PID parameters.
- `Dog Final URDF v1-v4`: Complete URDF robot descriptions with joint limits and inertial matrices.

---

## 👥 Contributors

- **Department of Electronic and Telecommunication Engineering**
- **University of Moratuwa, Sri Lanka**
- Project Repository: [MindiyaCreations/EN2533_Zeven](https://github.com/MindiyaCreations/EN2533_Zeven)
