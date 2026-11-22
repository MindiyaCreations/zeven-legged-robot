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
- [Kinematics & Autonomous Maneuvers](#kinematics--autonomous-maneuvers) (incl. [Task 1: Grid Navigation](#task-1-grid-navigation-controlmodetask1))
- [Hardware & Pin Mapping](#hardware--pin-mapping)
- [Dual I2C & Sensor Subsystems](#dual-i2c--sensor-subsystems)
- [FreeRTOS Multi-Core Firmware Design](#freertos-multi-core-firmware-design)
- [Raw Binary UDP & WebSocket Telemetry](#raw-binary-udp--websocket-telemetry)
- [HTTP/REST API & Calibration Parameters](#httprest-api--calibration-parameters)
- [Web Dashboard Interface](#web-dashboard-interface)
- [Building & Flashing](#building--flashing)
- [Simulation & Kinematic Analysis](#simulation--kinematic-analysis)

---

## 🏛️ System Architecture

```
                                  +---------------------------------------+
                                  |         ESP32-S3 Dual-Core MCU        |
                                  +---------------------------------------+
                                         /                         \
                             Core 1 (Real-Time Control)        Core 0 (Networking & Telemetry)
                                     /         \                           |
                +-------------------+   +--------------------+     +-------------------+
                |   motionTask      |   |    sensorTask      |     |   telemetryTask   |
                | (50 Hz Kinematics)|   | (50 Hz I2C & ADCs) |     | (10 Hz UDP/WS)    |
                +-------------------+   +--------------------+     +-------------------+
                         |                       |                         |
               10x Direct LEDC PWM       Dual I2C + ADCs           Pure Binary UDP (:8888)
                         |                       |                 WebSocket & REST Server
       +-----------------+----------------+      |                         |
       | 8x Leg Servos (5-Bar Linkages)   |      |                         v
       | 1x Gripper Servo (Ball Pick/Drop)|      |               Web Dashboard / Python Client
       | 1x Auxiliary Servo               |      |
       +----------------------------------+      |
                                                 v
                      +--------------------------------------+
                      | I2C0: Bosch BMI160 IMU + 3x VL53L0X  |
                      | I2C1: Yahboom 8-Ch Line Tracker     |
                      | ADCs: Dual WS2812B + LDR Color Unit |
                      | GPIO: Active Buzzer (Pin 38)        |
                      +--------------------------------------+
```

---

## 🦿 Kinematics & Autonomous Maneuvers

Each of Zeven's four legs utilizes a **symmetrical 5-bar planar linkage** driven by two high-torque metal-gear servos positioned coaxially along the motor base:

- **Motor Base Separation ($B_x$):** $12.2\text{ mm}$ ($D$ at $x = -6.1$, $A$ at $x = +6.1$, $y = 0$)
- **Proximal Links ($L_1$):** $70.0\text{ mm}$
- **Distal Links ($L_2$):** $112.0\text{ mm}$
- **Nominal Ground Clearance ($C_y$):** $100.0\text{ mm}$
- **Dynamic Stride Length:** Adjustable $50\text{ mm}$ to $150\text{ mm}$ (Default: $75\text{ mm}$)
- **Swing Clearance:** $30\text{ mm}$ sinusoidal lift apex

### Symmetrical Kinematics & Precision Autonomous Turning

Zeven executes in-place spot pivot turns by counter-stroking lateral leg pairs:
$$\text{Stride}_{\text{turn}} = k_{\text{step}} \cdot \text{turnEff} \cdot (\text{isLeftLeg} ? +1.0 : -1.0)$$

1. **Turn Left (Standalone $90^\circ$):**
   - **Kinematics:** Right legs have positive forward stride, left legs have negative backward stride (`turnTarget = -1.0f`, `strideTarget = 0.0f`).
   - **Control:** Rotates until continuous Kalman-filtered IMU yaw angle $\Delta \psi \ge 90.0^\circ$.
2. **Turn Right (Standalone $90^\circ$):**
   - **Kinematics:** Left legs have positive forward stride, right legs have negative backward stride (`turnTarget = +1.0f`, `strideTarget = 0.0f`).
   - **Control:** Rotates until continuous Kalman-filtered IMU yaw angle $\Delta \psi \ge 90.0^\circ$.
3. **Turn Left Line:**
   - **Phase 1:** Walks forward a constant calibrated distance from NVS (`g_settings.line.junction_forward_mm`, default $35.0\text{ mm}$).
   - **Phase 2:** Spot turns left for $60.0^\circ$ measured by the IMU Kalman filter.
   - **Phase 3:** Continues turning until center sensors $S_4$ or $S_5$ (`irMask & 0x18 != 0`) lock onto the line, then seamlessly resumes forward tracking.
4. **Turn Right Line:**
   - **Phase 1:** Walks forward constant distance from NVS ($35.0\text{ mm}$).
   - **Phase 2:** Spot turns right for $60.0^\circ$ measured by the IMU Kalman filter.
   - **Phase 3:** Continues turning until center sensors $S_4$ or $S_5$ lock onto the line.
5. **Standalone U-Turn ($180^\circ$):**
   - In-place pivot turn until continuous Kalman IMU yaw angle $\Delta \psi \ge 180.0^\circ$.
6. **U-Turn Line ($120^\circ$ + Line Lock):**
   - **Phase 1:** In-place pivot turn for $120.0^\circ$ measured by the IMU Kalman filter.
   - **Phase 2:** Continues turning until center optical tracking sensors ($S_4/S_5$) detect the line.

### Line Following Modes
- **Smooth Line Following (`follow_line`):** Continuous PID steering for smooth courses without junction triggering.
- **Line Following with $90^\circ$ Turn Handling (`follow_line_90`):** Automatically detects $90^\circ$ left/right turns and T-junctions, executing **Turn Left Line** or **Turn Right Line** before returning to line tracking.

### Wall Following Mode with Gap Rejection & IMU Heading Hold
- **Modes Available:** `follow_wall_auto` (bilateral/corridor centering or unilateral tracking), `follow_wall_left`, `follow_wall_right`.
- **Validation Bounds Window ($[\text{WALL\_FOLLOW\_MIN}, \text{WALL\_FOLLOW\_MAX}]$):**
  - Configurable NVS thresholds (`min_dist_mm`, default $40.0\text{ mm}$, and `max_dist_mm`, default $220.0\text{ mm}$).
  - Wall size: `wall_size_mm` (default $240.0\text{ mm}$), the left + right ToF distance when the robot is centred. Following a single wall, the target distance is half of it ($120.0\text{ mm}$ by default), i.e. the corridor centre line. With both walls visible the robot centres on $d_L - d_R = 0$.
- **Dual Low-Pass Filter Architecture:**
  - **Full-Range Continuous LPF (`lpf_mm`):** Maintained smoothly across the entire physical range of the VL53L0X ($10\text{ mm} \le r < 8190\text{ mm}$) for telemetry logging, UDP/WebSocket streaming, and UI dashboard visualization.
  - **Dedicated Windowed Wall-Follow Reading (`left_wall_mm`, `right_wall_mm`):** Evaluated strictly within $[\text{WALL\_FOLLOW\_MIN}, \text{WALL\_FOLLOW\_MAX}]$. If the reading exceeds this window (such as when passing wall gaps, intersections, or open spaces), the wall reading is **completely disregarded** (`0xFFFF`) and its dedicated filter state is reset (`_wallLpf[idx] = -1`). This guarantees old wall history never lingers to pull the robot into open spaces. The instant a valid wall reappears, it latches immediately without lag.
- **IMU Heading Hold When Both Walls Are Absent:**
  - When both left and right walls are absent (`!leftHasWall && !rightHasWall`), the robot transitions into IMU heading hold mode, locking the corridor reference yaw ($\psi_{\text{ref}}$).
  - Maintains full forward stride while correcting steering via Kalman-filtered IMU yaw:
    $$\text{steer} = -K_{p,\text{IMU}} \cdot (\psi - \psi_{\text{ref}})$$
    with proportional gain $\text{WALL\_IMU\_KP} = 0.035$.
- **Front Obstacle Avoidance:**
  - If the front ToF detects an obstruction $\le 100\text{ mm}$, the robot slows stride and steers away from the blocked direction.

### Trot Gait Locomotion & Standing IMU Calibration
- **Default Trot Gait (`GAIT_TROT`):**
  - Zeven operates by default in **Trot Gait**, coordinating diagonal leg pairs simultaneously: Front-Left (FL) + Rear-Right (RR) in phase $0.0$, and Front-Right (FR) + Rear-Left (RL) in phase $0.5$.
  - Optimized with cubic Hermite swing trajectories ($s = 0.30$) and zero sway latency (`comShift = false`), providing dynamic balance, high agility, and fast progression across manual motion, autonomous maneuvers, line tracking, and wall following.
  - Nominal cycle period: $800\text{ ms}$ (accelerated to $400\text{ ms}$ in wall-following modes, tunable down to $300\text{ ms}$).
- **Standing IMU Zero-Rate Calibration:**
  - Automatically executed in `setup()` immediately after the stand-up sequence completes and the robot stabilizes at nominal ground clearance ($100\text{ mm}$).
  - Samples $N=100$ readings of 3-axis gyro and 3-axis accelerometer data after a mechanical settling window ($150\text{ ms}$).
  - Derives exact zero-rate gyro Z bias (`kalmanYaw.bias`), records standing pitch/roll references, resets Kalman yaw to $\psi = 0.0^\circ$, and chirps the onboard buzzer (GPIO 38).
  - Can also be re-triggered on demand at any time via the Web UI `🎯 CALIBRATE` button or REST `POST /api/imu/calibrate`.

### Ball Gripper & Pitch-Tilt Release
- Centralized NVS angles for Home ($75^\circ$), Grab ($20^\circ$), and Release ($140^\circ$).
- **Grab:** first the robot takes small steps forward or back until the front ToF reads the *approach distance* ± *tolerance* (defaults 40 ± 5 mm, Gripper tab; no reading counts as too far; gives up after 10 s). Then, standing still, only colour sensor 2 (LDR GPIO 10 / LED GPIO 3) is lit and read for the **ball colour** and it is remembered for Task 3. Colour sensor 2's own LED and the indicator LED then stay lit in that colour until the ball is released (tasks that briefly use the indicator return it to the ball colour). Then the body lowers to the *total robot height while grabbing* (default 65 mm), the gripper closes and **stays locked on the ball**, and once it has finished the robot walks forward the *front movement distance* (default 5 mm) and stands up.
- **Pitch-Tilt Release:** the front legs go to the *front leg height* (default 75 mm) and the back legs to the *back leg height* (default 125 mm), and only once tilted does the gripper sweep from the locked grab position to the release angle (then returns home), lowering the ball onto the drop zone before levelling back.
- **Gripping / releasing time:** how long the gripper takes to close (grab) or open (release), which sets how slowly it moves (default 2 s each, 0–10 s; 0 = at once). A 0.3 s settle follows before the robot rises / levels.
- All of these are in *Constant Calibration → Gripper* (saved in NVS; heights 50–150 mm, forward 0–100 mm, times 0–10 s).

### Task 1: Grid Navigation (`ControlMode::TASK1`)
3 × 3 line grid, nodes 25 cm apart (numbering and routes in `ESP32/src/task1_routes.h`):

```
8 --- 7 --- 6        N
|     |     |      W + E
3 --- 4 --- 5        S
|     |     |
2 --- 1 --- 0    START (south-east of node 0)
```

- **Start:** select `T1 NORTH` or `T1 WEST` with Button 1 and press Button 0 (see *Physical Buttons* below), or use the UI's START buttons.
  - North: straight to the line, turn left, nodes `0 1 2 3 4 5 6 7 8`.
  - West: straight to the line, turn right, nodes `0 5 6 7 4 1 2 3 8`.
- **Nodes:** every node is a junction; any junction type confirmed on 3 line samples counts as reaching the next node. Turns use the Turn Left/Right Line maneuvers; junctions are ignored for `TASK1_NODE_BLANK_MM` after leaving a node.
- **Ball holder:** on a leg after node 0, the front ToF at/below `TASK1_BALL_DETECT_MM` means the holder is at the next node. The robot stops and, with `TASK1_GRAB_BALL = false` (current setting), blinks the indicator LED red for 3 s instead of grabbing. It then reverses `TASK1_REVERSE_BALL_GRAB` (default 10 cm; set 0–100 cm in the dashboard's *Constant Calibration → Tasks* tab, saved in NVS; 0 skips the reverse), makes a line U-turn and follows the line back to the previous node.
- **Recovery:** that node + heading is one of 10 states, each with a route to node 8 that never enters the holder's node: `0E: 0 5 4 3 8`, `0S: 0 1 2 3 8`, `1E: 1 4 3 8`, `2S: 2 1 4 7 8`, `3W: 3 8`, `4W: 4 3 8`, `4N: 4 3 8`, `5S: 5 4 3 8`, `6E: 6 5 4 3 8`, `7N: 7 8`.
- **Transition to Task 2:** at node 8 (facing N or W) the robot follows the line `TASK1_SQUARE_LEG1_MM`, turns 90° towards the square north-west of node 8 (left if facing N, right if facing W) and walks `TASK1_SQUARE_LEG2_MM` into its centre.
- **Debug:** the dashboard's *Task 1 · Grid Navigation* card shows the state, node, heading, route, ball, front ToF, junction and leg distance on a live grid map, plus an event log (WebSocket `{"type":"task1"}` status and `{"type":"task1_log"}` events). `⚾ SIMULATE BALL` (`{"cmd":"task1","action":"ball"}`) tests the recovery routes without a ball holder. The same events are printed on serial as `[TASK1] ...`.
- All distances, thresholds and timeouts are constants in `config.h` (Task 1 section). Set `TASK1_CHAIN_TASK2 = true` to start Task 2 as soon as Task 1 is done.

### Task 2: Wall, Left Opening & Line (`ControlMode::TASK2`)
1. Wall follow (auto) until the front ToF sees the box within `FRONT_OBJECT_DETECT_MM` (150 mm, tune for the arena).
2. Keep wall following, **pushing the box** (no walls where the box is found, so the IMU holds the heading), until the **left wall appears** (1 cm unbroken), and after it the left ToF shows the opening: **no wall for at least `TASK2_MIN_GAP`** (default 15 cm for the 30 cm opening; Tasks tab) and then **a wall again** for 1 cm (`TASK2_LEFT_WALL_MM`). Both edges are recorded on the gait odometer at the first sample of each reading; dropouts shorter than the confirmation lengths are ignored on either side, so single glitches neither confirm nor move an edge. When the far edge passes the left ToF, the box ahead of the robot is already past the opening.
3. Stop, then walk to the **middle of the opening**, (near + far edge) / 2, plus `TASK2_BACK_DIS`, holding the IMU heading (steer correction inverted while walking backward). The ToF beam blurs both edges equally and the same odometer measures and backs up, so neither error shifts the middle. `TASK2_BACK_DIS` is now a signed correction (−20..+20 cm, default 0, Tasks tab) for where the left ToF sits relative to the turning point: e.g. ToF 4 cm ahead of the pivot → −4 cm.
4. Turn left 90° (IMU turn).
5. Wall follow until the line sensor sees a line, then stop.

- **Start:** select `TASK 2` with Button 1 and press Button 0, or `▶ START TASK 2` in the dashboard.
- **Debug:** the *Task 2 · Wall, Opening & Line* card highlights the current step and shows the front ToF, left wall, opening progress, the measured edges and middle, the planned move to the middle (with progress) and the distance travelled in the current step, with an event log (`{"type":"task2"}` / `{"type":"task2_log"}`; serial `[TASK2] ...`).
- Any step that does not finish within `TASK2_STEP_TIMEOUT_MS` stops the robot with the reason logged.

### Task 3: Colour Stations & Ball Place (`ControlMode::TASK3`)
Runs as a step program built at start from `BOX`: the station matching the **ball colour read during the grab** (stations are in the fixed order red, blue, green). Before any ball colour is read it uses the Tasks-tab `BOX` (0 = red, 1 = blue, 2 = green); the `T3 RED/GREEN/BLUE` button modes override it for testing.

1. `MoveUntilDetectColor` at the 1st junction → `GoAndPlace` **only if the colour read there matches the ball colour**, else continue
2. The same at the 2nd junction
3. The same at the 3rd junction (a ball already placed is never placed again)
4. Line follow until a right turn, turn right (line), line follow until T, forward *after the last T* (default 10 cm, Tasks tab), stop.

- **MoveUntilDetectColor:** line follow until T, forward `TASK3_DETECT_COLOR_FRONT_DIS` (default 10 cm, 0–100 cm, IMU heading), stop, lower the body to the colour reading height (default 80 mm, Tasks tab), read only colour sensor 1 (`sensors.color[0]`, LDR GPIO 9 / LED GPIO 11; sensor 2 stays dark) and light the indicator in that colour for 3 s (a mismatch with the station's colour is logged).
- **GoAndPlace:** forward *before the left turn* (default 10 cm, Tasks tab), turn left line without the forward step, line follow until the left and right ToF both see walls (the colour segment), forward *to the release point* (default 5 cm, Tasks tab), **ball release sequence**, back `TASK3_BALL_PLACE_BACK_DIS` (default 10 cm, 0–100 cm, IMU heading), U-turn line, line follow until T, turn left line.
- Junctions are ignored for `TASK3_JUNCTION_BLANK_MM` after each turn (the turn ends at the junction it turned at).
- **Start:** `T3 RED` / `T3 GREEN` / `T3 BLUE` in the Button 1 list (ball to that station, overriding the Tasks-tab BOX), or `▶ START TASK 3` in the dashboard (uses the Tasks-tab BOX). The *Task 3* card shows the three stations (colour read, ✓/✗, ★ ball station), the whole program with the current step, junction, distance and an event log (`{"type":"task3"}` / `{"type":"task3_log"}`; serial `[TASK3] ...`).

### Physical Buttons (Button 0 = GPIO 40, Button 1 = GPIO 39) & OLED
- **Button 1** selects the next mode (only while the robot is idle): `ALL NORTH` → `ALL WEST` → `T1 NORTH` → `T1 WEST` → `TASK 2` → `T3 RED` → `T3 GREEN` → `T3 BLUE` → `LINE` → `LINE 90` → `WALL` → `GRAB` → `RELEASE` → `COLOR` → back to `ALL NORTH`.
- **Button 0** starts the selected mode, or stops the robot if anything is running.
- `ALL NORTH` / `ALL WEST` run start to end: Task 1 with that start orientation, then Task 2 straight after (also `▶▶ START → END` in the Task 1 card, or `{"cmd":"task1","action":"start_north_full"}` / `start_west_full`).
- While idle the OLED shows the selected mode in large text and `B0:go B1:next n/14`; while running it shows the active mode and its live status. The list is `BUTTON_MODES` in `main.cpp`.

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
- **Sensor 1 (Left / Ball Detection):** LDR on `GPIO 9` (`ADC1_CH8`), WS2812B LED Data on `GPIO 11`.
- **Sensor 2 (Right / Secondary):** LDR on `GPIO 10` (`ADC1_CH9`), WS2812B LED Data on `GPIO 3` *(Reassigned from GPIO 12 for reliable signal integrity)*.
- Active sequential RGB illumination with ambient dark baseline subtraction and independent dominant color classification ($0=\text{Red}, 1=\text{Green}, 2=\text{Blue}$).

### 4. Audio Feedback
- **Active Buzzer:** `GPIO 38`.

---

## ⚡ Single-Loop Cooperative Executive Architecture

The firmware uses a **deterministic single-loop architecture** (`loop()`) with non-blocking microsecond cooperative scheduling, replacing multi-task FreeRTOS core pinning. This eliminates inter-core mutex lock contention, critical section spinlocks, and mailbox memory copies while dramatically lowering RAM overhead:

1. **500 Hz IMU Acquisition & Kalman Filter ($\Delta t = 2\,000\ \mu\text{s}$):**
   - High-rate query of the Bosch BMI160 IMU on I2C0 configured at **800 Hz internal ODR** (Output Data Rate).
   - High-precision microsecond-based 1-D Kalman filter for continuous yaw heading integration ($\psi$) with zero velocity update (ZUPT) drift cancellation.
2. **50 Hz Servo Motors & Gait Kinematics ($\Delta t = 20\,000\ \mu\text{s}$):**
   - Synchronized with the 50 Hz RC servo PWM period.
   - Dequeues motion commands, executes autonomous maneuver state machines (90° turns, line seek, U-turns, wall follow, obstacle avoidance).
   - Solves 5-bar linkage inverse kinematics and directly commits duty cycles to ESP32-S3 hardware LEDC PWM timers.
3. **30 Hz Line Tracker & Laser ToF Array ($\Delta t = 33\,333\ \mu\text{s}$):**
   - Reads the Yahboom 8-channel ground reflectance tracker over independent I2C Bus 1 (`Wire1` @ 400 kHz).
   - Reads 3× VL53L0X laser distance sensors in continuous mode over I2C Bus 0 (`Wire` @ 400 kHz).
   - Updates optical line error ($\text{error\_mm}$) and wall follow distance buffers with gap rejection.
4. **10 Hz Binary UDP & WebSocket Telemetry ($\Delta t = 100\,000\ \mu\text{s}$):**
   - Streams 73-byte packed binary telemetry packets over UDP (Port 8888) and WebSocket (`/ws`).
   - Handles client auto-registration, WebSocket client table housekeeping, and diagnostic heartbeats.

---

## 🌐 Raw Binary UDP & WebSocket Telemetry

To eliminate JSON serialization bottlenecks and minimize latency, Zeven streams **pure raw binary packets** (not serialized strings) over **UDP Port 8888** and over **WebSocket (`/ws`)**.

### Packed Binary Telemetry Frame (`BinaryTelemetryPacket`, 73 Bytes)
The struct is transmitted directly from ESP32-S3 memory using `__attribute__((packed))` little-endian layout:

| Byte Offset | Type | Field | Scaling / Precision | Description |
|:---:|:---:|:---|:---|:---|
| `0` | `uint8` | `magic` | `0xAA` | Frame sync byte |
| `1` | `uint8` | `type` | `0x01` | Packet type: Real-time Telemetry |
| `2..17` | `int16[8]` | `angles[8]` | $0.1^\circ$ (val / 10.0) | Current joint angles for FL, RL, FR, RR |
| `18..19` | `int16` | `grabDeg` | $0.1^\circ$ (val / 10.0) | Current Gripper servo angle |
| `20` | `uint8` | `grabState` | `0..6` | Gripper state machine ID |
| `21` | `uint8` | `irMask` | Bitmask | Yahboom 8-ch tracking sensors ($S_1..S_8$) |
| `22..23` | `int16` | `line_err` | $0.1\text{ mm}$ (val / 10.0) | Lateral centroid line error ($-35..+35\text{ mm}$) |
| `24` | `uint8` | `junction` | `0..4` | Junction classification (`T`, `LEFT`, `RIGHT`, `LOST`) |
| `25..30` | `uint16[3]` | `tofRawMm[3]` | $1\text{ mm}$ | Uncorrected Front, Left, Right distances |
| `31..36` | `uint16[3]` | `tofLpfMm[3]` | $1\text{ mm}$ | NVS offset-corrected + LPF filtered distances |
| `37..42` | `int16[3]` | `ax, ay, az` | $1\text{ mg}$ | Accelerometer forces ($1000 = 1g$) |
| `43..48` | `int16[3]` | `gx, gy, gz` | $0.1^\circ/\text{s}$ (val / 10.0) | Gyroscope angular rates |
| `49..50` | `int16` | `pitch_deg` | $1^\circ$ | Estimated body pitch angle ($-180..+180^\circ$) |
| `51..52` | `int16` | `roll_deg` | $1^\circ$ | Estimated body roll angle ($-180..+180^\circ$) |
| `53..54` | `int16` | `yaw_deg` | $0.1^\circ$ (val / 10.0) | Gyro yaw heading, wrapped to $-180..+180^\circ$ |
| `55` | `uint8` | `colorId` | `0..2` | Sensor 1 color ($0=\text{Red}, 1=\text{Green}, 2=\text{Blue}$) |
| `56..61` | `uint16[3]` | `colorRgb[3]` | Delta ADC | Sensor 1 reflected optical intensities ($R, G, B$) |
| `62` | `uint8` | `color2Id` | `0..2` | Sensor 2 color ($0=\text{Red}, 1=\text{Green}, 2=\text{Blue}$) |
| `63..68` | `uint16[3]` | `color2Rgb[3]` | Delta ADC | Sensor 2 reflected optical intensities ($R, G, B$) |
| `69` | `uint8` | `ctrlMode` | `0..6` | Active control mode enum |
| `70` | `uint8` | `wallSource` | `0..4` | Wall-follow source (`NONE`, `LEFT`, `RIGHT`, `DUAL`, `IMU`) |
| `71..72` | `int16` | `wallErr` | $0.1\text{ mm}$ or $0.1^\circ$ | Wall-follow error (mm for ToF sources, deg for IMU hold) |

Telemetry is broadcast by default. To receive it as unicast, send the ASCII payload `PING` to UDP port 8888 (the companion script does this when given the robot IP); other packets on that port are ignored.

A companion Python receiver script is provided at `ESP32/test_udp_telemetry.py`:
```bash
python ESP32/test_udp_telemetry.py 192.168.4.1 8888
```

---

## 🔌 HTTP/REST API & Calibration Parameters

While high-speed telemetry is broadcast over raw binary UDP, all robot calibration parameters, tuning thresholds, and autonomous maneuvers are managed via a full **HTTP/REST API** and synchronized over **WebSocket**:

| Endpoint | Method | Payload / Response | Description |
|:---|:---:|:---|:---|
| `/api/settings` | `GET` | JSON (All settings) | Fetches complete NVS calibration snapshot |
| `/api/settings` | `POST` | `{"gait":{...}, "line":{...}, ...}` | Atomically updates & saves all settings |
| `/api/settings/gait` | `POST` | `{"ground":100, "lift":30, "stride":75}` | Calibrates ground height, lift apex, and stride |
| `/api/settings/line` | `POST` | `{"kp":..., "ki":..., "kd":..., "junction_forward_mm":35}` | Tunes line PID & forward junction distance |
| `/api/settings/wall` | `POST` | `{"kp":..., "ki":..., "kd":..., "wall_size":240, "min_dist":40, "max_dist":220}` | Tunes wall PID, wall size (one-wall target = half), and valid distance bounds |
| `/api/wall_follow` | `POST` | `{"mode": "auto" / "left" / "right"}` | Starts wall following mode with gap rejection & IMU hold |
| `/api/settings/tof` | `POST` | `{"front_offset":0, "left_offset":0, ...}` | Calibrates ToF physical mounting offsets & LPF |
| `/api/settings/gripper` | `POST` | `{"home":75, "grab":20, "release":140}` | Configures ball gripper mechanism angles |
| `/api/settings/task` | `POST` | `{"t1_reverse_cm":10, "t2_min_gap_cm":15, "t2_back_trim_cm":0, "t3_color_fwd_cm":10, "t3_place_back_cm":10, "t3_box":0}` | Task constants (Task 1 reverse after the ball 0–100 cm; Task 2 minimum opening 1–100 cm and turn-point correction −20..+20 cm) |
| `/api/settings/trims` | `POST` | `{"trims":[...], "save":true}` | Calibrates 8-channel servo zero offsets |
| `/api/settings/save` | `POST` | None | Commits all runtime configurations to NVS Flash |
| `/api/settings/reload` | `POST` | None | Reloads settings from NVS Flash |
| `/api/settings/reset` | `POST` | None | Resets all settings to factory defaults |
| `/api/turn/left` | `POST` | None | Standalone $90^\circ$ Left Turn (IMU Kalman) |
| `/api/turn/right` | `POST` | None | Standalone $90^\circ$ Right Turn (IMU Kalman) |
| `/api/turn/left_line` | `POST` | None | Turn Left Line ($d_{\text{NVS}} \rightarrow 60^\circ \rightarrow$ center line) |
| `/api/turn/right_line` | `POST` | None | Turn Right Line ($d_{\text{NVS}} \rightarrow 60^\circ \rightarrow$ center line) |
| `/api/turn/uturn` | `POST` | None | Standalone $180^\circ$ U-Turn (IMU Kalman) |
| `/api/turn/uturn_line` | `POST` | None | U-Turn Line ($120^\circ \text{ IMU} \rightarrow$ center line) |
| `/api/line_follow` | `POST` | `{"enable_90": true/false}` | Toggles line follow with/without $90^\circ$ turns |
| `/api/stop` | `POST` | None | Emergency stops motion, halts maneuvers, and stands neutral |
| `/api/imu/calibrate` | `POST` | None | Calibrates zero-rate gyro bias & standing attitude reference |
| `/api/sensors` | `GET` | JSON snapshot | Queries instantaneous sensor readings & Kalman yaw |

---

## 💻 Web Dashboard Interface

The embedded dashboard is compressed with Gzip (`web_ui_gz.h`) and served from flash storage:

- **Complete Sensor Telemetry Center:** Real-time 8-channel IR bar with centroid needle, 3-channel ToF distance meters (raw + filtered), BMI160 attitude with Kalman yaw heading, active RGB optical preview, and gripper status.
- **Dedicated Autonomous Line Following Controller:** Separate panel with sub-mode selectors (Smooth PID vs. 90° Junctions), dedicated Run Switch (OFF/ON) with glowing live state, Start Line Follow button, and dedicated Stop button.
- **Dedicated Autonomous Wall Following Controller:** Separate panel with sub-mode selectors (Wall Auto with gap rejection, Left Wall, Right Wall), dedicated Run Switch (OFF/ON), Start Wall Follow button, and dedicated Stop button.
- **Immediate Motion Stop Integration:** The robot moves only when the respective mode switch is engaged (or Start button clicked); pressing any Stop button (`⏹ STOP`, `🚨 EMERGENCY STOP`, D-pad Stop, or Spacebar) immediately halts robot motion and flips the switches back to standby.
- **Directional D-Pad & Precision Turn Console:** Manual stepping controls, standalone $90^\circ$ turns, line turns, $180^\circ$ U-turn, and $120^\circ$ U-turn line triggers.
- **Interactive NVS Calibration Hub:** Live sliders for gait kinematics, line PID, wall PID, ToF offsets, gripper angles, and servo angular trims ($\pm 15^\circ$) with instant visual feedback and Flash persistence.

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
