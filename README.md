# 🤖 Zeven — Five-Bar-Linkage Legged Robot (EN2533)

> An autonomous quadruped whose four legs are **five-bar linkages**, built on a custom ESP32-S3 board I designed, developed in Gazebo simulation and tuned live over Wi-Fi. **1st Place, EN2533 Robot Design & Competition — the only team to complete the full task.**

![Role](https://img.shields.io/badge/Role-PCB_Design_%7C_Firmware_%7C_Hand--Soldered_Assembly-8A2BE2)

![Award](https://img.shields.io/badge/🥇_1st_Place-EN2533_Robot_Design_%26_Competition-gold) ![Team](https://img.shields.io/badge/Team-ZEVEN-orange) ![University](https://img.shields.io/badge/University-Moratuwa-8A1538)

![ESP32-S3](https://img.shields.io/badge/ESP32--S3--WROOM--1-blue) ![FreeRTOS](https://img.shields.io/badge/FreeRTOS_Dual--Core-blue) ![5-bar linkage](https://img.shields.io/badge/5--Bar_Linkage_Legs-blue) ![Gazebo](https://img.shields.io/badge/Gazebo_Sim-blue) ![Altium](https://img.shields.io/badge/Altium_Designer-blue) ![WebSocket telemetry](https://img.shields.io/badge/Binary_WebSocket_Telemetry-blue)

![Zeven custom ESP32-S3 control board — 3D render](images/pcb_3d_render.png)

> **Team naming:** built by Team **ZEVEN** (the board is stamped "Designed by Zeven"). The same team also won **SLRC 2025** with a separate wheeled robot — two different robots, same team.

> 🔧 **For the deep technical write-up** (system architecture, kinematics math, pin mapping, FreeRTOS task design, telemetry protocol, build/flash instructions) see **[TECHNICAL.md](TECHNICAL.md)**.

---

## Overview

Zeven is a four-legged robot whose legs are **five-bar planar linkages** driven by servos, with extra servos for a gripper. It runs on a custom **ESP32-S3** control board I designed, senses the world with time-of-flight, colour, IR and IMU inputs, and was developed in **Gazebo** simulation before the hardware was built. It completed the entire EN2533 task set and won **1st place** — the only team to finish.

My contribution: I **designed the PCB (Altium), wrote firmware, and hand-soldered the board**.

## The challenge

EN2533 required an autonomous legged robot to complete a demanding multi-skill course:

- line following and wall following,
- ping-pong ball **pick-and-place**,
- **dual-colour detection**, and
- object pushing.

**Zeven was the only team to complete the full task.**

## Hardware — custom board "Designed by Zeven"

Designed in Altium around an **ESP32-S3-WROOM-1**:

- **Legs & manipulator** — servo channels for all four legs (FR / FL / BR / BL) plus gripper servos, each individually **fused**.
- **Sensing** — two **VL53L4CD** time-of-flight sensors (left/right) for walls and distance, a **dual colour sensor + IR panel** (LED/LDR pairs) for line following and colour detection, and a **BMI160 IMU** for orientation, split across **two isolated I²C buses**.
- **Power & I/O** — 6 V servo rail with separate **AMS1117-3.3 / -5.0** logic rails, buzzer, status LED, user buttons, USB-C and a programming header.

| 3D render | PCB layout |
|---|---|
| ![PCB 3D render](images/pcb_3d_render.png) | ![PCB copper layout](images/pcb_layout.png) |

Full schematic and PCB: [`hardware/Zeven_schematic_and_pcb.pdf`](hardware/Zeven_schematic_and_pcb.pdf).

## Firmware & control

- **Five-bar inverse kinematics** for leg foot-trajectory control, driving servos via ESP32-S3 **LEDC hardware PWM**.
- **Dual-core FreeRTOS** design — real-time kinematics/sensing on one core, networking and telemetry on the other.
- **Closed-loop PID line tracking** and gait generation for walking, line following and wall following.
- **Gazebo simulation first** — gait and behaviours were developed and debugged in sim before committing to hardware, making bring-up far smoother.
- **Live wireless tuning** — an embedded real-time **web dashboard** over the ESP32's Wi-Fi, fed by a **binary WebSocket telemetry protocol**, let me calibrate and monitor the robot without tethering or re-flashing. A **reinforcement-learning tuner** searched leg/PID parameters in simulation.

## 🏆 Recognition

- 🥇 **1st Place — EN2533 Robot Design & Competition**, University of Moratuwa.
- **The only team to complete the full task.**

## What I learned

- **Simulate before you solder.** Developing gait in Gazebo caught control issues early and de-risked the physical build.
- **Wireless tuning is a force multiplier.** Live calibration over Wi-Fi turned a slow flash-test loop into real-time adjustment during competition prep.
- **Owning the whole stack** (board → firmware → assembly) meant I could fix problems wherever they actually were.

## 📂 Repository contents

- [`ESP32/`](ESP32) — the robot firmware (PlatformIO): kinematics, sensors, servo control, the web UI and telemetry
- [`Simulation/`](Simulation) — Gazebo world, five-bar IK, gait and line-sensor models, and the RL PID tuner
- [`hardware/`](hardware) — schematic & PCB document for the custom board
- [`images/`](images) — board renders and layout
- [`TECHNICAL.md`](TECHNICAL.md) — full engineering documentation
