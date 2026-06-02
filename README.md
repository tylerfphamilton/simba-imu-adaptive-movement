# SIMBA: IMU Adaptive Correctional Movement

**Cal Poly San Luis Obispo — Computer Engineering Capstone 2026**

## Overview

SIMBA is a six-wheeled Mars rover prototype that uses an Error State Kalman Filter (ESKF) fused with wheel encoder data to provide real-time attitude estimation and autonomous heading correction. The system is designed to operate in GPS-denied, magnetically unreliable environments — the exact conditions present on Mars.

The rover runs on a **Kria KR260 FPGA** platform. A **BMI270 6-axis IMU** (accelerometer + gyroscope) communicates with the FPGA over I2C via a custom AXI IIC soft IP implementation. The Linux `xiic-i2c` driver is bypassed entirely in favor of direct `/dev/mem` register access for reliability.

---

## Problem Statement

Rovers on Mars face navigational challenges that make traditional odometry unreliable:
- GPS is unavailable
- Mars has no global magnetic field — magnetometers provide no useful heading reference
- Communication delays with Earth make real-time human correction impossible
- Wheel slip on loose terrain causes encoder-based odometry to accumulate error over time

SIMBA addresses these challenges by integrating IMU-based attitude estimation with wheel encoder cross-checking to detect and correct heading drift, terrain events, stall conditions, and unintended motion in real time.

---

## Hardware

| Component | Details |
|---|---|
| FPGA Board | Kria KR260 |
| IMU | SparkFun BMI270 6-axis breakout (I2C address 0x68) |
| I2C Routing | AXI IIC soft IP at 0x800E0000, RPi header pins 3/5 (SDA/SCL) through PL fabric |
| WiFi | USB WiFi adapter for wireless SSH access |

### Why a 6-Axis IMU

The BMI270 provides accelerometer and gyroscope data only — no magnetometer. This is the correct hardware choice for Mars operations because Mars has no global magnetic field, making magnetometer-based heading unreliable. Relative yaw from the gyroscope is sufficient for short-distance straight-line driving and heading correction.

---

## Software Architecture

main.c
↓
imu_correction.c        ← terrain detection, heading correction, stall detection
↓
kalman_wrapper.cpp      ← C wrapper around the C++ ESKF library
↓
eskf/ESKF.h             ← Error State Kalman Filter (C++ template)
↓
bmi270_port.c           ← hardware interface, AXI IIC register access
↓
bosch/                  ← Bosch BMI270 driver

---

## ESKF Pipeline

The Error State Kalman Filter fuses accelerometer and gyroscope data to produce attitude estimates:

1. **Predict step** — propagates state forward in time using gyroscope integration
2. **Correct step** — uses accelerometer gravity reference to anchor roll and pitch
3. **Reset step** — folds accumulated error back into the reference quaternion

Output: roll, pitch, yaw (radians), and bias-corrected gyro Z rate (dps)

---

## IMU Correction Algorithm

`imu_correction.c` implements four functions called every loop iteration:

### Terrain Detection
| Tilt Level | Response |
|---|---|
| NONE (0-10°) | Full speed, heading correction active |
| LOW (10-20°) | Heading correction disabled — yaw estimate unreliable on slopes |
| MODERATE (20-35°) | Speed reduced via linear interpolation |
| HIGH (35°+) | Emergency stop, fault flag set |

### Heading Correction
PID-equivalent correction applied to rover heading:

correction = (yaw_error × YAW_WEIGHT) + (gyro_z_rate × RATE_WEIGHT) + (integral × INTEGRAL_WEIGHT)

Dynamic max correction scales with error magnitude — small drift gets small authority, large disturbance gets more. Two-zone response: small errors get differential speed correction, large errors get asymmetric speed to curve back toward heading.

### Stall and Motion Detection
Cross-checks wheel encoder delta against accelerometer magnitude:
- **Stall**: wheels spinning but mag_accel < 1.08g → brief reverse burst then stop
- **Unintended motion**: wheels stopped but mag_accel > 1.18g → braking in opposite direction

---

## Repository Structure

```
simba-imu-adaptive-movement/
├── README.md
├── rover/
│   ├── main.c                  ← application entry point, initialization, main loop
│   ├── imu_correction.c        ← terrain detection, heading correction, stall detection
│   ├── imu_correction.h        ← public interface for imu_correction.c
│   ├── kalman_wrapper.cpp      ← C-compatible wrapper around ESKF C++ library
│   ├── kalman_wrapper.h        ← C header for kalman_wrapper.cpp
│   ├── bmi270_port.c           ← BMI270 hardware interface, AXI IIC MMIO access
│   ├── bmi270_port.h           ← header for bmi270_port.c
│   └── Makefile                ← mixed C/C++ build for Kria KR260
├── eskf/
│   ├── ESKF.h                  ← Error State Kalman Filter C++ template library
│   ├── ESKF.cpp
│   ├── Quaternion.h            ← quaternion math utilities
│   └── utilities.h             ← shared type definitions
└── bosch/
    ├── bmi2.c                  ← Bosch BMI2 sensor driver
    ├── bmi2.h
    ├── bmi270.c                ← Bosch BMI270 specific driver
    ├── bmi270.h
    └── bmi2_defs.h             ← BMI270 type definitions and register map
```
---

## Build

cd rover
make
sudo ./main

### Boot Sequence (required every session)
sudo xmutil unloadapp
sudo xmutil loadapp simba-iic

The bitstream must be loaded before running the binary — the AXI IIC soft IP is instantiated in the FPGA fabric and is required for I2C communication with the BMI270.

---

## Key Implementation Notes

- **Direct /dev/mem access**: the Linux `xiic-i2c` driver held SCL low after failed I2C scans making the bus unusable. All I2C communication uses direct MMIO register access via `/dev/mem` instead.
- **az negation**: the BMI270 is mounted in a non-standard orientation — `az` is negated before passing to the Kalman filter to correct the upside-down attitude initialization.
- **Front left wheel excluded**: hardware failure on the front left wheel motor prevented it from receiving drive commands. It is excluded from all encoder calculations — avg_wheel_delta is computed across 5 wheels instead of 6.
- **Gyro Z bias calibration**: 100-sample average of gyro Z while stationary is subtracted from every subsequent reading to remove constant hardware offset.
- **Roll/pitch baseline offsets**: the robotic arm creates ~3 degree right roll when mounted. Baseline offsets are captured at startup and subtracted from every attitude reading so terrain thresholds are relative to the loaded resting position.

---

## Future Work

- Fix steering calibration to enable full point turns and terrain traversal
- Add visual odometry camera for absolute position estimation and cross-track error correction
- Expand ESKF state vector to include position and velocity for full navigation state
- Add navigation.c layer for waypoint following with dynamic heading updates
- Reduce loop rate from 100ms to 20-50ms for more responsive disturbance rejection
- Test and retune all thresholds on Mars analog terrain (loose sand, rocks, slopes)

---

## Team

Cal Poly San Luis Obispo — Computer Engineering Capstone 2026

| Name | Responsibility |
|---|---|
| Tyler Hamilton | Firmware, FPGA bring-up, IMU integration, ESKF, correction algorithm |
| [Teammate] | [Responsibility] |
| [Teammate] | [Responsibility] |

---

## Acknowledgements

- Bosch BMI270 sensor driver — BSD License
- ESKF library — add license and attribution here
