# Furuta Pendulum — LQR Swing-Up & Balance

Classical control for a Furuta (rotary inverted) pendulum: **energy-shaping
swing-up** + **LQR balance with Kalman observer**, following Ben Katz's approach
adapted to a velocity-source motor.

## Hardware

- **Motor:** Nidec 24H404H160 BLDC, integrated driver, PWM speed control only.
  24 V, 25 W, 38 mN-m rated torque, ~6000 rpm no-load.
- **Pendulum sensor:** AS5600 magnetic encoder, 12-bit (4096 CPR). theta = 0 is upright.
- **Arm encoder:** 100 lines/rev quadrature (200 CPR).
- **Controller:** ESP32 over USB serial @ 921600 baud.
- **Arm travel:** Cable-wrap limited (~180 deg each way).

## Architecture

The motor accepts a **speed command** (not torque), so the plant model collapses
to a single pendulum-on-an-accelerating-base equation:

    theta_ddot = alpha * sin(theta) - beta * cos(theta) * a

where `a = phi_ddot` is the commanded arm angular acceleration. The LQR is
designed on this velocity-source linearization, and its output `a` is integrated
to an arm speed setpoint for the motor.

## File Overview

### Core control (pure Python, no hardware needed)

| File | Purpose |
|---|---|
| `plant.py` | Physics model, linearization about upright, discretization |
| `balance.py` | LQR gain design (discrete ARE) + Kalman observer for theta_dot |
| `swingup.py` | Energy-shaping swing-up (Astrom energy pump, velocity-source form) |
| `run.py` | State machine: swing-up -> handoff -> balance, with sim validation |
| `sim.py` | Minimal RK4 simulator + actuator model (deadzone, speed floor) |
| `config.py` | Runtime constants, serial port, calibration file I/O |

### Hardware interface

| File | Purpose |
|---|---|
| `hw_env.py` | Run the full swing-up/balance on hardware (ESP32 serial loop) |
| `balance_chip.py` | Monitor/tune the on-chip LQR balance (control runs in firmware) |
| `calibrate.py` | Measure motor V_MAX and U_MIN (speed-command scale) |
| `sign_check.py` | Verify arm->pendulum coupling sign matches the model |
| `check_rate.py` | Measure ESP32 obs streaming rate and jitter |

### Firmware

| File | Purpose |
|---|---|
| `firmware/nidec_velocity/nidec_velocity.ino` | ESP32 firmware: velocity control, on-chip LQR balance, motor characterization |

## Quick Start

### 1. Sim validation (no hardware)

```bash
# Check the plant model and controllability
python plant.py

# Design the LQR and test catch from various tilts
python balance.py

# Test energy-shaping swing-up in sim
python swingup.py

# Full swing-up -> balance state machine (ideal + real actuator)
python run.py
```

### 2. Hardware bring-up

```bash
# Flash firmware/nidec_velocity/nidec_velocity.ino to the ESP32

# Measure serial rate (read-only, safe)
python check_rate.py

# Verify coupling sign (gentle arm pulse)
python sign_check.py

# Calibrate motor speed scale (moves the arm)
python calibrate.py

# Run swing-up + balance on hardware
python hw_env.py --mode full

# Or: on-chip balance (control in firmware, monitor from PC)
python balance_chip.py
```

## Dependencies

```
numpy
scipy
pyserial
```

## References

- Ben Katz: [github.com/bgkatz/Furuta-Pendulum](https://github.com/bgkatz/Furuta-Pendulum)
- Build log: [build-its-inprogress.blogspot.com](https://build-its-inprogress.blogspot.com/2019/12/furuta-pendulums-building-some-more.html)
