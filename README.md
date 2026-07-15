# Single-Axis Tilt-Rotor Drone — Mechatronic Design

MSc Thesis project — **Mechatronics Engineering, University of Southern Denmark (SDU), Sønderborg**
Author: **Marios Georgios Bailos** · Supervisor: Jerome Jouffroy · June 2026

<p align="center">
  <img src="media/tilt_rotor_animation.gif" width="700" alt="Tilt-rotor trajectory simulation"/>
</p>

## Overview

This repository contains the simulation, analysis, and documentation for the mechatronic design of a **dual single-axis tilt-rotor quadcopter** — a novel airframe in which all four rotors tilt simultaneously about a single pitch-plane axis via two servos actuating the front and rear arm pairs.

The tilt mechanism decouples vehicle attitude from thrust direction, allowing the body to hold a favourable aerodynamic angle during horizontal flight. The project covers the full design pipeline:

1. **Conceptual design & mathematical modelling** — rigid-body dynamics with tilt-augmented control allocation (M4), based on Quan Quan, *Introduction to Multicopter Design and Control*, Ch. 11.
2. **CFD analysis** — steady-state sweep over tilt angles (20–60°) and angles of attack (0–40°) to identify the aerodynamic operating point and extract drag/lift coefficients.
3. **Simulation** — cascade P+PI position / Euler PI attitude control in MATLAB, flying a full takeoff → tilt transition → waypoint rectangle → hover mission.
4. **Hardware integration** — Pixhawk 4 flight controller + Raspberry Pi Zero 2W companion computer, with a MAVSDK-Python bridge feeding OptiTrack motion-capture pose into the PX4 EKF over MAVLink.
5. **Experimental validation** — indoor hover flights in an OptiTrack lab, with flight-log analysis validating the CFD-based power/endurance model.

## Repository structure

```
├── simulation/
│   └── tilt_rotor_trajectory_control.m   # 6-DOF sim: cascade control, tilt transition, 3D animation
├── cfd-optimal-pitch/
│   └── optimal_pitch_with_experiment.m   # CFD-based optimal pitch model + experimental validation
├── flight-log-analysis/
│   └── ulg_flight_review.m               # PX4 ULog → Flight-Review-style plots (attitude, altitude, actuators…)
├── thesis/
│   └── MSc_Thesis_Tilt_Rotor_Drone.pdf   # Full thesis (153 pages)
└── media/
    └── tilt_rotor_animation.gif          # Simulation animation
```

## The scripts

### `simulation/tilt_rotor_trajectory_control.m`
Standalone 6-DOF MATLAB simulation of the tilt-rotor quadcopter. Implements:
- Cascade **P + PI position** and **Euler-angle PI attitude** control with tilt-rotor **M4 control allocation**
- First-order motor dynamics and a torque/rate-limited servo model (KST MS-320)
- Mission profile: takeoff to 2 m → hover → tilt transition 0→20° → 5 m × 3 m rectangle → final hover
- Outputs: 12-state plots, 3D trajectory, servo effort, motor throttle, and the animated GIF above

Runs out of the box — no data files needed.

### `cfd-optimal-pitch/optimal_pitch_with_experiment.m`
Combines the CFD-derived aerodynamic coefficients with real flight data to find the power-optimal pitch/tilt operating point. Includes differential tilt configurations (e.g. front 20° / rear 10°) and head-to-head power, endurance, and thrust comparisons.
> ⚠️ Requires `flight_data.mat` (or the `export_ulg_data.py` helper + raw `.ulg` logs) — not included in this repo due to size. Contact the author for the flight data.

### `flight-log-analysis/ulg_flight_review.m`
General-purpose PX4 ULog viewer that mirrors the key panels of [logs.px4.io](https://logs.px4.io) locally in MATLAB: attitude vs. setpoints, altitude & climb rate, velocity, actuator controls, and more. Works with any `.ulg` file.

**Requirements:** MATLAB R2021b+ and Python 3 with [`pyulog`](https://github.com/PX4/pyulog) (`pip install pyulog`).

## Hardware platform

| Component | Part |
|---|---|
| Flight controller | Pixhawk 4 (PX4 firmware) |
| Companion computer | Raspberry Pi Zero 2W (MAVSDK-Python) |
| Tilt actuation | 2 × KST MS-320 servos |
| Localisation | OptiTrack motion capture → PX4 EKF via MAVLink |
| Propulsion | 4 × BLDC motors, 5.5″ × 5″ two-blade props |

## Thesis

The full thesis — *Contributions to the Mechatronic Design of a Single-Axis Tilt-Rotor Drone* — is in [`thesis/`](thesis/). It documents the complete design workflow: conceptual design, modelling, CFD, simulation, hardware integration, and experimental validation.

## Citation

```bibtex
@mastersthesis{bailos2026tiltrotor,
  author  = {Bailos, Marios Georgios},
  title   = {Contributions to the Mechatronic Design of a Single-Axis Tilt-Rotor Drone},
  school  = {University of Southern Denmark},
  year    = {2026},
  type    = {MSc Thesis, Mechatronics Engineering}
}
```

## License

Code is released under the [MIT License](LICENSE). The thesis PDF is © 2026 Marios Georgios Bailos — all rights reserved; shared here for reference.
