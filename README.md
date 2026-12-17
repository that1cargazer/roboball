# Orbis Rover

**Self-stabilizing 220 mm spherical robot platform — parametric CAD, 3D-printable shell & coaxial reaction-wheel chassis, and ESP32 drive/stabilization firmware.**

Orbis Rover combines an interlocking 3D-printable spherical enclosure, a monolithic internal chassis housing dual coaxial brushless reaction wheels for active Z-axis yaw stabilization, voltage-clamped differential internal drive, and a modular ESP32 control stack.

---

## System Overview

```mermaid
flowchart LR
  subgraph Mechanics["Parametric CAD & 3D Printing (cad/)"]
    Scripts["Python manifold3d / OpenSCAD"] --> STLs["Watertight STL Artifacts<br/>Shell · Monolithic Chassis · Flywheel · Couplers"]
  end

  subgraph Control["ESP32 Firmware (firmware/)"]
    IMU["6-Axis IMU (I2C)"] --> PID["Z-Axis Gyro Rate PID<br/>& 50 Hz Odometry"]
    WS["WebSocket / HTTP<br/>(20 Hz Telemetry · 2s Watchdog)"] --> PID
    PID --> ESC["Dual BLHeli_S 20A ESCs<br/>(3D Bi-Directional Coaxial Flywheels)"]
    PID --> Driver["TB6612FNG Dual H-Bridge<br/>(20 kHz PWM + Quadrature Encoders)"]
  end
```

---

## Repository Structure

```text
orbis-rover/
├── cad/
│   ├── requirements.txt                # manifold3d, trimesh, numpy, scipy
│   ├── scripts/
│   │   ├── build_all.py                # Regenerate all parametric STLs
│   │   ├── build_monolithic_chassis.py # Coaxial reaction-wheel tower + lower ballast tray
│   │   ├── build_flywheel_frame.py     # Alternative side-bed dual motor frame
│   │   ├── generate_flywheel.py        # 65 mm perimeter-weighted M5 hex-nut flywheel
│   │   └── generate_drive_coupler.py   # Curved-base 4 mm D-shaft hub coupler
│   ├── openscad/
│   │   └── drive_wheel_coupler.scad    # OpenSCAD parametric wheel coupler source
│   └── stl/
│       ├── chassis/                    # Base frame, monolithic chassis, side-bed mount, pendulum
│       ├── drivetrain/                 # 65 mm flywheel & D-shaft drive wheel couplers
│       └── shell/                      # Full top/bottom hemispheres & 8-piece print quadrants
├── firmware/
│   ├── reaction_wheel/
│   │   └── OrbisReactionDriver.hpp     # ESP32 coaxial ESC, 50%-clamped TT drive & Z-rate PID
│   └── drive_hal/                      # Waveshare ESP32 HAL, Motor, Encoder, Drive, PID, MotionEngine
└── docs/
    ├── HARDWARE_REFERENCE.md           # Inventory, toolchain versions, timing & power fallback
    ├── PINOUT.md                       # Complete ESP32 GPIO, LEDC & I2C pin maps
    ├── MOTOR_AND_ENCODER_SPEC.md       # 20 kHz H-bridge truth table, PCNT math & odometry
    ├── COMMUNICATION_PROTOCOL.md       # Port 80/81 JSON command, telemetry & watchdog spec
    └── datasheets/
        └── General_Driver_for_Robots.pdf
```

---

## 3D-Printable Parts (`cad/stl/`)

| Subassembly | File | Engineering Notes |
| :--- | :--- | :--- |
| **Outer Shell (Full)** | `shell/hemisphere_top.stl`, `hemisphere_bottom.stl` | 220 mm ID interlocking spherical shell halves |
| **Outer Shell (Split)** | `shell/quadrants/top_q1..q4.stl`, `bottom_q1..q4.stl` | 8-piece quadrant split for smaller FDM print beds |
| **Monolithic Chassis** | `chassis/chassis_monolithic.stl` | Coaxial dual reaction-wheel arch (`Z = 43 / 61 mm`) + lower 3S LiPo ballast tray (`81 × 68 × 18 mm`) |
| **Alt. Flywheel Frame** | `chassis/chassis_flywheel_mount.stl` | Side-by-side motor mounting beds (`X = ±48 mm`) with 12 mm M2 bolt pattern |
| **Base Frame & Pendulum** | `chassis/base_chassis_frame.stl`, `internal_pendulum_v3.stl` | Structural base geometry and v3 internal pendulum |
| **Reaction Flywheel** | `drivetrain/flywheel_65mm_m5.stl` | 65 mm OD, 12 × perimeter M5 hex nut ballast pockets, 9 mm M2 rotor hub (Emax ECOII 2004) |
| **Drive Wheel Couplers** | `drivetrain/drive_coupler_centered.stl` (+ CAD-origin & bore-revised variants) | 4.0 mm D-shaft bore, captive M3 hex nut pocket, `R = 100 mm` curved mounting base |

---

## Regenerating Parametric CAD

All geometry generators use deterministic boolean solids via `manifold3d` and verify watertightness and radial shell clearance (`≤ 110 mm`):

```bash
python -m venv .venv
# Windows PowerShell: .\.venv\Scripts\Activate.ps1
# macOS / Linux:      source .venv/bin/activate

pip install -r cad/requirements.txt
python cad/scripts/build_all.py
```

---

## Firmware & Hardware Documentation

- **[Hardware Reference](docs/HARDWARE_REFERENCE.md)** — Board inventory, ESP32 core 2.x library versions, boot calibration, and battery estimation.
- **[Pinout Map](docs/PINOUT.md)** — Verified GPIO, LEDC channel, PCNT encoder, and I2C wiring tables for both drive and reaction-wheel builds.
- **[Motor & Encoder Spec](docs/MOTOR_AND_ENCODER_SPEC.md)** — 20 kHz PWM stage, 1,980 counts/rev quadrature odometry, throttle ramp, and heading hold.
- **[Communication Protocol](docs/COMMUNICATION_PROTOCOL.md)** — WebSocket JSON teleoperation commands, 20 Hz telemetry schema, and 2 s failsafe watchdog.

---

## License

Released under the [MIT License](LICENSE) — © 2026 [Sanju (@that1cargazer)](https://github.com/that1cargazer).
