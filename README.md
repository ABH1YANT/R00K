# R00K

A tethered structural inspection quadcopter designed for infrastructure inspection.

The system consists of three major components:

- **Firmware** — Bare-metal STM32 flight controller with onboard failsafes.
- **Ground Station** — Python application for RS-485 control, telemetry, and live video.
- **ML Pipeline** — Offline defect detection using YOLOv8 on recorded inspection footage.

## Repository Structure

```text
R00K/
│
├── docs/
│   ├── architecture/
│   ├── datasheets/
│   ├── images/
│   └── reports/
│
├── firmware/
│   ├── Core/
│   ├── Drivers/
│   └── Debug/                  # gitignored
│
├── ground_station/
│   ├── src/
│   ├── assets/
│   ├── logs/                   # gitignored
│   └── tests/
│
├── hardware/
│   ├── bom/
│   ├── cad/
│   ├── pcb/
│   ├── schematics/
│   └── wiring/
│
├── ml/
│   ├── src/
│   ├── data/
│   │   ├── raw/                # gitignored
│   │   ├── extracted/
│   │   ├── filtered/
│   │   ├── annotated/
│   │   └── datasets/
│   │
│   ├── models/
│   │   ├── checkpoints/        # gitignored
│   │   └── weights/            # gitignored
│   │
│   ├── reports/
│   └── tests/
│
├── scripts/
├── tools/
│
├── .gitignore
├── LICENSE
└── README.md
```

## Features

- STM32F446RE flight controller
- 400 Hz control loop
- MPU6050 attitude estimation
- Cascaded PID control
- RS-485 telemetry & command link
- Live analog video downlink
- Offline structural defect detection
- Automatic low-battery emergency descent

## Status

🚧 Under active development.