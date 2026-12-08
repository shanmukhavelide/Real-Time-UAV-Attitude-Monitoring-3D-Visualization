# Real-Time UAV Attitude Monitoring & 3D Visualization

## Abstract

This project presents the end-to-end design, implementation, and validation of an embedded real-time attitude determination and 3D visualization system for a quadcopter UAV. The work bridges fundamental hardware engineering with inertial sensor fusion and wireless telemetry to create a low-cost, accessible platform for analyzing aircraft orientation dynamics.

The aerial platform is built on an F450 quadcopter frame powered by four A2212 1000KV brushless DC (BLDC) motors, 30A Electronic Speed Controllers (ESCs), 1045 propellers, and an 11.1V 3300mAh Li-Po battery, delivering a thrust-to-weight ratio exceeding 2:1. Manual flight control is handled via a FlySky FS-iA6 6-channel radio system. Initially, basic flight stabilization and sensor interfacing were prototyped from scratch using a custom ESP32 microcontroller paired with an IMU over I2C, validating structural assembly, propulsion efficiency, and gyroscope offset calibration through stable hover and flight tests. To ensure reliable flight dynamics during advanced attitude visualization, primary flight stabilization was subsequently assigned to a dedicated KK2.1.5 flight controller, allowing an independent onboard ESP32 and 6-axis/9-axis IMU (MPU6050/MPU9250) unit to focus exclusively on high-rate orientation estimation and telemetry.

To overcome gyroscope drift and motor-induced accelerometer vibration noise, the ESP32 firmware performs startup calibration, digital low-pass filtering, and sensor fusion using a Complementary Filter to compute accurate, drift-compensated roll and pitch angles. The processed orientation data is transmitted wirelessly over Wi-Fi via UDP packets at rates up to ~100 Hz to a ground-station PC running MATLAB. A custom MATLAB simulation continuously decodes the UDP stream and drives a synchronized 3D virtual model ("Digital Twin") of the quadcopter in real time with minimal latency. Flight tests lasting up to 6 minutes confirmed stable hovering, responsive maneuvering, and precise real-time 3D attitude tracking, demonstrating an effective, modular framework for UAV telemetry and flight-dynamics visualization.

---

## Hardware Architecture

| Subsystem | Component / Specification |
| :--- | :--- |
| **Airframe** | F450 Quadcopter Frame |
| **Propulsion** | 4× A2212 1000KV BLDC Motors, 4× 30A ESCs, 4× 1045 (10×4.5) Propellers |
| **Power** | 11.1V 3300mAh 3S Li-Po Battery |
| **RC Link** | FlySky FS-iA6 6-Channel Transmitter & Receiver |
| **Flight Controller** | KK2.1.5 (stabilized flight) / Custom ESP32 Prototype |
| **Telemetry & Sensing** | ESP32 WROOM + MPU6050 / MPU9250 IMU (I2C) |

---

## Repository Structure

```text
.
├── .gitignore
├── README.md
├── firmware/
│   ├── Drone_Flight/
│   │   └── Drone_Flight.ino          # ESP32 flight controller with Kalman filter & PID control
│   ├── PID_Tune/
│   │   └── PID_Tune.ino              # Streamlined ESP32 PID tuning firmware
│   ├── PID_Tune_Full/
│   │   └── PID_Tune_Full.ino         # Full ESP32 flight + web-based PID tuning sketch
│   └── UDP_ESP/
│       └── UDP_ESP.ino               # ESP32 Complementary Filter + Wi-Fi UDP telemetry (port 4320)
├── visualization/
│   └── DroneUDPSimulation.m          # MATLAB real-time 3D Digital Twin UDP receiver (port 4320)
└── docs/
    ├── datasheets/
    │   └── MPU-6050_Datasheet.pdf
    ├── papers/
    │   ├── Development_of_an_Embedded_Real-Time_Drone_Attitude_Determination_System_using_MPU6050.pdf
    │   ├── R-Paper_Submission_Summary.pdf
    │   └── R-Paper_edit.docx
    └── reports/
        ├── MP-I_Report.pdf
        └── MP-II_Report.pdf
```

---

## Getting Started

1. **Configure ESP32 Telemetry (`firmware/UDP_ESP/UDP_ESP.ino`)**
   - Open `firmware/UDP_ESP/UDP_ESP.ino` in Arduino IDE.
   - Update `ssid`, `password`, and `udpAddress` to match your Wi-Fi network and ground-station PC IP address (default UDP port: `4320`).
   - Flash to the ESP32 and keep the drone flat and still during startup calibration.

2. **Launch MATLAB 3D Visualization (`visualization/DroneUDPSimulation.m`)**
   - Open `visualization/DroneUDPSimulation.m` in MATLAB (ensuring port `4320` is free and allowed through your firewall).
   - Run `DroneUDPSimulation` to listen for incoming `roll,pitch` UDP datagrams and visualize the drone attitude in real time.

---

## Authors

- **Shaik Rafooz**
- **Velide Shanmukha Srinivas**

Department of Electronics & Communication Engineering, Vasavi College of Engineering
