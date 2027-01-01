# Alphaflight

Alphaflight is an experimental flight controller firmware for fixed-wing aircraft, built around a custom STM32H723-based flight controller.

The long-term goal of this project is fully autonomous fixed-wing flight, including mission-based operation, automatic navigation, and operation beyond visual line of sight and transmitter range.

This is a personal research and learning project and is not intended to be a general-purpose or production-ready flight controller.

## Hardware platform

Alphaflight targets a custom-designed flight controller PCB, designed in EasyEDA.

### On-board hardware
- **MCU:** STM32H723
- **IMU:** ST LSM6DSO
- **Barometer:** BMP390
- **Storage:** 32 GB SD card

### External hardware
- **GPS:** TBS M10Q
- **RC link:** CRSF Nano RX Long Range (500 mW telemetry)
- **Motor control:** DSHOT600 ESC (4 outputs)
- **Actuators:** Standard PWM servos (8 outputs)
- **LED strips:** WS2812B (2 outputs)
- **PDB:** [Mateksys FCHUB-W](https://www.mateksys.com/?portfolio=fchub-w)

## Current focus

With most peripheral and hardware-level development completed, the focus has shifted toward the core flight control system.

Current development priorities:

- **Quaternion-based attitude estimation**  
  Developing a reliable attitude estimation system using quaternion mathematics.

- **Attitude control loop**  
  Implementing the control architecture required for stable and responsive aircraft attitude control.

- **Flight-state management**  
  Developing a robust flight-state system with a focus on safe state transitions, failsafes, and predictable system behavior.

## Roadmap

The following features are planned development goals and are not necessarily implemented yet.

### Flight control
- Attitude hold
- Flight director
- Improved attitude control and flight stabilization

### Navigation & autonomy
- Return to home (RTH)
- GPS waypoint navigation
- Mission planning and execution

### Data & instrumentation
- Improved flight data logging structure
- Pitot tube integration for airspeed measurement

### Long-term goals
- Fully autonomous fixed-wing flight
- Automatic landing
- Mission-based autonomous operation
- Operation beyond transmitter range using onboard autonomy
- Fly-by-wire control concept inspired by commercial aircraft (e.g. Airbus A320)

## Tooling

- **Language:** C
- **IDE:** STM32CubeMX, Visual Studio Code + STM32Cube
- **PCB design:** EasyEDA
- **Debugging:** ST-Link V2

## Project status

Active development – transitioning from hardware bring-up to core flight control development.

The hardware and peripheral foundation is largely in place. Development is now focused on attitude estimation, flight control, and establishing a robust and safe flight-state architecture.

Architecture, hardware, and feature scope remain subject to change.
