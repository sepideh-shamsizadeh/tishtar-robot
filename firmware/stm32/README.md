# TISHTAR STM32 Motor Controller

Board: STM32 NUCLEO-F446RE

## Features
- Four wheel encoder interfaces
- Dual motor-side PWM control
- USB serial communication via ST-LINK VCP
- Keyboard teleoperation through Raspberry Pi
- Command watchdog (500 ms)
- Emergency stop
- JSN-SR04T ultrasonic measurement

## Development
STM32CubeIDE project: `roboar/`

## Safety
The normal firmware must enforce ultrasonic obstacle and
sensor-failure protection.

Temporary bench-test firmware may ignore ultrasonic checks,
but must only be used with the wheels raised securely
off the ground.

Never use bench-test firmware for floor driving.

## Current status
Motor rotation confirmed with keyboard PWM >= 550.
Encoder counts respond to manual wheel rotation.
Ultrasonic ECHO_STUCK_HIGH fault remains under investigation.
