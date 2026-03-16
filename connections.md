# Hardware Connections

This document describes the wiring connections between the microcontroller and the external hardware modules used in the project.

---

# 1. GPS Module

| GPS Pin | Microcontroller Pin |
| ------- | ------------------- |
| VCC     | 5V                  |
| TX      | PC7                 |
| RX      | PC6                 |
| GND     | GND                 |

---

# 2. XBee Coordinator

**Pin Order:** Right → Left on the module

| XBee Pin | Microcontroller Pin |
| -------- | ------------------- |
| VCC      | 3.3V                |
| GND      | GND                 |
| TX       | PC10                |
| RX       | PC11                |

---

# 3. Motor Driver (L298N)

## Direction Control

| Driver Pin | Microcontroller Pin | Description       |
| ---------- | ------------------- | ----------------- |
| IN1        | PA0                 | Motor A Direction |
| IN2        | PA1                 | Motor A Direction |
| IN3        | PA2                 | Motor B Direction |
| IN4        | PA3                 | Motor B Direction |

## Motor Enable (Speed Control)

| Driver Pin | Microcontroller Pin | Description                 |
| ---------- | ------------------- | --------------------------- |
| ENA        | PB7                 | Motor A Enable (PWM / HIGH) |
| ENB        | PB6                 | Motor B Enable (PWM / HIGH) |

---

# 4. Ultrasonic Sensors

## Power Connections

| Pin | Connection |
| --- | ---------- |
| VCC | 5V         |
| GND | GND        |

## Sensor Pin Connections

| Sensor   | Position | Trig Pin | Echo Pin |
| -------- | -------- | -------- | -------- |
| Sensor 1 | Left     | PE4      | PE6      |
| Sensor 2 | Right    | PA5      | PA6      |
| Sensor 3 | Front    | PA8      | PA9      |

---

# Summary

- **GPS** communicates via UART on `PC6` and `PC7`
- **XBee Coordinator** communicates via UART on `PC10` and `PC11`
- **Motor Driver** uses GPIO pins `PA0–PA3` for direction and `PB6–PB7` for enable/PWM
- **Ultrasonic Sensors** use dedicated GPIO pins for trigger and echo signals
