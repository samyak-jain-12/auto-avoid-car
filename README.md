# Autonomous Obstacle-Avoidance Robot

## Project Overview

A fully autonomous mobile robot platform designed for navigation and obstacle avoidance in unknown environments. The system combines embedded systems, real-time control, and autonomous decision-making to create a vehicle capable of navigating from point A to point B while detecting and dynamically avoiding obstacles.

## Key Features

### Autonomous Navigation

- **GPS-based waypoint navigation** using NMEA protocol parsing
- **Real-time target tracking** with XBee wireless module coordination
- **UART-based communication** for live tracking and remote command reception

### Obstacle Detection & Avoidance

- **Triple ultrasonic sensor configuration** (HC-SR04) providing multi-directional awareness
  - Left sensor: Front-left coverage
  - Right sensor: Front-right coverage
  - Center sensor: Forward-facing primary detection
- **Real-time distance measurement** with 7cm threshold for obstacle detection
- **Autonomous evasion logic** triggering immediate reversal and reorientation when obstacles detected

### Motor Control & Steering

- **Dual DC motor system** with independent PWM speed control
- **10 kHz PWM frequency** via STM32F4 Timer4 for smooth motor modulation
- **Differential steering** enabling precise turning and in-place rotation
- **Speed control range**: 0-100% with 0.1s granularity

### Wireless Integration

- **GPS Module** (USART6, 9600 baud): Real-time position data via NMEA sentences
- **XBee Coordinator** (USART2, 9600 baud): Remote command reception and telemetry transmission
- **Bi-directional communication** for live vehicle state tracking

## Hardware Components

| Component                 | Model                   | Interface     | Purpose                        |
| ------------------------- | ----------------------- | ------------- | ------------------------------ |
| **Microcontroller**       | STM32F4 Discovery Board | -             | Main processing unit           |
| **Motor Driver**          | L298N                   | GPIO, PWM     | Dual motor control             |
| **DC Motors**             | 2× High-torque units    | L298N outputs | Differential drive locomotion  |
| **Ultrasonic Sensors**    | 3× HC-SR04              | GPIO          | Obstacle detection             |
| **GPS Receiver**          | S1216-R1                | USART6        | Position tracking              |
| **XBee Module**           | XBee Coordinator        | USART2        | Wireless communication         |
| **Logic Level Converter** | 3.3V-5V bidirectional   | GPIO          | Voltage adaptation for sensors |
| **Power System**          | Mobile Battery          | -             | System power delivery          |

## Pin Configuration

Detailed wiring and pin configuration are documented separately in **connections.md**.

## Software Architecture

### Core Modules

#### 1. **Motor Control Module** (`Motor_Control()`)

- PWM-based speed modulation (0-100%)
- Direction control via GPIO pins (FORWARD, BACKWARD, STOPPED)
- Independent control of two motors for differential steering
- Implements driving primitives:
  - `Drive_Forward(speed)`: Both motors forward
  - `Drive_Backward(speed)`: Both motors backward
  - `Turn_Left_InPlace(speed)`: Motor1 backward, Motor2 forward
  - `Turn_Right_InPlace(speed)`: Motor1 forward, Motor2 backward
  - `Drive_Stop()`: All motors stopped

#### 2. **Ultrasonic Sensor Module** (`object_avoidance.txt`)

- **Measurement technique**: Direct GPIO timing without interrupts
- **Trigger pulse**: 10µs trigger on Trigger pin
- **Echo measurement**: Timer2 counts echo pulse duration
- **Distance calculation**: `distance_cm = pulse_duration_us / 58`
- **Error handling**: Negative values (-1, -2) for timeout/invalid readings
- **Detection logic**: 7cm threshold triggers avoidance maneuver
  - `distance > 7cm`: Free to proceed forward
  - `distance < 7cm`: Reverse for 3.5 seconds, then stop for reorientation
  - `distance < 0`: Error state, stop motor

#### 3. **GPS Navigation Module** (`navigation.txt`)

- **NMEA Sentence Parsing**: Extracts $GPGGA sentences
- **Coordinate Conversion**: NMEA format (DDmm.mmm) → Decimal degrees
- **Position Tracking**: Maintains current latitude/longitude
- **Navigation Logic**: Simple forward driving toward target until threshold
- **Arrival Detection**: 2-meter arrival threshold

#### 4. **Wireless Command Interface** (`navigation.txt`)

- **XBee Protocol**: Text-based command parsing
- **Supported Commands**:
  - `GOTO,<latitude>,<longitude>`: Set navigation target
  - `STOP`: Clear target and stop vehicle
- **Telemetry Transmission**: Sends current/target coordinates and status every 500ms

### Real-Time Operation Loop

```c
while(1) {
  // 1. Parse incoming GPS/XBee commands via UART interrupts
  // 2. Read three ultrasonic sensors sequentially (20ms intervals)
  // 3. Evaluate obstacle detection logic
  // 4. Execute autonomous navigation or obstacle avoidance
  // 5. Transmit telemetry via XBee
  // 6. Delay 500ms before next cycle
}
```

## Implementation Highlights

### Raw GPIO Echo Measurement

The project implements direct GPIO-based echo timing without UART, using Timer2 as a precision counter:

```c
// Send 10µs trigger pulse
GPIOE->BSRR = (1 << 4);  // Set PE4
for(volatile int i=0; i<200; i++);  // ~10µs delay
GPIOE->BSRR = (1 << (4+16));  // Clear PE4

// Wait for echo rise
while (!(GPIOE->IDR & (1 << 6)));

// Time echo pulse with Timer2
TIM2->CNT = 0;
TIM2->CR1 |= 1;  // Start
while (GPIOE->IDR & (1 << 6));
TIM2->CR1 &= ~1;  // Stop
uint32_t pulse_duration = TIM2->CNT;
```

### PWM Motor Control

10 kHz PWM frequency with dynamic duty cycle:

```c
// Prescaler calculation for target frequency
prescaler = (pclk / (PWM_FREQ * PERIOD_COUNTS)) - 1;
// Duty cycle adjustment: pulse = (speed * 100) / 100
```

## Testing & Validation

### Obstacle Avoidance Testing

- **Straight-line navigation**: Vehicle maintains forward motion in obstacle-free space
- **Obstacle detection**: Reliable triggering at <7cm obstacle distance
- **Evasion response**: 3.5-second reverse maneuver with ~5cm movement

### GPS Navigation Testing

- **NMEA parsing**: Validates $GPGGA sentence extraction
- **Coordinate accuracy**: Decimal degree conversion verified
- **Target reaching**: Vehicle stops within 2m of GPS-set target

### Motor Control Testing

- **Speed modulation**: PWM duty cycle proportional to commanded speed
- **Differential steering**: Confirmed left/right turning with speed differential
- **Direction reversal**: Motor direction pins toggle correctly

## Future Enhancements

1. **IMU-Based Heading Control**: Integrate MPU-6500 for compass-assisted navigation and bearing correction
2. **Multi-Sensor Decision Fusion**: Weighted obstacle detection using all three ultrasonic sensors
3. **Improved Pathfinding**: A\* or Dijkstra algorithm for optimal route calculation
4. **RFID Security Module**: Delivery verification with RFID reader integration
5. **Battery Management**: Real-time monitoring with low-voltage cutoff protection
6. **Machine Learning Demodulation**: Neural network-based obstacle classification
7. **Live Video Feed**: Optional camera integration with XBee image streaming

## Technical Specifications

| Specification                | Value                                              |
| ---------------------------- | -------------------------------------------------- |
| **Microcontroller**          | STM32F4 Discovery (168 MHz Cortex-M4)              |
| **Motor PWM Frequency**      | 10 kHz                                             |
| **Sensor Sampling Rate**     | ~50 Hz (20ms intervals)                            |
| **Obstacle Detection Range** | 2-600 cm (HC-SR04 spec)                            |
| **Avoidance Threshold**      | 7 cm                                               |
| **GPS Update Rate**          | 1 Hz (NMEA)                                        |
| **Wireless Range**           | ~100m (XBee LoS)                                   |
| **Communication Baud Rate**  | 9600 bps (GPS & XBee)                              |
| **Power Supply**             | Mobile battery (specifications per implementation) |
| **Target Arrival Threshold** | 2 meters                                           |

## License

This project is provided as-is for educational and research purposes.

## Contact & Documentation

For technical questions regarding implementation details or hardware integration, refer to the source files:

- **Motor & Ultrasonic Control**: `object_avoidance.c`
- **GPS & Navigation System**: `navigation.c`
- **Hardware Connections**: `connections.md`
