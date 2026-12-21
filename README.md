# AHRS_10dof

Attitude and heading reference system on an STM32F407 Discovery board.
Reads a 10-DOF sensor set over I2C, fuses it with a Madgwick filter and
streams roll / pitch / yaw / altitude over UART.

<!-- Videoyu bu satirin yerine surukleyip birak -->

https://github.com/user-attachments/assets/bdaa0c9e-3cac-4356-b18f-25e27b4d8a92


## Hardware

| Part | Role | I2C address |
|---|---|---|
| STM32F407VGT6 (Discovery) | MCU, 168 MHz | - |
| MPU6050 | Accelerometer + gyroscope (±8 g, ±2000 °/s, DLPF 42 Hz) | 0x68 |
| QMC5883P | Magnetometer (±8 G) | 0x2C |
| BMP180 | Pressure / temperature / altitude | 0x77 |

### Pinout

| Pin | Function |
|---|---|
| PB6 | I2C1 SCL (100 kHz, shared by all sensors) |
| PB7 | I2C1 SDA |
| PA2 | USART2 TX (115200 8N1) |
| PA3 | USART2 RX |
| PA0 | Blue user button |
| PD12 / PD13 / PD14 / PD15 | Green / orange / red / blue LED |

Body frame: +x tail, +y right wing, +z up. Yaw = 0 when the nose points to magnetic north.

## Features

- Madgwick 9DOF fusion at a fixed 100 Hz loop (TIM2, 1 µs tick)
- Falls back to 6DOF automatically if the magnetometer is unavailable
- Gyro bias calibration at every power-up
- Magnetometer calibration with full ellipsoid fit (hard-iron + 3x3 soft-iron),
  quality checks and outlier rejection, saved to internal Flash
- Sensor recovery: MPU6050 / QMC5883P are re-configured if they reset or stop responding
- I2C wrapper with retries, bus recovery (9 clock pulses + STOP) and per-device backoff
- Platform-independent sensor drivers: I2C access is injected through function pointers,
  only the `*_port_stm32f4.c` files depend on the STM32 HAL

## Usage

**Power-up**

Keep the board still for about 2 seconds while the orange LED is on (gyro bias calibration).
If the board moves, the red LED blinks and the measurement repeats. If it fails three times
the red LED stays on and the system runs without gyro bias.

**Magnetometer calibration**

1. Hold the blue button for 1 second.
2. The four LEDs start chasing. Slowly rotate the board in every direction.
3. Calibration finishes in 10-60 seconds:
   - Green LED for 1 s: success, saved to Flash (sector 11, `0x080E0000`)
   - Red LED for 1 s: failed, the previous calibration stays active

The saved calibration is loaded at every power-up. If Flash is empty, built-in default values are used.

**Telemetry**

USART2, 115200 baud, about 50 Hz:

```
roll,pitch,yaw,altitude\r\n
12.34,-5.67,90.12,153.20
```

Angles are in degrees, altitude in metres.

## Project structure

```
Core/Src/
  main.c                  main loop, gyro / mag calibration, button, LEDs
  mpu6050.c, qmc5883p.c, bmp180.c          platform-independent drivers
  *_port_stm32f4.c        STM32 HAL bindings for the drivers
  i2c_safe.c              I2C retries, bus recovery, backoff
  madgwick_ahrs.c         sensor fusion (Mahony also included, unused)
  mag_calibration.c       ellipsoid fit and quality checks
  mag_cal_storage.c       Flash save / load with checksum
  telemetry.c             non-blocking UART output
```

## Build

Open the project in STM32CubeIDE and build the `Debug` configuration.
The linker script limits application Flash to 896K so that the last sector stays free for the calibration data.
