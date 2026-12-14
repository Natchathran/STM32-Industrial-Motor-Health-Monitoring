# Industrial Motor Health Monitoring System using STM32F411CEU6

## Project Overview

This project is a hardware-based Industrial Motor Health Monitoring prototype developed using the STM32F411CEU6 microcontroller.

The system monitors five important motor parameters:

- Voltage
- Current
- Motor Speed (RPM)
- Vibration
- Temperature

Sensor data is acquired and processed by the STM32 microcontroller using Embedded C and STM32 HAL. Live sensor readings are monitored through STM32CubeIDE Live Expressions during debugging.

## Hardware Components

| Component | Purpose |
|---|---|
| STM32F411CEU6 | Main microcontroller |
| ACS712 30A | Current monitoring |
| MH Electronics 0–25V module | Voltage monitoring |
| KY-024 Hall Effect Sensor | Motor RPM measurement |
| SW-420 Vibration Sensor | Vibration detection |
| DS18B20 | Temperature monitoring |
| DC Motor | Test motor |
| ST-Link V2 | Programming and debugging |

## Software and Development Tools

- STM32CubeIDE
- STM32CubeMX
- Embedded C
- STM32 HAL Library
- ST-Link V2

## Pin Configuration

| Function | STM32 Pin |
|---|---|
| Voltage sensor | PA1 |
| Current sensor | PA2 |
| Hall effect sensor | PB0 |
| Vibration sensor | PB1 |
| DS18B20 data | PA10 |

## Firmware Features

- ADC-based voltage and current acquisition.
- Averaging of ADC samples.
- Startup zero-current calibration.
- Hall sensor interrupt-based RPM measurement.
- GPIO-based vibration detection.
- DS18B20 temperature measurement using 1-Wire communication.
- Live monitoring through STM32CubeIDE debugging expressions.

  ## Hardware Setup

![Hardware_Setup](Images/Hardware_Setup/Project_Photo.jpeg)

## Complete project Live Sensor Readings during test motor supply off

![Live_Readings](Images/Live_Readings/Live_Readings_Off.jpeg)

## Complete project Live Sensor Readings during test motor supply on

![Live_Readings](Images/Live_Readings/Live_Readings_On.jpeg)

## Testing Observations

All five monitoring parameters were tested on the hardware prototype.

Temperature readings showed noise during motor operation. This observation is documented as an area for further investigation and improvement.

## Project Limitations

- No LCD or OLED display implemented.
- Live readings are monitored through STM32CubeIDE.
- Temperature reading stability requires further investigation.

## Future Improvements

- Register-level peripheral programming.
- Improved sensor calibration and filtering.
- Better temperature signal stability.
- Display or wireless monitoring integration.

## Author

Natchathran S

Electronics and Communication Engineering Student

Interested in Embedded Systems, Firmware Development and Hardware Integration.
