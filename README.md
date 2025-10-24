# Control_Temp

Arduino/ESP32 temperature control system with NTC thermistor measurement using the TI ADS1220 24-bit ADC.

## Overview

This project provides a complete temperature control and monitoring system for ESP32 microcontrollers, featuring high-precision temperature measurement using NTC 100k thermistors and the ADS1220 ADC.

## Libraries

This repository contains three Arduino/ESP32 libraries organized in the `lib/` folder:

### ADS1220
**Purpose:** Interface library for TI ADS1220 24-bit ADC with specialized NTC thermistor support
**Dependencies:** SPI
**Features:**
- IDAC current source calibration for improved accuracy
- Dual NTC thermistor measurement (simultaneous reading of two sensors)
- Steinhart-Hart temperature conversion with customizable coefficients
- Support for CJMCU-1220 breakout board
- Single-ended and differential measurement modes
- Configurable data rates (20-1000 SPS)
- 50/60 Hz noise rejection
- Moving average filtering

### TrmtSensorV4
**Purpose:** Advanced temperature sensor interface for ESP32
**Architecture:** ESP32 optimized
**Features:**
- High-level temperature sensor management
- ESP32-specific optimizations
- Version 4 with enhanced capabilities

### temp_driver
**Purpose:** Low-level temperature sensor driver
**Architecture:** ESP32 optimized
**Features:**
- Direct hardware interface
- Minimal overhead driver implementation

## Hardware Requirements

- ESP32 microcontroller
- TI ADS1220 24-bit ADC (CJMCU-1220 breakout recommended)
- NTC 100k thermistors (1 or 2)
- SPI connection

## Installation

### Arduino IDE
1. Clone this repository or download as ZIP
2. Copy the `lib/` folder contents to your Arduino libraries folder:
   - Windows: `Documents/Arduino/libraries/`
   - macOS: `~/Documents/Arduino/libraries/`
   - Linux: `~/Arduino/libraries/`

### PlatformIO
Add to your `platformio.ini`:
```ini
lib_deps =
    https://github.com/LaboratorioFt/Control_Temp.git
```

## Usage Example

```cpp
#include <ADS1220.h>

// Initialize ADS1220 with CS pin 5, DRDY pin 4
ADS1220 adc(5, 4);

void setup() {
    Serial.begin(115200);
    adc.begin();

    // Configure for single thermistor measurement
    adc.configureForThermistorDifferential(10, 1, ADS1220_DR_90SPS, true, true);

    // Set Steinhart-Hart coefficients for your NTC thermistor
    adc.setSteinhartHartCoeffs(0.003354016, 0.0002569850, 0.000002620131);
}

void loop() {
    float temperature = adc.readTemperatureC();
    Serial.print("Temperature: ");
    Serial.print(temperature);
    Serial.println(" °C");

    delay(1000);
}
```

## ADS1220 Library - Key Features

### IDAC Calibration
The library supports using measured IDAC current for improved accuracy:
```cpp
// Constructor with calibrated current (9.87 µA actual vs 10 µA nominal)
ADS1220 adc(CS_PIN, DRDY_PIN, 9.87);

// Or set after initialization
adc.setRealIDACCurrent(9.87);
```

### Dual Thermistor Measurement
Measure two thermistors simultaneously:
```cpp
adc.configureForDualThermistor(10, 1, ADS1220_DR_90SPS, true);

DualNTCMeasurement result = adc.readDualThermistors();
Serial.print("NTC1: ");
Serial.print(result.ntc1_temperature);
Serial.print(" °C | NTC2: ");
Serial.print(result.ntc2_temperature);
Serial.println(" °C");
```

### Custom Steinhart-Hart Coefficients
Use custom coefficients for different thermistors:
```cpp
float temp = ADS1220::calcTemperatureWithCoeffs(resistance, A, B, C);
```

## Project Structure

```
Control_Temp/
├── lib/
│   ├── ADS1220/
│   │   ├── ADS1220.h
│   │   ├── ADS1220.cpp
│   │   └── library.properties
│   ├── TrmtSensorV4/
│   │   ├── TrmtSensorV4.h
│   │   ├── TrmtSensorV4.cpp
│   │   └── library.properties
│   └── temp_driver/
│       ├── temp_driver.h
│       ├── temp_driver.cpp
│       └── library.properties
├── Example.ino
├── bit_injection.ino
├── up_down_test_muestra.ino
└── README.md
```

## Examples

- **Example.ino** - Basic temperature reading example
- **bit_injection.ino** - Bit manipulation and injection testing
- **up_down_test_muestra.ino** - Up/down temperature testing sample

## License

See individual library files for licensing information.

## Contributing

Contributions are welcome! Please open an issue or submit a pull request.

## Support

For issues, questions, or contributions, please visit:
https://github.com/LaboratorioFt/Control_Temp
