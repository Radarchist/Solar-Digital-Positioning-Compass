# Solar Digital Positioning Compass (SDPC)

## Project Overview

An ESP32-S3-based optical compass designed to determine true north using sunlight and shadow measurements across twelve photoresistors, astronomical solar-position calculations, and embedded C++ firmware.

**Developer:** Miranda Spaeth-Sandoval  
**Development period:** August 2024 – December 2026

## Technical Features

- Twelve LDR voltage-divider circuits
- NOAA/Meeus-based solar-position calculations
- Guided sensor calibration with persistent storage
- Circular shadow-vector analysis
- Circular averaging and signal filtering
- Wi-Fi/NTP synchronization and ADC resource management
- Experimental low-light directional analysis

## Project Status

Successfully demonstrated autonomous true-north detection under direct sunlight. Subsequent software-only experiments investigated operation under cloudy conditions, indoors, at dawn and during evening twilight.

## Firmware Configuration

- Microcontroller: ESP32-S3-DevKitC-1 (N8R2)
- Programming language: C++
- Development environment: Arduino IDE
- Serial Monitor baud rate: 115200

Before uploading the firmware, configure the Wi-Fi credentials and geographic coordinates within the sketch.

## Source Code

[Final Arduino/C++ Firmware](SDPC_Final_Firmware/SDPC_Final_Firmware.ino)
