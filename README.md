# XIAO Desk Pet

A fully offline desk pet: Seeed XIAO ESP32-S3 Sense on a custom baseboard,
running ESP-IDF firmware that detects faces on-device (OV2640 camera) and
drives a 2-axis servo gimbal to follow you, while a 240×240 ST7789 LCD shows
pet eyes that track the same target.

## Hardware

- Seeed XIAO ESP32-S3 Sense (camera + microphone)
- Custom baseboard: ST7789 1.54" 240×240 LCD, pan/tilt servos
  (GPIO1/GPIO2), physical mode key (GPIO8)
- No Wi-Fi / BLE — everything runs locally on the device

## Firmware

- `src/main.cpp` — single-file firmware (~360 lines): face detection,
  servo tracking with hysteresis, eye rendering, microphone RMS level
- `src/xiao_pet_config.hpp` — pins, gains, detection thresholds
- `tools/` — Windows serial monitor / command sender scripts

Build with ESP-IDF v5.5.4. The ESP-IDF framework and components
(esp-dl, esp32-camera) are not included in this repo.
