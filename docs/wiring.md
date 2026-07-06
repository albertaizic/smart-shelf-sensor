# Wiring

OLED and VL53L1X share the same I2C bus.

| Part | ESP32-S3 pin |
|---|---|
| OLED GND | GND |
| OLED VDD | 3V3 |
| OLED SCL | GPIO8 |
| OLED SDA | GPIO9 |
| VL53L1X GND | GND |
| VL53L1X VIN | 3V3 |
| VL53L1X SCL | GPIO8 |
| VL53L1X SDA | GPIO9 |
| Button side 1 | GPIO4 |
| Button side 2 | GND |
