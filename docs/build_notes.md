# Build notes

Key implementation considerations:

- OLED and VL53L1X share the same I2C bus
- Button uses internal pull-up resistor
- Sensor is sensitive to movement and angle
- Stability check added for reliable readings
