# Measurement logic

The device first saves the empty shelf back distance.

After that, each object measurement uses:

```text
occupied_depth_mm = back_distance_mm - object_front_distance_mm
```

Very small depth values near the back are treated as empty shelf noise.

Before saving, the firmware checks:

- the sensor is returning valid values
- the distance is inside the expected range
- enough samples were collected
- recent readings are stable enough
- the object is not too close to the sensor

The OLED shows the live value and the recent reading span, so I can quickly see if the setup is stable.
