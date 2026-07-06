# Next steps

## V1 - Current Version
- ToF distance sensor for single-point measurements
- Simple shelf depth calculation

## V2 - mmWave + ML Approach

Move from the VL53L1X ToF version to an mmWave-based shelf sensing prototype.

### Key Improvements

- **mmWave radar** for 3D depth perception (vs single-point ToF)
- **Product counting** - detect and count individual items on shelf
- **Stack detection** - distinguish between stacked and separate items
- **Better angle tolerance** - less sensitive to sensor positioning

### Comparison

- ToF sensor: simple, direct distance measurement, but sensitive to angle and disturbance
- mmWave radar: more complex, but better direction for future shelf/presence sensing