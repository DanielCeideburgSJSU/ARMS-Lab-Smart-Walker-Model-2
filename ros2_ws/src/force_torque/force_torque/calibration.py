"""Load-cell calibration helpers for the 4-cell handle force sensing setup.

The ESP32 firmware (`esp32_code/force_sensor`) already converts each HX711
channel to Newtons via its own per-channel `scale.set_scale(...)` factor
(that factor still needs a proper tare + known-weight calibration on the
firmware side -- see the integration notes doc). Because of that, this
module does NOT do a 6x6 matrix transform like the old 6-axis F/T sensor's
`calibration.py` did; there's no cross-axis coupling to correct for with 4
independent single-axis cells.

What this module does provide:
- A documented sign convention, so "forward = positive" stays consistent
    everywhere else in the stack.
- An optional per-channel software trim gain, for small corrections without
    reflashing the ESP32.

Sign convention (must match how each HX711 channel is wired/tared on the
ESP32 -- flip the corresponding `SIGN` entry below if a channel reads
backwards instead of re-wiring it):
- LH, RH (horizontal, 100kg cells): positive = pushing the handle forward,
    negative = pulling it back.
- LV, RV (vertical, 200kg cells): positive = pushing the handle down,
    negative = pulling/lifting it up.

This is the single place to fix a reversed channel -- don't compensate for
it in velocity_calculator.py or velocity_publisher.py.

ROS topics:
- This module does not directly subscribe or publish.
"""
import numpy as np

# [LH, LV, RH, RV]. Leave at 1.0 unless field testing shows a channel's
# on-device scale factor is consistently off by a known ratio.
TRIM_GAIN = np.array([1.0, 1.0, 1.0, 1.0])

# [LH, LV, RH, RV]. Flip an entry to -1.0 if that channel's sign comes out
# backwards relative to the convention documented above.
SIGN = np.array([1.0, -1.0, 1.0, -1.0])


def calibrated(reading):
    """Apply sign correction and trim gain to an offset-corrected reading.

    Parameters:
    - reading: length-4 array [LH, LV, RH, RV], already zero-offset
        corrected (see `sensor_utils.apply_offset`).

    Returns:
    - Numpy array of length 4, in Newtons, sign-corrected per the
        convention documented above.
    """
    return np.asarray(reading, dtype=np.float64) * SIGN * TRIM_GAIN
