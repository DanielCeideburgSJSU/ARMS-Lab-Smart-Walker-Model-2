"""Load-cell sensor utilities for the 4-cell handle force sensing setup.

Replaces the old NI-DAQmx 6-axis force/torque sensor interface. The new
hardware is 4 independent load cells (2x 100kg, horizontal; 2x 200kg,
vertical) mounted underneath each handle, read by HX711 amplifiers wired to
an ESP32 (`esp32_code/force_sensor`). That firmware already converts each
channel to Newtons and publishes `std_msgs/Float32MultiArray` on
`force_reading` at 50 Hz, ordered [LH, LV, RH, RV] (Left-Horizontal,
Left-Vertical, Right-Horizontal, Right-Vertical).

ROS topics:
- This module does not subscribe directly; the owning node subscribes to
    `force_reading` and passes the raw array into these helpers.
"""
import numpy as np

# Index positions within the 4-element `force_reading` array.
LH, LV, RH, RV = 0, 1, 2, 3
N_CHANNELS = 4


def to_array(msg_data):
    """Convert a Float32MultiArray.data sequence into a length-4 numpy array.

    Parameters:
    - msg_data: sequence of 4 floats, as received on `force_reading`.

    Returns:
    - Numpy array of length 4, ordered [LH, LV, RH, RV].

    Raises:
    - ValueError if the sequence isn't length 4 (e.g. the ESP32 firmware or
        wiring changed and this node wasn't updated to match).
    """
    data = np.array(msg_data, dtype=np.float64)
    if data.shape[0] != N_CHANNELS:
        raise ValueError(
            f"Expected {N_CHANNELS} force_reading channels [LH,LV,RH,RV], got {data.shape[0]}"
        )
    return data


def apply_offset(reading, offset):
    """Subtract a per-channel zero offset (tare) from a raw reading.

    Parameters:
    - reading: length-4 array [LH, LV, RH, RV].
    - offset: length-4 array of zero-load offsets, e.g. from averaging the
        first `calibration_samples` readings at startup.

    Returns:
    - Numpy array of length 4, offset-corrected.
    """
    return np.asarray(reading, dtype=np.float64) - np.asarray(offset, dtype=np.float64)
