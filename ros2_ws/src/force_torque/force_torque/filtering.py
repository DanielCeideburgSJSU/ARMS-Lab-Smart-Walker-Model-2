"""Signal filtering utilities for force-torque data.

Provides a simple low-pass filter (exponential smoothing) for 3-axis force
and 3-axis torque streams. Intended to be used by ROS nodes that process
force-torque sensor outputs before publishing downstream.

ROS topics:
- This module does not publish/subscribe; importing nodes should document
    their I/O topics.
"""

def apply_low_pass_filter(force_torque, filtered_force_data, filtered_torque_data):
        """Apply an exponential low-pass filter to force/torque samples.

        Parameters:
        - force_torque: Iterable of 6 numeric samples `[Fx, Fy, Fz, Tx, Ty, Tz]`.
        - filtered_force_data: Mutable container of 3 floats holding previous
            filtered force values `[Fx_f, Fy_f, Fz_f]`.
        - filtered_torque_data: Mutable container of 3 floats holding previous
            filtered torque values `[Tx_f, Ty_f, Tz_f]`.

        Behavior:
        - Uses fixed `alpha=0.1` for exponential smoothing.
        - Updates the provided `filtered_force_data` and `filtered_torque_data` in place.
        - Returns updated containers along with a combined filtered 6-element list.

        Returns:
        - Tuple `(filtered_force_data, filtered_torque_data, filtered_force_torque)` where
            `filtered_force_torque` is a 6-element list `[Fx_f, Fy_f, Fz_f, Tx_f, Ty_f, Tz_f]`.

        ROS usage:
        - None directly; upstream/downstream nodes should handle topic I/O.
        """
        alpha = 0.1
        filtered_force_torque = []
        for i, value in enumerate(force_torque):
                if i < 3:  # Force data filtering
                        filtered_value = alpha * value + (1 - alpha) * filtered_force_data[i]
                        filtered_force_data[i] = filtered_value
                else:  # Torque data filtering
                        idx = i - 3
                        filtered_value = alpha * value + (1 - alpha) * filtered_torque_data[idx]
                        filtered_torque_data[idx] = filtered_value
                filtered_force_torque.append(filtered_value)
        return filtered_force_data, filtered_torque_data, filtered_force_torque
