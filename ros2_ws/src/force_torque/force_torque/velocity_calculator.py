"""Lean-based walker control (2026-10-10). Tuning lives in ~/walker_settings.txt."""
import os
import time
import numpy as np

SETTINGS_FILE = os.path.expanduser("~/walker_settings.txt")
LB = 4.448  # newtons per pound

DEFAULT_SETTINGS = """# ============================================================
#  SMART WALKER SETTINGS  -  edit the numbers, then save.
#  Only change the number after the = sign.
#  Changes take effect the next time the user lifts their arms
#  off and puts them back down (no restart needed).
#  Weights are in POUNDS. Speeds are in meters per second.
# ============================================================

# --- GETTING ON ---
# Weight needed on EACH armrest before the walker will move.
# Higher = user must lean on the armrests more before it moves.
weight_to_start = 2.2

# Seconds the user must hold still after resting their arms.
hold_still_seconds = 0.5

# --- GOING FORWARD ---
# How hard the user must lean forward before it starts rolling.
# Higher = needs a bigger lean (less jumpy).
lean_to_go_forward = 3.4

# How quickly speed builds as they lean harder. 1.0 = normal.
# 0.5 = gentler, 2.0 = twice as eager.
forward_sensitivity = 1.0

# Fastest forward speed.  0.15 = slow shuffle, 0.30 = slow walk.
# (0.30 is the limit unless the run command is changed.)
forward_top_speed = 0.15

# --- GOING BACKWARD (pull back on the bar) ---
# How hard the user must pull back before it reverses.
pull_to_go_backward = 4.5

# How quickly reverse speed builds. 1.0 = normal.
backward_sensitivity = 1.0

# Fastest reverse speed. Keep this slow.
backward_top_speed = 0.06

# --- TURNING (shift weight to one armrest) ---
# How much extra weight on one side before it turns.
weight_shift_to_turn = 3.4

# How sharply it turns. 1.0 = normal.
turn_sensitivity = 1.0

# Fastest turning speed (0.3 = gentle, 0.5 = limit).
turn_top_speed = 0.3

# Allow turning while standing still? yes or no
turn_in_place = no

# --- LEAVE THESE ALONE (armrest correction from the bench tests) ---
left_crosstalk = 0.10
right_crosstalk = 0.54
"""


def _read_settings():
    if not os.path.exists(SETTINGS_FILE):
        try:
            with open(SETTINGS_FILE, "w") as fh:
                fh.write(DEFAULT_SETTINGS)
        except OSError:
            return {}
    out = {}
    try:
        with open(SETTINGS_FILE) as fh:
            for line in fh:
                line = line.split("#", 1)[0].strip()
                if "=" not in line:
                    continue
                k, v = [s.strip().lower() for s in line.split("=", 1)]
                if v in ("yes", "y", "true", "on"):
                    out[k] = 1.0
                elif v in ("no", "n", "false", "off"):
                    out[k] = 0.0
                else:
                    try:
                        out[k] = float(v)
                    except ValueError:
                        print("[walker_settings] could not read line: " + line)
    except OSError:
        pass
    return out

LH, LV, RH, RV = 0, 1, 2, 3


class VelocityCalculator:
    def __init__(self, max_linear_velocity=0.15, max_angular_velocity=0.3,
                 max_reverse_velocity=0.06, k1=40.0, fz_threshold=10.0,
                 release_newtons=8.0, fx_deadzone=15.0, reverse_deadzone=20.0,
                 crosstalk_l=0.10, crosstalk_r=0.54, turn_deadzone=15.0,
                 turn_gain=0.005, touchdown_hold=0.5, allow_turn_in_place=0.0,
                 wheel_radius=0.1175, resting_range_newtons=5.0,
                 stabilization_duration=0.5, **_unused):
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.max_reverse_velocity = max_reverse_velocity
        self.k1 = k1
        self.fz_threshold = fz_threshold
        self.release_newtons = min(release_newtons, fz_threshold)
        self.fx_deadzone = fx_deadzone
        self.reverse_deadzone = reverse_deadzone
        self.crosstalk_l, self.crosstalk_r = crosstalk_l, crosstalk_r
        self.turn_deadzone, self.turn_gain = turn_deadzone, turn_gain
        self.touchdown_hold = touchdown_hold
        self.allow_turn_in_place = bool(allow_turn_in_place)
        self.wheel_radius = wheel_radius
        self.resting_range_newtons = resting_range_newtons
        self.stabilization_duration = stabilization_duration
        self.clock = time.monotonic
        self.dynamic_threshold = np.zeros(4)
        self.is_initialized = False
        self.engaged = False
        self.touchdown_start = None
        self.touchdown_samples = []
        self.posture = None
        self.resting_state_detected = False
        self.resting_state_timer_start = None
        self.history = []
        self.recent_readings = []
        self.filtered_values = np.zeros(4)
        self.forward_sensitivity = 1.0
        self.backward_sensitivity = 1.0
        self._settings_mtime = None
        self._apply_settings()

    def _apply_settings(self):
        try:
            mtime = os.path.getmtime(SETTINGS_FILE)
        except OSError:
            mtime = None
        if mtime is not None and mtime == self._settings_mtime:
            return
        s = _read_settings()
        try:
            self._settings_mtime = os.path.getmtime(SETTINGS_FILE)
        except OSError:
            pass
        if not s:
            return
        if "weight_to_start" in s:
            self.fz_threshold = max(0.2, s["weight_to_start"]) * LB
            self.release_newtons = 0.8 * self.fz_threshold
        if "hold_still_seconds" in s:
            self.touchdown_hold = max(0.1, s["hold_still_seconds"])
        if "lean_to_go_forward" in s:
            self.fx_deadzone = max(0.0, s["lean_to_go_forward"]) * LB
        if "forward_sensitivity" in s:
            self.forward_sensitivity = max(0.05, s["forward_sensitivity"])
        if "forward_top_speed" in s:
            self.max_linear_velocity = min(max(0.0, s["forward_top_speed"]), 0.3)
        if "pull_to_go_backward" in s:
            self.reverse_deadzone = max(0.0, s["pull_to_go_backward"]) * LB
        if "backward_sensitivity" in s:
            self.backward_sensitivity = max(0.05, s["backward_sensitivity"])
        if "backward_top_speed" in s:
            self.max_reverse_velocity = min(max(0.0, s["backward_top_speed"]), 0.15)
        if "weight_shift_to_turn" in s:
            self.turn_deadzone = max(0.0, s["weight_shift_to_turn"]) * LB
        if "turn_sensitivity" in s:
            self.turn_gain = 0.005 * max(0.05, s["turn_sensitivity"])
        if "turn_top_speed" in s:
            self.max_angular_velocity = min(max(0.0, s["turn_top_speed"]), 0.5)
        if "turn_in_place" in s:
            self.allow_turn_in_place = bool(s["turn_in_place"])
        if "left_crosstalk" in s:
            self.crosstalk_l = s["left_crosstalk"]
        if "right_crosstalk" in s:
            self.crosstalk_r = s["right_crosstalk"]
        if "stopping_decel" in s:
            self.stopping_decel = max(0.05, s["stopping_decel"])
        if 'weight_shift_guard' in s:
            self.shift_guard_n = max(0.0, s['weight_shift_guard']) * LB
        if 'speed_up_rate' in s:
            self.speed_up_rate = max(0.05, s['speed_up_rate'])
        if 'reverse_pause' in s:
            self.reverse_pause = max(0.0, s['reverse_pause'])
        if 'creep_guard_seconds' in s:
            self.creep_guard_s = max(0.0, s['creep_guard_seconds'])
        if 'both_handles_fraction' in s:
            self.both_fraction = max(0.0, s['both_handles_fraction'])
        if 'both_handles_turn' in s:
            self.both_turn = min(1.0, max(0.0, s['both_handles_turn']))
        if 'single_side_follow' in s:
            self.single_follow = min(1.0, max(0.0, s['single_side_follow']))
        if 'spin_strength' in s:
            self.spin_strength = max(0.0, s['spin_strength'])
        for key, attr, scale in (("per_side_control", "per_side", None),
                                 ("left_push_to_move", "ps_push_l", LB),
                                 ("right_push_to_move", "ps_push_r", LB),
                                 ("left_pull_to_reverse", "ps_pull_l", LB),
                                 ("right_pull_to_reverse", "ps_pull_r", LB),
                                 ("left_sensitivity", "ps_sens_l", None),
                                 ("right_sensitivity", "ps_sens_r", None),
                                 ("wheel_track", "ps_track", None)):
            if key in s:
                setattr(self, attr, s[key] * scale if scale else s[key])
        if 'ready_steadiness' in s:
            self.steady_band = max(1.0, s['ready_steadiness']) * LB
        if 'ready_lean_limit' in s:
            self.neutral_limit = max(2.0, s['ready_lean_limit']) * LB
        if 'spin_while_moving' in s:
            self.spin_while_moving = bool(s['spin_while_moving'])
        if "turn_by_twist" in s:
            self.turn_by_twist = bool(s["turn_by_twist"])
        if "turn_by_weight_shift" in s:
            self.turn_by_weight_shift = bool(s["turn_by_weight_shift"])
        if "left_twist_force" in s:
            self.twist_left_n = max(1.0, s["left_twist_force"]) * LB
        if "right_twist_force" in s:
            self.twist_right_n = max(1.0, s["right_twist_force"]) * LB
        print("[walker_settings] loaded: start %.1f lb, forward lean %.1f lb, "
              "pull %.1f lb, top %.2f / reverse %.2f m/s"
              % (self.fz_threshold / LB, self.fx_deadzone / LB,
                 self.reverse_deadzone / LB, self.max_linear_velocity,
                 self.max_reverse_velocity))

    def update_recent_readings(self, current_readings, max_recent=25, **_unused):
        x = np.asarray(current_readings, dtype=np.float64) - self.dynamic_threshold
        self.history.append(x)
        if len(self.history) > 3:
            self.history.pop(0)
        h = self.history
        self.filtered_values = (0.7 * h[2] + 0.2 * h[1] + 0.1 * h[0]) if len(h) == 3 else h[-1].copy()
        self.recent_readings.append(np.asarray(current_readings, dtype=np.float64))
        if len(self.recent_readings) > max_recent:
            self.recent_readings.pop(0)
        self._update_presence()

    def _update_presence(self):
        f = self.filtered_values
        if not self.engaged:
            self._apply_settings()
        lim = self.release_newtons if self.engaged else self.fz_threshold
        present = f[LV] >= lim and f[RV] >= lim
        now = self.clock()
        if present and not self.engaged:
            self.touchdown_start = now
            self.touchdown_samples = []
            self.posture = None
        if not present and self.engaged:
            print("[walker] arms off - stopped", flush=True)
        if present and not self.engaged:
            print("[walker] arms on - hold still...", flush=True)
        if not present:
            self.touchdown_start = None
            self.touchdown_samples = []
            self.posture = None
        self.engaged = present
        if present and self.posture is None:
            self.touchdown_samples.append((now, f.copy()))
            self.touchdown_samples = [x for x in self.touchdown_samples
                                      if now - x[0] <= self.touchdown_hold]
            if now - self.touchdown_start >= self.touchdown_hold:
                w = np.array([x[1] for x in self.touchdown_samples])
                hsum = w[:, LH] + w[:, RH]
                steady_band = getattr(self, "steady_band", 10.0)
                neutral_limit = getattr(self, "neutral_limit", 45.0)
                if (np.ptp(w[:, LV]) < steady_band and np.ptp(w[:, RV]) < steady_band
                        and np.ptp(hsum) < steady_band
                        and abs(hsum.mean()) <= neutral_limit):
                    self.posture = w.mean(axis=0)
                    print("[walker] READY - lean to go forward, pull to go back", flush=True)
                elif now - getattr(self, '_why_t', 0.0) > 1.5:
                    self._why_t = now
                    why = []
                    if np.ptp(w[:, LV]) >= steady_band or np.ptp(w[:, RV]) >= steady_band:
                        why.append('arms not steady (L %.1f / R %.1f lb wobble, limit %.1f)' % (np.ptp(w[:, LV]) / LB, np.ptp(w[:, RV]) / LB, steady_band / LB))
                    if np.ptp(hsum) >= steady_band:
                        why.append('handles moving (%.1f lb, limit %.1f)' % (np.ptp(hsum) / LB, steady_band / LB))
                    if abs(hsum.mean()) > neutral_limit:
                        why.append('pushing/pulling the handles (%.1f lb, limit %.1f)' % (hsum.mean() / LB, neutral_limit / LB))
                    print('[walker] not READY yet: ' + '; '.join(why), flush=True)

    def check_for_resting_state(self, current_time):
        f = self.filtered_values
        if max(abs(f[LV]), abs(f[RV])) >= self.resting_range_newtons:
            self.resting_state_timer_start = None
            self.resting_state_detected = False
        elif self.resting_state_timer_start is None:
            self.resting_state_timer_start = current_time
        elif current_time - self.resting_state_timer_start >= self.stabilization_duration:
            self.resting_state_detected = True

    def calculate_initial_threshold(self, initial_readings):
        readings = [r for r in initial_readings if len(r) == 4]
        window = readings[int(len(readings) * 2 / 3):]
        if window:
            self.dynamic_threshold = np.mean(window, axis=0)
            self.is_initialized = True

    def _ready(self):
        if not (self.is_initialized and self.engaged and self.posture is not None):
            return False
        f, p = self.filtered_values, self.posture
        ratio = getattr(self, "support_ratio", 0.25)
        return f[LV] >= ratio * p[LV] and f[RV] >= ratio * p[RV]

    def lean_force(self):
        d = self.filtered_values - self.posture
        return (d[LH] + d[RH]) - self.crosstalk_l * d[LV] - self.crosstalk_r * d[RV]

    def _side_speed(self, d, push, pull, sens):
        if d > push:
            return min(sens * self.wheel_radius * (d - push) / self.k1, self.max_linear_velocity)
        if d < -pull:
            return max(sens * self.wheel_radius * (d + pull) / self.k1, -self.max_reverse_velocity)
        return 0.0

    def _per_side(self):
        now = self.clock()
        if getattr(self, "_ps_time", None) == now:
            return self._ps_out
        out = (0.0, 0.0)
        if self._ready():
            d = self.filtered_values - self.posture
            # Creep guard: an armrest that settles slightly forward of centre looks like a steady push.
            # If a side's push stays perfectly steady, that much push slowly stops counting. Pulling is
            # unaffected, and the allowance shrinks at once when the push eases off.
            if getattr(self, '_cg_posture', None) is not self.posture:
                self._cg, self._cg_posture, self._cg_t = {LH: [0.0, d[LH], now], RH: [0.0, d[RH], now]}, self.posture, now
            cg_dt, self._cg_t = min(max(now - self._cg_t, 0.0), 0.1), now
            e = d.copy()
            for ch in (LH, RH):
                o, ref, t0 = self._cg[ch]
                if abs(d[ch] - ref) > 3.0:
                    ref, t0 = d[ch], now
                o = min(o, max(d[ch], 0.0))
                hold = getattr(self, 'creep_guard_s', 1.5)
                if hold > 0 and now - t0 >= hold and d[ch] > o:
                    o = min(d[ch], o + 15.0 * cg_dt)
                self._cg[ch] = [o, ref, t0]
                if d[ch] > 0:
                    e[ch] = d[ch] - o
            vl = self._side_speed(e[LH], getattr(self, "ps_push_l", 8.0), getattr(self, "ps_pull_l", 12.0),
                                  getattr(self, "ps_sens_l", 2.4))
            vr = self._side_speed(e[RH], getattr(self, "ps_push_r", 20.0), getattr(self, "ps_pull_r", 30.0),
                                  getattr(self, "ps_sens_r", 2.0))
            # Both-handles mode: when one handle is clearly pushing (or pulling) and the other handle
            # pushes (pulls) the same way even lightly, drive both wheels together instead of pivoting
            # on one stopped wheel (that scrubs the tyre and grinds). Leaning on one arm never counts.
            bf = getattr(self, 'both_fraction', 0.35)
            bt = getattr(self, 'both_turn', 0.3)
            g0 = getattr(self, 'shift_guard_n', 30.0)
            shifting = g0 > 0 and ((d[LV] > g0 and d[RV] < -g0) or (d[RV] > g0 and d[LV] < -g0))
            if bf > 0 and not shifting:
                fwd = (vl > 0 or vr > 0) and e[LH] > bf * getattr(self, 'ps_push_l', 8.0) and e[RH] > bf * getattr(self, 'ps_push_r', 20.0)
                rev = (vl < 0 or vr < 0) and e[LH] < -bf * getattr(self, 'ps_pull_l', 12.0) and e[RH] < -bf * getattr(self, 'ps_pull_r', 30.0)
                if fwd or rev:
                    sp = max(vl, vr) if fwd else min(vl, vr)
                    vl, vr = sp - bt * (sp - vl), sp - bt * (sp - vr)
            # No spinning while moving: a wheel asked to go against the direction of travel stops and
            # trails instead (the user walking forward must never be braked by one wheel reversing).
            if not getattr(self, 'spin_while_moving', False) and vl * vr < 0:
                _pl, _pr = getattr(self, '_ramp_wheels', (0.0, 0.0))
                _travel = _pl + _pr
                if abs(_travel) > 0.04:
                    if np.sign(vl) != np.sign(_travel):
                        vl = 0.0
                    else:
                        vr = 0.0
            # No fighting: one wheel forward and the other backward only when BOTH handles clearly ask for it.
            # A weak opposite reading on one side (sensor drift) is ignored, so that wheel follows instead
            # of braking hard against the user's push.
            ss = getattr(self, 'spin_strength', 2.0)
            if ss > 0 and vl * vr < 0:
                def _strength(v, f, push, pull):
                    return abs(f) / max(push if v > 0 else pull, 1e-6)
                kl = _strength(vl, e[LH], getattr(self, 'ps_push_l', 8.0), getattr(self, 'ps_pull_l', 12.0))
                kr = _strength(vr, e[RH], getattr(self, 'ps_push_r', 20.0), getattr(self, 'ps_pull_r', 30.0))
                if kl < ss or kr < ss:
                    if kl <= kr:
                        vl = 0.0
                    else:
                        vr = 0.0
            # Single-handle follow: when only one handle drives, the other wheel turns gently the same way
            # instead of standing still and being dragged round (tyre scrub / grinding) - a smooth arc.
            sf = getattr(self, 'single_follow', 0.35)
            if sf > 0 and not shifting:
                if vl == 0.0 and vr != 0.0:
                    vl = sf * vr
                elif vr == 0.0 and vl != 0.0:
                    vr = sf * vl
            # Weight-shift guard: ignore extra push on the arm the user leans onto.
            g = getattr(self, 'shift_guard_n', 30.0)
            if g > 0:
                if d[LV] > g and d[RV] < -g and vl > max(vr, 0.0):
                    vl = max(vr, 0.0)
                if d[RV] > g and d[LV] < -g and vr > max(vl, 0.0):
                    vr = max(vl, 0.0)
            track = getattr(self, "ps_track", 0.66)
            v = 0.5 * (vl + vr)
            w = (vr - vl) / track
            w = float(np.clip(w, -self.max_angular_velocity, self.max_angular_velocity))
            out = (float(v), w)
        pattern = (int(np.sign(round(out[0], 4))), int(np.sign(round(out[1], 4))))
        if pattern != getattr(self, "_ps_pattern", (0, 0)):
            self._ps_pattern = pattern
            self._ps_since = now
        if pattern != (0, 0) and now - self._ps_since < getattr(self, "confirm_time", 0.2):
            out = (0.0, 0.0)
        track = getattr(self, "ps_track", 0.66)
        tl, tr = out[0] - out[1] * track / 2, out[0] + out[1] * track / 2
        pl, pr = getattr(self, "_ramp_wheels", (0.0, 0.0))
        dt = min(max(now - getattr(self, "_ramp_t", now), 0.0), 0.1)
        step = getattr(self, "stopping_decel", 0.3) * dt
        if not hasattr(self, '_last_dir'):
            self._last_dir, self._stop_t = [0, 0], [-1e9, -1e9]
        def approach(prev, tgt, side):
            # Smooth wheel speed: gentle speed-up and slow-down, and a short pause at zero
            # before changing direction so the gearbox does not clunk or grind.
            up = getattr(self, 'speed_up_rate', 0.3) * dt
            down = getattr(self, 'stopping_decel', 0.3) * dt
            if prev * tgt < 0:
                tgt = 0.0
            if prev == 0.0 and tgt != 0.0:
                last = self._last_dir[side]
                if last != 0 and np.sign(tgt) != last and now - self._stop_t[side] < getattr(self, 'reverse_pause', 0.3):
                    return 0.0
            lim = up if abs(tgt) > abs(prev) else down
            new = prev + max(-lim, min(lim, tgt - prev))
            if new == 0.0 and prev != 0.0:
                self._last_dir[side], self._stop_t[side] = int(np.sign(prev)), now
            return new
        nl, nr = approach(pl, tl, 0), approach(pr, tr, 1)
        self._ramp_wheels, self._ramp_t = (nl, nr), now
        out = (0.5 * (nl + nr), (nr - nl) / track)
        self._ps_time, self._ps_out = now, out
        return out

    def compute_linear_velocity(self):
        if getattr(self, "per_side", True):
            return self._per_side()[0]
        v = self._raw_linear_velocity()
        sgn = int(np.sign(v))
        now = self.clock()
        if sgn != getattr(self, "_cmd_sign", 0):
            self._cmd_sign = sgn
            self._cmd_since = now
        if sgn != 0 and now - self._cmd_since < getattr(self, "confirm_time", 0.2):
            return 0.0
        return v

    def _raw_linear_velocity(self):
        if not self._ready():
            return 0.0
        if self._twist() != 0.0:
            return 0.0
        f = self.lean_force()
        if f > self.fx_deadzone:
            v = self.forward_sensitivity * self.wheel_radius * (f - self.fx_deadzone) / self.k1
            return float(min(v, self.max_linear_velocity))
        if f < -self.reverse_deadzone:
            v = self.backward_sensitivity * self.wheel_radius * (f + self.reverse_deadzone) / self.k1
            return float(max(v, -self.max_reverse_velocity))
        return 0.0

    def _twist(self):
        if not getattr(self, "turn_by_twist", True) or not self._ready():
            self._twisting = False
            return 0.0
        d = self.filtered_values - self.posture
        tl = getattr(self, "twist_left_n", 10.0)
        tr = getattr(self, "twist_right_n", 25.0)
        k = 0.6 if getattr(self, "_twisting", False) else 1.0
        if d[RH] > k * tr and d[LH] < -k * tl:
            sgn = 1.0
        elif d[RH] < -k * tr and d[LH] > k * tl:
            sgn = -1.0
        else:
            self._twisting = False
            return 0.0
        self._twisting = True
        strength = min(abs(d[RH]) / tr, abs(d[LH]) / tl)
        return sgn * float(np.clip(0.3 + 0.35 * (strength - 1.0), 0.3, 1.0))

    def _raw_angular_velocity(self):
        if not self._ready():
            return 0.0
        tw = self._twist()
        if tw != 0.0:
            return tw * self.max_angular_velocity
        if not getattr(self, "turn_by_weight_shift", False):
            return 0.0
        if not self.allow_turn_in_place and self.compute_linear_velocity() == 0.0:
            return 0.0
        d = self.filtered_values - self.posture
        t = d[RV] - d[LV]
        if abs(t) <= self.turn_deadzone:
            return 0.0
        w = self.turn_gain * (abs(t) - self.turn_deadzone) * np.sign(t)
        return float(np.clip(w, -self.max_angular_velocity, self.max_angular_velocity))

    def compute_angular_velocity(self):
        if getattr(self, "per_side", True):
            return self._per_side()[1]
        w = self._raw_angular_velocity()
        sgn = int(np.sign(w))
        now = self.clock()
        if sgn != getattr(self, "_turn_sign", 0):
            self._turn_sign = sgn
            self._turn_since = now
        if sgn != 0 and now - self._turn_since < getattr(self, "confirm_time", 0.2):
            return 0.0
        return w
