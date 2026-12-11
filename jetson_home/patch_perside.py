import os
p = os.path.expanduser("~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py")
s = open(p).read()
if "_per_side(" in s:
    print("ALREADY PATCHED"); raise SystemExit
if "_twist(" not in s:
    print("RUN patch_twist.py FIRST"); raise SystemExit
old1 = """        if "right_crosstalk" in s:
            self.crosstalk_r = s["right_crosstalk"]
"""
new1 = old1 + """        for key, attr, scale in (("per_side_control", "per_side", None),
                                 ("left_push_to_move", "ps_push_l", LB),
                                 ("right_push_to_move", "ps_push_r", LB),
                                 ("left_pull_to_reverse", "ps_pull_l", LB),
                                 ("right_pull_to_reverse", "ps_pull_r", LB),
                                 ("left_sensitivity", "ps_sens_l", None),
                                 ("right_sensitivity", "ps_sens_r", None),
                                 ("wheel_track", "ps_track", None)):
            if key in s:
                setattr(self, attr, s[key] * scale if scale else s[key])
"""
old2 = """    def compute_linear_velocity(self):
        v = self._raw_linear_velocity()
"""
new2 = '''    def _side_speed(self, d, push, pull, sens):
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
            vl = self._side_speed(d[LH], getattr(self, "ps_push_l", 8.0), getattr(self, "ps_pull_l", 12.0),
                                  getattr(self, "ps_sens_l", 2.4))
            vr = self._side_speed(d[RH], getattr(self, "ps_push_r", 20.0), getattr(self, "ps_pull_r", 30.0),
                                  getattr(self, "ps_sens_r", 2.0))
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
        self._ps_time, self._ps_out = now, out
        return out

''' + old2
old3 = """    def compute_angular_velocity(self):
        w = self._raw_angular_velocity()
"""
new3 = """    def compute_angular_velocity(self):
        if getattr(self, "per_side", True):
            return self._per_side()[1]
        w = self._raw_angular_velocity()
"""
old4 = """    def compute_linear_velocity(self):
        v = self._raw_linear_velocity()
"""
new4 = """    def compute_linear_velocity(self):
        if getattr(self, "per_side", True):
            return self._per_side()[0]
        v = self._raw_linear_velocity()
"""
for o, n in ((old1, new1), (old2, new2), (old3, new3)):
    assert o in s, "pattern not found: " + o.strip().splitlines()[0]
    s = s.replace(o, n, 1)
assert s.count(old4) == 1
s = s.replace(old4, new4, 1)
open(p, "w").write(s)
print("PATCHED OK")
