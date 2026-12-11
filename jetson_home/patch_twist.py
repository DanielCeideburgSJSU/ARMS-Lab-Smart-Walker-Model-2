import os
p = os.path.expanduser("~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py")
s = open(p).read()
if "_twist(" in s:
    print("ALREADY PATCHED"); raise SystemExit
if "neutral_limit" not in s:
    print("RUN patch_safety.py FIRST"); raise SystemExit
old1 = """        if "right_crosstalk" in s:
            self.crosstalk_r = s["right_crosstalk"]
"""
new1 = old1 + """        if "turn_by_twist" in s:
            self.turn_by_twist = bool(s["turn_by_twist"])
        if "turn_by_weight_shift" in s:
            self.turn_by_weight_shift = bool(s["turn_by_weight_shift"])
        if "left_twist_force" in s:
            self.twist_left_n = max(1.0, s["left_twist_force"]) * LB
        if "right_twist_force" in s:
            self.twist_right_n = max(1.0, s["right_twist_force"]) * LB
"""
old2 = """    def _raw_linear_velocity(self):
        if not self._ready():
            return 0.0
"""
new2 = old2 + """        if self._twist() != 0.0:
            return 0.0
"""
new3 = '''    def _twist(self):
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
        w = self._raw_angular_velocity()
        sgn = int(np.sign(w))
        now = self.clock()
        if sgn != getattr(self, "_turn_sign", 0):
            self._turn_sign = sgn
            self._turn_since = now
        if sgn != 0 and now - self._turn_since < getattr(self, "confirm_time", 0.2):
            return 0.0
        return w
'''
for o, n in ((old1, new1), (old2, new2)):
    assert o in s, "pattern not found: " + o.strip().splitlines()[0]
    s = s.replace(o, n, 1)
i = s.index("    def compute_angular_velocity(self):")
j = s.index("return float(np.clip(w, -self.max_angular_velocity, self.max_angular_velocity))", i)
j = s.index("\n", j) + 1
s = s[:i] + new3 + s[j:]
open(p, "w").write(s)
print("PATCHED OK")
