import os
p = os.path.expanduser("~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py")
s = open(p).read()
if "neutral_limit" in s:
    print("ALREADY PATCHED"); raise SystemExit
if "steady_band" not in s:
    print("RUN patch_steady.py FIRST"); raise SystemExit
old1 = """                if (np.ptp(w[:, LV]) < steady_band and np.ptp(w[:, RV]) < steady_band
                        and np.ptp(hsum) < steady_band):"""
new1 = """                neutral_limit = getattr(self, "neutral_limit", 45.0)
                if (np.ptp(w[:, LV]) < steady_band and np.ptp(w[:, RV]) < steady_band
                        and np.ptp(hsum) < steady_band
                        and abs(hsum.mean()) <= neutral_limit):"""
old2 = """    def _ready(self):
        return self.is_initialized and self.engaged and self.posture is not None"""
new2 = """    def _ready(self):
        if not (self.is_initialized and self.engaged and self.posture is not None):
            return False
        f, p = self.filtered_values, self.posture
        ratio = getattr(self, "support_ratio", 0.25)
        return f[LV] >= ratio * p[LV] and f[RV] >= ratio * p[RV]"""
old3 = """    def compute_linear_velocity(self):
        if not self._ready():"""
new3 = """    def compute_linear_velocity(self):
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
        if not self._ready():"""
for o, n in ((old1, new1), (old2, new2), (old3, new3)):
    assert o in s, "pattern not found: " + o.strip().splitlines()[0]
    s = s.replace(o, n)
open(p, "w").write(s)
print("PATCHED OK")
