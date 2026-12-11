import os
p = os.path.expanduser("~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py")
s = open(p).read()
if "stopping_decel" in s:
    print("ALREADY PATCHED"); raise SystemExit
if "_per_side(" not in s:
    print("RUN patch_perside.py FIRST"); raise SystemExit
old1 = """        if "right_crosstalk" in s:
            self.crosstalk_r = s["right_crosstalk"]
"""
new1 = old1 + """        if "stopping_decel" in s:
            self.stopping_decel = max(0.05, s["stopping_decel"])
"""
old2 = """        self._ps_time, self._ps_out = now, out
        return out
"""
new2 = """        track = getattr(self, "ps_track", 0.66)
        tl, tr = out[0] - out[1] * track / 2, out[0] + out[1] * track / 2
        pl, pr = getattr(self, "_ramp_wheels", (0.0, 0.0))
        dt = min(max(now - getattr(self, "_ramp_t", now), 0.0), 0.1)
        step = getattr(self, "stopping_decel", 0.3) * dt
        def approach(prev, tgt):
            if prev * tgt > 0 and abs(tgt) >= abs(prev):
                return tgt
            if abs(tgt - prev) <= step:
                return tgt
            return prev + step * (1.0 if tgt > prev else -1.0)
        nl, nr = approach(pl, tl), approach(pr, tr)
        self._ramp_wheels, self._ramp_t = (nl, nr), now
        out = (0.5 * (nl + nr), (nr - nl) / track)
        self._ps_time, self._ps_out = now, out
        return out
"""
for o, n in ((old1, new1), (old2, new2)):
    assert o in s, "pattern not found: " + o.strip().splitlines()[0]
    s = s.replace(o, n, 1)
open(p, "w").write(s)
print("PATCHED OK")
