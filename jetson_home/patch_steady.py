import os
p = os.path.expanduser("~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py")
s = open(p).read()
if "steady_band" in s:
    print("ALREADY PATCHED"); raise SystemExit
old = """            self.touchdown_samples.append(f.copy())
            if now - self.touchdown_start >= self.touchdown_hold:
                self.posture = np.mean(self.touchdown_samples, axis=0)"""
new = """            self.touchdown_samples.append((now, f.copy()))
            self.touchdown_samples = [x for x in self.touchdown_samples
                                      if now - x[0] <= self.touchdown_hold]
            if now - self.touchdown_start >= self.touchdown_hold:
                w = np.array([x[1] for x in self.touchdown_samples])
                hsum = w[:, LH] + w[:, RH]
                steady_band = getattr(self, "steady_band", 10.0)
                if (np.ptp(w[:, LV]) < steady_band and np.ptp(w[:, RV]) < steady_band
                        and np.ptp(hsum) < steady_band):
                    self.posture = w.mean(axis=0)"""
assert old in s, "pattern not found"
s = s.replace(old, new)
open(p, "w").write(s)
print("PATCHED OK")
