import os
p = os.path.expanduser(os.environ.get("VC", "~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py"))
L = open(p).read().split("\n")
if any("speed_up_rate" in x for x in L):
    print("ALREADY PATCHED"); raise SystemExit
if not any("shift_guard_n" in x for x in L):
    print("RUN patch_guard.py FIRST"); raise SystemExit
I = " " * 4
def indent(x):
    return x[:len(x) - len(x.lstrip())]
def find(text, start=0):
    return [k for k in range(start, len(L)) if text in L[k]][0]
k = find("self.shift_guard_n = max(0.0")
b = indent(L[k]); c = b[:-4]
L[k + 1:k + 1] = [c + "if 'speed_up_rate' in s:", b + "self.speed_up_rate = max(0.05, s['speed_up_rate'])",
                  c + "if 'reverse_pause' in s:", b + "self.reverse_pause = max(0.0, s['reverse_pause'])",
                  c + "if 'creep_guard_seconds' in s:", b + "self.creep_guard_s = max(0.0, s['creep_guard_seconds'])"]
ps = find("def _per_side(self):")
k = find("d = self.filtered_values - self.posture", ps)
a = indent(L[k])
C = [(0, "# Creep guard: an armrest that settles slightly forward of centre looks like a steady push."),
     (0, "# If a side's push stays perfectly steady, that much push slowly stops counting. Pulling is"),
     (0, "# unaffected, and the allowance shrinks at once when the push eases off."),
     (0, "if getattr(self, '_cg_posture', None) is not self.posture:"),
     (1, "self._cg, self._cg_posture, self._cg_t = {LH: [0.0, d[LH], now], RH: [0.0, d[RH], now]}, self.posture, now"),
     (0, "cg_dt, self._cg_t = min(max(now - self._cg_t, 0.0), 0.1), now"),
     (0, "e = d.copy()"),
     (0, "for ch in (LH, RH):"),
     (1, "o, ref, t0 = self._cg[ch]"),
     (1, "if abs(d[ch] - ref) > 3.0:"),
     (2, "ref, t0 = d[ch], now"),
     (1, "o = min(o, max(d[ch], 0.0))"),
     (1, "hold = getattr(self, 'creep_guard_s', 1.5)"),
     (1, "if hold > 0 and now - t0 >= hold and d[ch] > o:"),
     (2, "o = min(d[ch], o + 15.0 * cg_dt)"),
     (1, "self._cg[ch] = [o, ref, t0]"),
     (1, "if d[ch] > 0:"),
     (2, "e[ch] = d[ch] - o")]
L[k + 1:k + 1] = [a + I * n + t for n, t in C]
k = find("_side_speed(d[LH]", ps); L[k] = L[k].replace("_side_speed(d[LH]", "_side_speed(e[LH]")
k = find("_side_speed(d[RH]", ps); L[k] = L[k].replace("_side_speed(d[RH]", "_side_speed(e[RH]")
k = find("def approach(prev, tgt):", ps)
e = find("nl, nr = approach(pl, tl), approach(pr, tr)", k)
a = indent(L[k])
A = [(0, "if not hasattr(self, '_last_dir'):"),
     (1, "self._last_dir, self._stop_t = [0, 0], [-1e9, -1e9]"),
     (0, "def approach(prev, tgt, side):"),
     (1, "# Smooth wheel speed: gentle speed-up and slow-down, and a short pause at zero"),
     (1, "# before changing direction so the gearbox does not clunk or grind."),
     (1, "up = getattr(self, 'speed_up_rate', 0.3) * dt"),
     (1, "down = getattr(self, 'stopping_decel', 0.3) * dt"),
     (1, "if prev * tgt < 0:"),
     (2, "tgt = 0.0"),
     (1, "if prev == 0.0 and tgt != 0.0:"),
     (2, "last = self._last_dir[side]"),
     (2, "if last != 0 and np.sign(tgt) != last and now - self._stop_t[side] < getattr(self, 'reverse_pause', 0.3):"),
     (3, "return 0.0"),
     (1, "lim = up if abs(tgt) > abs(prev) else down"),
     (1, "new = prev + max(-lim, min(lim, tgt - prev))"),
     (1, "if new == 0.0 and prev != 0.0:"),
     (2, "self._last_dir[side], self._stop_t[side] = int(np.sign(prev)), now"),
     (1, "return new"),
     (0, "nl, nr = approach(pl, tl, 0), approach(pr, tr, 1)")]
L[k:e + 1] = [a + I * n + t for n, t in A]
s = "\n".join(L)
compile(s, p, "exec")
open(p, "w").write(s)
print("PATCHED OK")
