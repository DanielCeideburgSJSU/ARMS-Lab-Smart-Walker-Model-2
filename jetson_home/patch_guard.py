import os
p = os.path.expanduser(os.environ.get("VC", "~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py"))
L = open(p).read().split("\n")
if any("shift_guard_n" in x for x in L):
    print("ALREADY PATCHED"); raise SystemExit
I = " " * 4
def indent(x):
    return x[:len(x) - len(x.lstrip())]
i = [k for k, x in enumerate(L) if "_side_speed(d[RH]" in x][0]
j = [k for k in range(i, i + 4) if "ps_sens_r" in L[k]][0]
a = indent(L[i])
G = [(0, "# Weight-shift guard: ignore extra push on the arm the user leans onto."),
     (0, "g = getattr(self, 'shift_guard_n', 30.0)"),
     (0, "if g > 0:"),
     (1, "if d[LV] > g and d[RV] < -g and vl > max(vr, 0.0):"),
     (2, "vl = max(vr, 0.0)"),
     (1, "if d[RV] > g and d[LV] < -g and vr > max(vl, 0.0):"),
     (2, "vr = max(vl, 0.0)")]
L[j + 1:j + 1] = [a + I * n + t for n, t in G]
k = [k for k, x in enumerate(L) if "self.stopping_decel = max(0.05" in x][0]
b = indent(L[k])
L[k + 1:k + 1] = [b[:-4] + "if 'weight_shift_guard' in s:",
                  b + "self.shift_guard_n = max(0.0, s['weight_shift_guard']) * LB"]
s = "\n".join(L)
compile(s, p, "exec")
open(p, "w").write(s)
print("PATCHED OK")
i = [k for k, x in enumerate(L) if "_side_speed(d[RH]" in x][0]
print("\n".join(L[i:i + 9]))
