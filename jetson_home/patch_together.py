import os, sys
p = os.path.expanduser(os.environ.get("VC", "~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py"))
L = open(p).read().split("\n")
if any("both_fraction" in x for x in L):
    print("ALREADY PATCHED"); raise SystemExit
if not any("creep_guard_s" in x for x in L):
    print("RUN patch_smooth.py FIRST"); raise SystemExit
I = " " * 4
def indent(x):
    return x[:len(x) - len(x.lstrip())]
def find(text, start=0):
    return [k for k in range(start, len(L)) if text in L[k]][0]
k = find("self.creep_guard_s = max(0.0")
b = indent(L[k]); c = b[:-4]
L[k + 1:k + 1] = [c + "if 'both_handles_fraction' in s:", b + "self.both_fraction = max(0.0, s['both_handles_fraction'])",
                  c + "if 'both_handles_turn' in s:", b + "self.both_turn = min(1.0, max(0.0, s['both_handles_turn']))"]
ps = find("def _per_side(self):")
k = find("# Weight-shift guard", ps)
a = indent(L[k])
B = [(0, "# Both-handles mode: when one handle is clearly pushing (or pulling) and the other handle"),
     (0, "# pushes (pulls) the same way even lightly, drive both wheels together instead of pivoting"),
     (0, "# on one stopped wheel (that scrubs the tyre and grinds). Leaning on one arm never counts."),
     (0, "bf = getattr(self, 'both_fraction', 0.35)"),
     (0, "bt = getattr(self, 'both_turn', 0.3)"),
     (0, "g0 = getattr(self, 'shift_guard_n', 30.0)"),
     (0, "shifting = g0 > 0 and ((d[LV] > g0 and d[RV] < -g0) or (d[RV] > g0 and d[LV] < -g0))"),
     (0, "if bf > 0 and not shifting:"),
     (1, "fwd = (vl > 0 or vr > 0) and e[LH] > bf * getattr(self, 'ps_push_l', 8.0) and e[RH] > bf * getattr(self, 'ps_push_r', 20.0)"),
     (1, "rev = (vl < 0 or vr < 0) and e[LH] < -bf * getattr(self, 'ps_pull_l', 12.0) and e[RH] < -bf * getattr(self, 'ps_pull_r', 30.0)"),
     (1, "if fwd or rev:"),
     (2, "sp = max(vl, vr) if fwd else min(vl, vr)"),
     (2, "vl, vr = sp - bt * (sp - vl), sp - bt * (sp - vr)")]
L[k:k] = [a + I * n + t for n, t in B]
s = "\n".join(L)
compile(s, p, "exec")
open(p, "w").write(s)
print("PATCHED OK")
