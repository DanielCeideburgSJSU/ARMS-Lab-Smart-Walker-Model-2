import os, sys
p = os.path.expanduser(os.environ.get("VC", "~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py"))
L = open(p).read().split("\n")
if any("single_follow" in x for x in L):
    print("ALREADY PATCHED"); raise SystemExit
if not any("both_fraction" in x for x in L):
    print("RUN patch_together.py FIRST"); raise SystemExit
I = " " * 4
def indent(x):
    return x[:len(x) - len(x.lstrip())]
def find(text, start=0):
    return [k for k in range(start, len(L)) if text in L[k]][0]
k = find("self.both_turn = min(1.0")
b = indent(L[k]); c = b[:-4]
L[k + 1:k + 1] = [c + "if 'single_side_follow' in s:", b + "self.single_follow = min(1.0, max(0.0, s['single_side_follow']))"]
ps = find("def _per_side(self):")
k = find("# Weight-shift guard", ps)
a = indent(L[k])
F = [(0, "# Single-handle follow: when only one handle drives, the other wheel turns gently the same way"),
     (0, "# instead of standing still and being dragged round (tyre scrub / grinding) - a smooth arc."),
     (0, "sf = getattr(self, 'single_follow', 0.35)"),
     (0, "if sf > 0 and not shifting:"),
     (1, "if vl == 0.0 and vr != 0.0:"),
     (2, "vl = sf * vr"),
     (1, "elif vr == 0.0 and vl != 0.0:"),
     (2, "vr = sf * vl")]
L[k:k] = [a + I * n + t for n, t in F]
s = "\n".join(L)
compile(s, p, "exec")
open(p, "w").write(s)
print("PATCHED OK")
