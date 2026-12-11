import os
p = os.path.expanduser("~/ros2_walker/src/force_torque/force_torque/velocity_calculator.py")
s = open(p).read()
if "READY - lean" in s:
    print("ALREADY PATCHED"); raise SystemExit
old1 = """                    self.posture = w.mean(axis=0)"""
new1 = """                    self.posture = w.mean(axis=0)
                    print("[walker] READY - lean to go forward, pull to go back", flush=True)"""
old2 = """        if not present:
            self.touchdown_start = None"""
new2 = """        if not present and self.engaged:
            print("[walker] arms off - stopped", flush=True)
        if present and not self.engaged:
            print("[walker] arms on - hold still...", flush=True)
        if not present:
            self.touchdown_start = None"""
for o, n in ((old1, new1), (old2, new2)):
    assert o in s, "pattern not found: " + o.strip().splitlines()[0]
    s = s.replace(o, n, 1)
open(p, "w").write(s)
print("PATCHED OK")
