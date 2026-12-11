import os, glob, sys
c = [p for p in glob.glob(os.path.expanduser(os.environ.get("ODOM", "~/ros2_walker/src/control_system/**/wheel_odometry.py")), recursive=True) if "/build/" not in p and "/install/" not in p]
if not c: sys.exit("wheel_odometry.py not found")
p = c[0]; s = open(p).read()
if "publish_map_odom" in s: sys.exit("ALREADY PATCHED: " + p)
a = "        self.declare_parameter('debug',False)\n"
m = 'self.add_frame(frame_id="map",child_frame_id="odom")'
if s.count(a) != 1 or s.count(m) < 2: sys.exit("pattern not found - NOTHING CHANGED")
s = s.replace(a, a + "        self.declare_parameter('publish_map_odom',True)  # False when slam_toolbox provides map->odom\n")
s = s.replace(m, "if self.get_parameter('publish_map_odom').value: " + m)
compile(s, p, "exec"); open(p, "w").write(s); print("PATCHED OK:", p)
