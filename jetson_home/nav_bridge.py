#!/usr/bin/env python3
"""nav_bridge: route Felix's path-following controller through the obstacle guard,
and back the walker away from a wall when the guard has it stuck.

Felix's walker_controller publishes wheel speeds (rad/s) straight to
left/right_wheel_velocity, which would bypass ~/obstacle_guard.py. In
walker_nav.launch.py its outputs are remapped to /nav_left_wheel_velocity and
/nav_right_wheel_velocity. This node turns them back into a Twist on
/input_twist, so the normal chain is used:

  walker_controller -> nav_bridge -> /input_twist -> obstacle_guard
      -> /input_twist_safe -> cmd_vel_to_wheels -> left/right_wheel_velocity

Safety on top of the guard:
  * speed caps (forward, reverse, turn) and acceleration limits
  * if the controller goes quiet for `stale_timeout` s, output 0 at once
  * publishes 0 on exit

AUTO BACK-UP (navigation mode only; handle mode is not affected)
  When the controller wants to move but the guard has held the walker at a
  standstill for `stuck_time` s (wall ahead / beside the front), the bridge:
    1. BACKING: reverses `backup_distance` m at `backup_speed` m/s, turning at
       `backup_turn` rad/s the way the controller wanted to turn (a reverse arc
       that swings the front toward the goal direction);
    2. TURNING: turns on the spot the same way until the controller's own
       command says it is lined up (wants forward, little turn), the guard
       blocks the turn, or `align_timeout` s pass;
    3. PAUSE: waits `pause_after_backup` s, then hands control back.
  (Before 2026-11-24 it backed straight and handed back at once, so the
  controller re-tried the same blocked turn and drove back to where it began.)

KEYBOARD OVERRIDE (2026-11-24)
  `python3 ~/keyboard_drive.py --nav` publishes a Twist on /keyboard_twist while
  arrow keys are held. Any held key takes over from the path controller at once
  (and cancels a back-up in progress); the commands still go through the speed
  caps, ramps and the obstacle guard. `manual_hold` s after the last key is
  released, the path controller takes over again and carries on to the goal
  (from wherever the walker now is). Manual reverse is capped at `manual_reverse`.
  The LiDAR cannot see behind the walker, so it ONLY backs up when:
    - both vertical handle cells (LV, RV on /force_reading) read below
      `handles_free_max_n` newtons, i.e. nobody is holding the handles, and
      handle data is fresh (no data = no back-up);
    - the LiDAR scan is fresh;
    - it has backed up fewer than `max_backups` times for this goal.
  A grab of either handle during the back-up stops it at once.
  After `max_backups` tries it stops and waits for a new goal.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, Float32MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def step_toward(cur, target, max_up, max_down):
    """Move cur toward target; speeding up (|v| growing) uses max_up, slowing max_down."""
    if cur == target:
        return cur
    # Crossing zero: first come down to 0 at the slow-down rate.
    if cur != 0.0 and (target == 0.0 or (target > 0) != (cur > 0)):
        return cur - math.copysign(min(abs(cur), max_down), cur)
    if abs(target) > abs(cur):
        return cur + math.copysign(min(abs(target - cur), max_up), target - cur)
    return cur + math.copysign(min(abs(target - cur), max_down), target - cur)


NORMAL, BACKING, TURNING, PAUSE, GAVE_UP = 'normal', 'backing', 'turning', 'pause', 'gave_up'


class NavBridge(Node):
    def __init__(self):
        super().__init__('nav_bridge')
        self.declare_parameter('wheel_radius', 0.1175)   # m (wheel diameter 0.235)
        self.declare_parameter('walker_width', 0.660)    # m (track)
        self.declare_parameter('max_forward', 0.15)      # m/s
        self.declare_parameter('max_reverse', 0.05)      # m/s (LiDAR can't see behind)
        self.declare_parameter('max_turn', 0.30)         # rad/s
        self.declare_parameter('speed_up_rate', 0.25)    # m/s^2
        self.declare_parameter('slow_down_rate', 0.30)   # m/s^2
        self.declare_parameter('turn_rate', 0.60)        # rad/s^2
        self.declare_parameter('stale_timeout', 0.3)     # s
        self.declare_parameter('rate_hz', 20.0)
        # auto back-up
        self.declare_parameter('auto_backup', True)
        self.declare_parameter('stuck_time', 2.0)          # s held still by the guard
        self.declare_parameter('backup_distance', 0.30)    # m
        self.declare_parameter('backup_speed', 0.06)       # m/s (handle-mode reverse cap)
        self.declare_parameter('backup_turn', 0.20)        # rad/s while reversing (0 = straight back)
        self.declare_parameter('align_turn', 0.25)         # rad/s turning on the spot after backing
        self.declare_parameter('align_timeout', 8.0)       # s max for that turn
        self.declare_parameter('pause_after_backup', 1.0)  # s
        self.declare_parameter('max_backups', 3)           # per goal
        self.declare_parameter('handles_free_max_n', 20.0) # N on LV / RV
        self.declare_parameter('force_topic', '/force_reading')
        # keyboard override
        self.declare_parameter('manual_hold', 1.0)         # s after keys released before the planner resumes
        self.declare_parameter('manual_reverse', 0.06)     # m/s reverse cap for keyboard driving

        p = lambda n: self.get_parameter(n).value
        self.r, self.width = p('wheel_radius'), p('walker_width')
        self.max_fwd, self.max_rev, self.max_turn = p('max_forward'), p('max_reverse'), p('max_turn')
        self.up, self.down, self.turn_acc = p('speed_up_rate'), p('slow_down_rate'), p('turn_rate')
        self.stale_ns = int(p('stale_timeout') * 1e9)
        self.dt = 1.0 / p('rate_hz')
        self.auto_backup = bool(p('auto_backup'))
        self.stuck_ns = int(p('stuck_time') * 1e9)
        self.backup_speed = abs(p('backup_speed'))
        self.backup_ns = int(p('backup_distance') / max(self.backup_speed, 1e-3) * 1e9)
        self.backup_turn = abs(p('backup_turn'))
        self.align_turn = abs(p('align_turn'))
        self.align_ns = int(p('align_timeout') * 1e9)
        self.pause_ns = int(p('pause_after_backup') * 1e9)
        self.max_backups = int(p('max_backups'))
        self.handles_free_n = float(p('handles_free_max_n'))
        self.manual_hold_ns = int(p('manual_hold') * 1e9)
        self.manual_rev = abs(p('manual_reverse'))
        self.kb_v = self.kb_w = 0.0
        self.t_kb = None          # last /keyboard_twist message
        self.t_kb_active = None   # last message with a key held
        self._manual_was = False

        self.wl = self.wr = 0.0
        self.t_l = self.t_r = None
        self.v = self.w = 0.0
        self._was_stale = True

        self.safe_v = self.safe_w = 0.0
        self.t_safe = None
        self.t_scan = None
        self.lv = self.rv = None
        self.t_force = None

        self.state = NORMAL
        self.state_since = 0
        self.stuck_since = None
        self.backups = 0
        self.turn_dir = 0.0          # +1 left, -1 right, 0 straight: which way the controller wants to turn
        self.turn_blocked_since = None
        self._last_note = {}

        self.create_subscription(Float64, '/nav_left_wheel_velocity', self._left, 10)
        self.create_subscription(Float64, '/nav_right_wheel_velocity', self._right, 10)
        self.create_subscription(Twist, '/input_twist_safe', self._safe, 10)
        self.create_subscription(LaserScan, '/scan_filtered', self._scan, qos_profile_sensor_data)
        self.force_topic = p('force_topic')
        self._force_sub = None
        self._force_logged = False
        self.create_timer(1.0, self._connect_force)
        self.create_subscription(Float32MultiArray, '/goal_posture', self._goal, 10)
        self.create_subscription(Twist, '/keyboard_twist', self._keyboard, 10)
        self.pub = self.create_publisher(Twist, '/input_twist', 10)
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'nav_bridge up: fwd<={self.max_fwd} m/s, rev<={self.max_rev} m/s, '
            f'turn<={self.max_turn} rad/s -> /input_twist | auto back-up '
            + (f'ON ({p("backup_distance")} m at {self.backup_speed} m/s, '
               f'only if LV and RV < {self.handles_free_n} N)' if self.auto_backup else 'OFF'))

    # ---- inputs -------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds

    def _left(self, msg):
        self.wl, self.t_l = msg.data, self._now()

    def _right(self, msg):
        self.wr, self.t_r = msg.data, self._now()

    def _safe(self, msg):
        self.safe_v, self.safe_w, self.t_safe = msg.linear.x, msg.angular.z, self._now()

    def _keyboard(self, msg):
        now = self._now()
        v, w = msg.linear.x, msg.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            v = w = 0.0
        self.kb_v, self.kb_w, self.t_kb = v, w, now
        if abs(v) > 1e-3 or abs(w) > 1e-3:
            self.t_kb_active = now

    def _manual(self, now):
        """'drive' while keys are held, 'hold' just after release (stand still), else None."""
        if self.t_kb is None or now - self.t_kb > self.stale_ns:
            return None                                   # keyboard window closed / silent
        if abs(self.kb_v) > 1e-3 or abs(self.kb_w) > 1e-3:
            return 'drive'
        if self.t_kb_active is not None and now - self.t_kb_active < self.manual_hold_ns:
            return 'hold'
        return None

    def _scan(self, _msg):
        self.t_scan = self._now()

    def _connect_force(self):
        """Subscribe to the handle-force topic with whatever type it really has
        (walker_interfaces/HandleForces on this walker, Float32MultiArray on older firmware)."""
        if self._force_sub is not None:
            return
        types = dict(self.get_topic_names_and_types()).get(self.force_topic)
        if not types:
            self._note('force_wait', f'Waiting for {self.force_topic} - auto back-up disabled until it appears.', 10.0)
            return
        t = types[0]
        try:
            if t == 'std_msgs/msg/Float32MultiArray':
                msg_type = Float32MultiArray
            else:
                pkg, _, name = t.split('/')
                msg_type = getattr(__import__(f'{pkg}.msg', fromlist=[name]), name)
        except Exception as e:
            self._note('force_type', f'Cannot load message type {t} ({e}) - auto back-up disabled. '
                                     'Source ~/ros2_walker/install/setup.bash before launching.', 10.0)
            return
        self._force_sub = self.create_subscription(msg_type, self.force_topic, self._force, 10)
        self.get_logger().info(f'Handle forces: {self.force_topic} ({t})')

    @staticmethod
    def _extract_lv_rv(msg):
        """Return (LV, RV) from a 4-cell handle message [LH, LV, RH, RV], or None."""
        fields = msg.get_fields_and_field_types()
        low = {k.lower(): k for k in fields}
        for a, b in (('lv', 'rv'), ('left_vertical', 'right_vertical')):
            if a in low and b in low:
                return float(getattr(msg, low[a])), float(getattr(msg, low[b]))
        for k, t in fields.items():
            if 'float' in t and ('[' in t or 'sequence' in t):
                arr = list(getattr(msg, k))
                if len(arr) >= 4:
                    return float(arr[1]), float(arr[3])
        return None

    def _force(self, msg):
        vals = self._extract_lv_rv(msg)
        if vals is None:
            self._note('force_fmt', f'Cannot find LV/RV in {self.force_topic} - auto back-up disabled.', 10.0)
            return
        self.lv, self.rv = vals
        self.t_force = self._now()
        if not self._force_logged:
            self._force_logged = True
            self.get_logger().info(f'Handle check: LV {self.lv:+.1f} N, RV {self.rv:+.1f} N '
                                   f'(back-up allowed below {self.handles_free_n:.0f} N)')

    def _goal(self, _msg):
        # New goal: fresh start for the back-up counter
        self.backups = 0
        self.stuck_since = None
        self.turn_dir = 0.0
        if self.state != NORMAL:
            self._set_state(NORMAL)
        self.get_logger().info('New goal - auto back-up counter reset.')

    # ---- helpers ------------------------------------------------------
    def _fresh(self, t, max_s):
        return t is not None and self._now() - t <= int(max_s * 1e9)

    def _handles_free(self):
        """(ok, reason). ok only with fresh data and both vertical cells unloaded."""
        if not self._fresh(self.t_force, 0.5):
            return False, 'no handle data on /force_reading'
        if abs(self.lv) >= self.handles_free_n or abs(self.rv) >= self.handles_free_n:
            return False, f'someone is holding the handles (LV {self.lv:+.0f} N, RV {self.rv:+.0f} N)'
        return True, ''

    def _note(self, key, text, period_s=3.0):
        now = self._now()
        if now - self._last_note.get(key, 0) >= int(period_s * 1e9):
            self.get_logger().warn(text)
            self._last_note[key] = now

    def _set_state(self, s):
        self.state = s
        self.state_since = self._now()

    def _publish(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub.publish(t)

    # ---- main loop ----------------------------------------------------
    def _tick(self):
        now = self._now()

        # ---- keyboard override: a held arrow key beats the path controller ----
        manual = self._manual(now)
        if manual is not None:
            if not self._manual_was:
                self.get_logger().info('Keyboard driving - path controller paused.')
                self._manual_was = True
            if self.state != NORMAL:
                self.get_logger().info('Keyboard took over - back-up/turn cancelled.')
                self._set_state(NORMAL)
            self.stuck_since = None
            if manual == 'drive':
                v_tgt = clamp(self.kb_v, -self.manual_rev, self.max_fwd)
                w_tgt = clamp(self.kb_w, -self.max_turn, self.max_turn)
            else:
                v_tgt = w_tgt = 0.0
            self.v = step_toward(self.v, v_tgt, self.up * self.dt, self.down * self.dt)
            self.w = step_toward(self.w, w_tgt, self.turn_acc * self.dt, self.turn_acc * self.dt)
            self._publish(self.v, self.w)
            return
        if self._manual_was:
            self._manual_was = False
            self.get_logger().info('Keys released - path controller resumes.')

        stale = (self.t_l is None or self.t_r is None or
                 now - self.t_l > self.stale_ns or now - self.t_r > self.stale_ns)
        if stale:
            if not self._was_stale:
                self.get_logger().warn('No commands from walker_controller - stopping.')
            self._was_stale = True
            self.v = self.w = 0.0
            self.stuck_since = None
            if self.state in (BACKING, TURNING, PAUSE):
                self._set_state(NORMAL)
            self._publish(0.0, 0.0)
            return
        self._was_stale = False

        # Same geometry as cmd_vel_to_wheels / walker_controller (round-trips exactly)
        v_tgt = self.r * (self.wl + self.wr) / 2.0
        w_tgt = self.r * (self.wr - self.wl) / self.width
        if not (math.isfinite(v_tgt) and math.isfinite(w_tgt)):
            v_tgt = w_tgt = 0.0
        v_tgt = clamp(v_tgt, -self.max_rev, self.max_fwd)
        w_tgt = clamp(w_tgt, -self.max_turn, self.max_turn)

        # ---- auto back-up state machine ----
        if self.state == BACKING:
            ok, why = self._handles_free()
            if not ok:
                self.get_logger().warn(f'Back-up STOPPED: {why}.')
                self.v = self.w = 0.0
                self._set_state(PAUSE)
                self._publish(0.0, 0.0)
                return
            if abs(w_tgt) > 0.05:                 # keep following which way the controller wants to go
                self.turn_dir = math.copysign(1.0, w_tgt)
            if now - self.state_since >= self.backup_ns:
                self.v = self.w = 0.0
                self._publish(0.0, 0.0)
                if self.turn_dir != 0.0 and self.align_turn > 0.0:
                    self.get_logger().info('Back-up done - turning ' +
                                           ('left' if self.turn_dir > 0 else 'right') +
                                           ' on the spot toward the path.')
                    self.turn_blocked_since = None
                    self._set_state(TURNING)
                else:
                    self.get_logger().info('Back-up done - pausing, then resuming the path.')
                    self._set_state(PAUSE)
                return
            # reverse arc: back up and swing the front toward the way the controller wants to turn
            self.v = step_toward(self.v, -self.backup_speed, self.up * self.dt, self.down * self.dt)
            self.w = step_toward(self.w, self.turn_dir * self.backup_turn,
                                 self.turn_acc * self.dt, self.turn_acc * self.dt)
            self._publish(self.v, self.w)
            return

        if self.state == TURNING:
            ok, why = self._handles_free()
            if not ok:
                self.get_logger().warn(f'Turn STOPPED: {why}.')
                self.v = self.w = 0.0
                self._set_state(PAUSE)
                self._publish(0.0, 0.0)
                return
            lined_up = v_tgt > 0.02 and abs(w_tgt) < 0.10      # controller now wants to drive ahead
            reversed_want = abs(w_tgt) > 0.05 and math.copysign(1.0, w_tgt) != self.turn_dir
            # guard letting (almost) none of our turn through for 1.5 s = blocked
            if (abs(self.w) > 0.05 and self._fresh(self.t_safe, 0.3)
                    and abs(self.safe_w) < 0.2 * abs(self.w)):
                if self.turn_blocked_since is None:
                    self.turn_blocked_since = now
            else:
                self.turn_blocked_since = None
            blocked = (self.turn_blocked_since is not None
                       and now - self.turn_blocked_since >= int(1.5e9))
            timed_out = now - self.state_since >= self.align_ns
            if lined_up or reversed_want or blocked or timed_out:
                why = ('lined up' if lined_up else 'overshot' if reversed_want else
                       'guard blocked the turn' if blocked else 'time limit')
                self.get_logger().info(f'Turn done ({why}) - pausing, then resuming the path.')
                self.v = self.w = 0.0
                self._set_state(PAUSE)
                self._publish(0.0, 0.0)
                return
            self.v = 0.0
            self.w = step_toward(self.w, self.turn_dir * self.align_turn,
                                 self.turn_acc * self.dt, self.turn_acc * self.dt)
            self._publish(0.0, self.w)
            return

        if self.state == PAUSE:
            self.v = self.w = 0.0
            self._publish(0.0, 0.0)
            if now - self.state_since >= self.pause_ns:
                self.stuck_since = None
                self._set_state(NORMAL)
            return

        if self.state == GAVE_UP:
            self.v = self.w = 0.0
            self._note('gave_up', f'STUCK after {self.backups} back-ups - stopped. '
                                  'Move the walker or send a new goal.', 10.0)
            self._publish(0.0, 0.0)
            return

        # NORMAL: pass the controller through
        self.v = step_toward(self.v, v_tgt, self.up * self.dt, self.down * self.dt)
        self.w = step_toward(self.w, w_tgt, self.turn_acc * self.dt, self.turn_acc * self.dt)
        self._publish(self.v, self.w)

        if not self.auto_backup:
            return
        # Stuck = controller wants forward/turn, guard is letting nothing through.
        wants_move = v_tgt > 0.02 or abs(w_tgt) > 0.05
        guard_holding = (self._fresh(self.t_safe, 0.3) and
                         abs(self.safe_v) < 0.005 and abs(self.safe_w) < 0.01)
        if not (wants_move and guard_holding):
            self.stuck_since = None
            return
        if self.stuck_since is None:
            self.stuck_since = now
            return
        if now - self.stuck_since < self.stuck_ns:
            return

        # Stuck long enough - may we back up?
        if self.backups >= self.max_backups:
            self._set_state(GAVE_UP)
            return
        if not self._fresh(self.t_scan, 0.5):
            self._note('scan', 'Stuck, but no fresh LiDAR scan - not backing up.')
            return
        ok, why = self._handles_free()
        if not ok:
            self._note('hands', f'Stuck at an obstacle - not backing up: {why}.')
            return
        self.backups += 1
        self.turn_dir = math.copysign(1.0, w_tgt) if abs(w_tgt) > 0.05 else 0.0
        way = {1.0: ', swinging the front left', -1.0: ', swinging the front right'}.get(self.turn_dir, ' straight')
        self.get_logger().warn(
            f'Stuck at an obstacle - backing up {self.backup_speed * self.backup_ns / 1e9:.2f} m{way} '
            f'(try {self.backups}/{self.max_backups}). LiDAR cannot see behind!')
        self.v = self.w = 0.0
        self._set_state(BACKING)


def main(args=None):
    rclpy.init(args=args)
    node = NavBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node._publish(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
