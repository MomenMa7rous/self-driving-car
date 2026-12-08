#!/usr/bin/env python3
"""
LSRB maze solver for a 2-motor + caster-wheel car with 3 ultrasonic sensors.

Subscribes : us/front, us/left, us/right   (sensor_msgs/Range)
Publishes  : wheel_setpoint                (std_msgs/Float32MultiArray)
             data = [left_pwm, right_pwm]   (order configurable)

PWM sign convention: positive = wheel drives the car forward.
  * straight        : left = +x, right = +x
  * spin left  (CCW): left = -x, right = +x
  * spin right (CW) : left = +x, right = -x

Behaviour (walls seen by [Left, Front, Right]):
  L+R walls, front open  -> corridor, go straight (wall centering)
  F+R walls, left open   -> stop, turn 90 deg left,  go forward
  F+L walls, right open  -> stop, turn 90 deg right, go forward
  L+F+R walls            -> stop, turn 180 deg, go forward
  2+ sensors open        -> intersection: stop and apply LSRB
        left open  -> left
        else front -> straight
        else right -> right
        else       -> 180 deg

The car is always stopped while a decision is being taken (SETTLE state).
"""
import math
from collections import deque
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Float32MultiArray

FAR = 10.0   # value used for +inf  (nothing detected)


class State(Enum):
    WAIT_SENSORS = auto()   # no valid data yet -> motors stopped
    FORWARD = auto()        # cruising with wall centering, watching for junctions
    APPROACH = auto()       # short extra advance so the wheels sit mid-junction
    SETTLE = auto()         # stopped, collecting fresh readings, then decide
    TURN = auto()           # open-loop timed spin
    TURN_PAUSE = auto()     # stopped briefly after a spin
    ADVANCE = auto()        # forward after turn / straight decision (junctions ignored)


class RangeFilter:
    """Median filter over the last N readings. +inf -> FAR, -inf -> 0 (too close = wall)."""

    def __init__(self, window):
        self.buf = deque(maxlen=max(1, window))
        self.last_rx = None

    def add(self, msg, now):
        r = float(msg.range)
        if math.isnan(r):
            return
        if math.isinf(r):
            r = FAR if r > 0 else 0.0
        self.buf.append(r)
        self.last_rx = now

    def value(self):
        if not self.buf:
            return 0.0          # unknown -> treat as wall (safe)
        s = sorted(self.buf)
        return s[len(s) // 2]

    def ready(self):
        return len(self.buf) == self.buf.maxlen

    def clear(self):
        self.buf.clear()

    def fresh(self, now, timeout):
        return self.last_rx is not None and (now - self.last_rx) < timeout


class MazeSolver(Node):
    DEFAULTS = {
        'front_topic': 'us/front',
        'left_topic': 'us/left',
        'right_topic': 'us/right',
        'output_topic': 'wheel_setpoint',
        'output_order': 'left_right',
        'forward_pwm': 120.0,
        'slow_pwm': 80.0,
        'turn_pwm': 120.0,
        'max_pwm': 255.0,
        'side_wall_threshold': 0.25,
        'front_wall_threshold': 0.25,
        'front_trigger_distance': 0.15,
        'slow_distance': 0.30,
        'side_danger_distance': 0.06,
        'target_side_distance': 0.10,
        'centering_kp': 400.0,
        'max_correction': 40.0,
        'turn_90_time': 0.60,
        'uturn_direction': 'left',
        'settle_time': 0.50,
        'turn_pause_time': 0.20,
        'junction_approach_time': 0.25,
        'advance_time': 0.80,
        'junction_cooldown': 0.20,
        'junction_debounce_time': 0.15,
        'filter_window': 3,
        'sensor_timeout': 0.5,
        'control_rate': 20.0,
    }

    def __init__(self):
        super().__init__('maze_solver')
        for k, v in self.DEFAULTS.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in self.DEFAULTS}

        w = int(self.p['filter_window'])
        self.f_left = RangeFilter(w)
        self.f_front = RangeFilter(w)
        self.f_right = RangeFilter(w)

        self.create_subscription(Range, self.p['left_topic'],
                                 lambda m: self.f_left.add(m, self.now()), qos_profile_sensor_data)
        self.create_subscription(Range, self.p['front_topic'],
                                 lambda m: self.f_front.add(m, self.now()), qos_profile_sensor_data)
        self.create_subscription(Range, self.p['right_topic'],
                                 lambda m: self.f_right.add(m, self.now()), qos_profile_sensor_data)

        self.pub = self.create_publisher(Float32MultiArray, self.p['output_topic'], 10)

        self.state = State.WAIT_SENSORS
        self.t_end = 0.0
        self.cooldown_until = 0.0
        self.open_since = None
        self.turn_dir = 'left'
        self.turn_duration = 0.0

        self.create_timer(1.0 / self.p['control_rate'], self.loop)
        self.get_logger().info('LSRB maze solver started - waiting for ultrasonic data')

    # ------------------------------------------------------------------ utils
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def clamp(self, x):
        m = self.p['max_pwm']
        return max(-m, min(m, x))

    def drive(self, left, right):
        left, right = self.clamp(left), self.clamp(right)
        msg = Float32MultiArray()
        if self.p['output_order'] == 'right_left':
            msg.data = [float(right), float(left)]
        else:
            msg.data = [float(left), float(right)]
        self.pub.publish(msg)

    def stop(self):
        self.drive(0.0, 0.0)

    def enter(self, state, duration=0.0):
        self.state = state
        self.t_end = self.now() + duration

    def begin_stop(self, reason):
        """Stop the car and start collecting fresh readings before deciding."""
        self.get_logger().info(f'Stopping to decide ({reason})')
        self.stop()
        for f in (self.f_left, self.f_front, self.f_right):
            f.clear()
        self.open_since = None
        self.enter(State.SETTLE, self.p['settle_time'])

    # --------------------------------------------------------------- driving
    def cruise(self, L, F, R, lw, rw):
        """Forward drive with wall centering and slow-down near a front wall."""
        p = self.p
        base = p['slow_pwm'] if F < p['slow_distance'] else p['forward_pwm']

        # err > 0  -> car is too close to the RIGHT wall -> steer left
        if lw and rw:
            err = L - R
        elif lw:
            err = L - p['target_side_distance']
        elif rw:
            err = p['target_side_distance'] - R
        else:
            err = 0.0

        corr = max(-p['max_correction'], min(p['max_correction'], p['centering_kp'] * err))
        if lw and L < p['side_danger_distance']:
            corr = -p['max_correction']          # too close to left wall -> steer right
        if rw and R < p['side_danger_distance']:
            corr = p['max_correction']           # too close to right wall -> steer left

        # steer left: right wheel faster, left wheel slower
        self.drive(base - corr, base + corr)

    def spin(self, direction):
        t = self.p['turn_pwm']
        if direction == 'left':
            self.drive(-t, +t)      # right +ve, left -ve  -> turns left
        else:
            self.drive(+t, -t)      # left +ve, right -ve  -> turns right

    # -------------------------------------------------------------- decision
    def decide(self, L, F, R):
        p = self.p
        lw = L < p['side_wall_threshold']
        fw = F < p['front_wall_threshold']
        rw = R < p['side_wall_threshold']
        n_open = (not lw) + (not fw) + (not rw)
        walls = f'L={"wall" if lw else "open"} F={"wall" if fw else "open"} R={"wall" if rw else "open"}'
        t90 = p['turn_90_time']

        if n_open == 0:
            self.get_logger().info(f'{walls} -> dead end: turn 180')
            self.turn_dir, self.turn_duration = p['uturn_direction'], 2.0 * t90
            self.enter(State.TURN, self.turn_duration)
        elif not lw:
            kind = 'intersection' if n_open > 1 else 'corner'
            self.get_logger().info(f'{walls} -> {kind}: LEFT')
            self.turn_dir, self.turn_duration = 'left', t90
            self.enter(State.TURN, t90)
        elif not fw:
            kind = 'intersection' if n_open > 1 else 'corridor'
            self.get_logger().info(f'{walls} -> {kind}: STRAIGHT')
            self.enter(State.ADVANCE, p['advance_time'])
        else:
            kind = 'intersection' if n_open > 1 else 'corner'
            self.get_logger().info(f'{walls} -> {kind}: RIGHT')
            self.turn_dir, self.turn_duration = 'right', t90
            self.enter(State.TURN, t90)

    # ------------------------------------------------------------- main loop
    def loop(self):
        now = self.now()
        p = self.p

        # Watchdog: any sensor silent -> stop
        timeout = p['sensor_timeout']
        if not (self.f_left.fresh(now, timeout) and self.f_front.fresh(now, timeout)
                and self.f_right.fresh(now, timeout)):
            if self.state != State.WAIT_SENSORS:
                self.get_logger().warn('Ultrasonic data lost - stopping')
            self.state = State.WAIT_SENSORS
            self.stop()
            return

        if self.state == State.WAIT_SENSORS:
            self.begin_stop('sensors ready')       # first decision made while stopped
            return

        L, F, R = self.f_left.value(), self.f_front.value(), self.f_right.value()
        lw, rw = L < p['side_wall_threshold'], R < p['side_wall_threshold']
        front_close = F <= p['front_trigger_distance']

        if self.state == State.SETTLE:
            self.stop()
            if now >= self.t_end and self.f_left.ready() and self.f_front.ready() \
                    and self.f_right.ready():
                self.decide(L, F, R)

        elif self.state == State.TURN:
            if now >= self.t_end:
                self.stop()
                self.enter(State.TURN_PAUSE, p['turn_pause_time'])
            else:
                self.spin(self.turn_dir)

        elif self.state == State.TURN_PAUSE:
            self.stop()
            if now >= self.t_end:
                self.enter(State.ADVANCE, p['advance_time'])

        elif self.state == State.ADVANCE:
            if front_close:
                self.begin_stop('wall ahead')
            elif now >= self.t_end:
                self.cooldown_until = now + p['junction_cooldown']
                self.open_since = None
                self.state = State.FORWARD
            else:
                self.cruise(L, F, R, lw, rw)

        elif self.state == State.APPROACH:
            if front_close or now >= self.t_end:
                self.begin_stop('junction' if not front_close else 'wall ahead')
            else:
                self.cruise(L, F, R, lw, rw)

        elif self.state == State.FORWARD:
            if front_close:
                self.begin_stop('wall ahead')
                return
            if (not lw or not rw) and now >= self.cooldown_until:
                if self.open_since is None:
                    self.open_since = now
                elif now - self.open_since >= p['junction_debounce_time']:
                    self.get_logger().info('Side opening detected')
                    self.open_since = None
                    self.enter(State.APPROACH, p['junction_approach_time'])
                    return
            else:
                self.open_since = None
            self.cruise(L, F, R, lw, rw)


def main(args=None):
    rclpy.init(args=args)
    node = MazeSolver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()          # never leave the motors running
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
