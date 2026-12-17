"""Hardware turn calibration: rotate in place at low commanded rates and measure
the achieved yaw rate from the IMU. Never translates, never exceeds 0.15 rad/s.

Runs inside the robot container (ROS_DOMAIN_ID=49), directly against the gate:
  /trace/cmd_requested -> velocity_gate -> /trace/driver_cmd

Result is written to /tmp/turn_calib_result.json and printed as JSON.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

TARGETS = [0.06, 0.10, 0.15]
DURATION = 3.0
RATE_HZ = 20.0
RATE_CEILING = 1.2      # abort if the chassis ever spins faster than this
SPIN_UP_SKIP = 0.25     # ignore the first part of the window (wheel spin-up)
TAIL_SKIP = 0.05


def integral(samples):
    total = 0.0
    for (ta, va), (tb, vb) in zip(samples, samples[1:]):
        total += 0.5 * (va + vb) * (tb - ta)
    return total


class Cal(Node):
    def __init__(self):
        super().__init__('turn_calibration')
        self.pub = self.create_publisher(Twist, '/trace/cmd_requested', 1)
        self.imu = []
        self.gate = {}
        self.create_subscription(Imu, '/ros_robot_controller/imu_raw', self.on_imu,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/trace/gate_state', self.on_gate,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.arm_cli = self.create_client(SetBool, '/trace/arm')
        self.stop_cli = self.create_client(Trigger, '/trace/stop')

    def on_imu(self, m):
        self.imu.append((time.monotonic(), float(m.angular_velocity.z)))

    def on_gate(self, m):
        try:
            self.gate = json.loads(m.data)
        except Exception:
            pass

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def zero(self, sec):
        end = time.monotonic() + sec
        msg = Twist()
        while time.monotonic() < end:
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=1.0 / RATE_HZ)

    def call(self, cli, req, timeout=6.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def set_armed(self, flag):
        req = SetBool.Request()
        req.data = bool(flag)
        res = self.call(self.arm_cli, req)
        return bool(res and res.success), (getattr(res, 'message', None) if res else None)

    def run_one(self, w):
        self.spin(1.0)
        self.zero(1.0)

        self.imu.clear()
        self.zero(0.8)
        rest = [v for _, v in self.imu]
        bias = sum(rest) / len(rest) if rest else 0.0
        self.imu.clear()

        ok, msg = self.set_armed(True)
        if not ok:
            return {'commanded_rad_s': w, 'armed': False, 'arm_message': msg, 'gate': self.gate}

        cmd = Twist()
        cmd.angular.z = w
        t0 = time.monotonic()
        t_end = t0 + DURATION
        aborted = None
        faults = []
        while time.monotonic() < t_end:
            self.pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=1.0 / RATE_HZ)
            if self.gate.get('armed') is False:
                reason = str(self.gate.get('reason'))
                if reason not in ('disarmed', 'None'):
                    faults.append(reason)
                    aborted = 'gate:' + reason
                    break
            if self.imu and abs(self.imu[-1][1]) > RATE_CEILING:
                aborted = 'rate_ceiling'
                break
        t_stop = time.monotonic()

        self.zero(0.6)
        self.call(self.stop_cli, Trigger.Request())
        self.set_armed(False)

        window = [(t, v - bias) for t, v in self.imu
                  if t0 + SPIN_UP_SKIP <= t <= t_stop - TAIL_SKIP]
        mean_w = sum(v for _, v in window) / len(window) if window else None
        sigma = None
        if len(window) > 2:
            sigma = math.sqrt(sum((v - mean_w) ** 2 for _, v in window) / (len(window) - 1))
        return {
            'commanded_rad_s': w,
            'armed': True,
            'duration_commanded_s': DURATION,
            'duration_actual_s': round(t_stop - t0, 3),
            'imu_samples': len(window),
            'bias_rad_s': round(bias, 6),
            'measured_mean_rad_s': None if mean_w is None else round(mean_w, 5),
            'measured_sigma_rad_s': None if sigma is None else round(sigma, 5),
            'ratio_measured_over_commanded': None if not mean_w else round(mean_w / w, 3),
            'integrated_angle_rad': round(integral(window), 4),
            'aborted': aborted,
            'gate_faults': faults,
            'last_gate': self.gate,
        }


def main():
    rclpy.init()
    node = Cal()
    out = {'started_at': time.time(), 'targets': TARGETS, 'runs': []}
    try:
        node.spin(1.5)
        out['gate_initial'] = node.gate
        ok, msg = node.set_armed(True)
        node.set_armed(False)
        out['preflight_arm'] = {'ok': ok, 'message': msg, 'gate': node.gate}
        if not ok:
            print(json.dumps(out))
            return
        for w in TARGETS:
            run = node.run_one(w)
            out['runs'].append(run)
            print('RUN', json.dumps(run.get('commanded_rad_s')), '->',
                  run.get('measured_mean_rad_s'), 'ratio', run.get('ratio_measured_over_commanded'),
                  run.get('aborted') or '', flush=True)
            time.sleep(2.0)
        out['finished_at'] = time.time()
    finally:
        try:
            node.call(node.stop_cli, Trigger.Request())
            node.set_armed(False)
        except Exception:
            pass
        with open('/tmp/turn_calib_result.json', 'w') as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
        print(json.dumps(out, ensure_ascii=False, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
