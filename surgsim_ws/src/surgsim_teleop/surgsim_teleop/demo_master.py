"""Maître "automatique" : rejoue un geste expert scripté (trajectoires à jerk minimal).

Utile pour : tester la chaîne complète sans interface graphique, produire une
trajectoire de référence "expert", générer des données (apprentissage par
démonstration, comparaison novice / expert...).

Il publie /master/pose comme un opérateur humain : il passe donc par TOUTE la
chaîne de téléopération (filtre, échelle, MGI, PID, contact, retour d'effort).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

from .kinematics import JOINT_NAMES, RcmArm


def min_jerk(s):
    """Profil à jerk minimal (Flash & Hogan) s in [0,1] -> [0,1]."""
    s = min(1.0, max(0.0, s))
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


class DemoMaster(Node):
    def __init__(self):
        super().__init__('demo_master')
        p = self.declare_parameter
        p('rcm_position', [0.0, 0.0, 0.95])
        p('tip_length', 0.030)
        p('targets', [0.0, 0.0, 0.80])
        p('motion_scale', 0.5)
        p('master_frame_yaw', math.pi / 2)
        p('speed', 0.03)            # [m/s] vitesse moyenne côté esclave
        p('hover_height', 0.02)     # [m] approche au-dessus de la cible
        p('press_depth', 0.0015)    # [m] enfoncement volontaire dans le tissu
        p('dwell', 0.6)             # [s] maintien sur la cible
        p('start_delay', 3.0)       # [s]
        p('loop', False)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.arm = RcmArm(rcm=np.array(g('rcm_position'), dtype=float), tip_length=g('tip_length'))
        self.targets = np.array(list(g('targets')), dtype=float).reshape(-1, 3)
        yaw = g('master_frame_yaw')
        self.R_wm = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                              [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        self.s0 = None
        self.segments = None
        self.t_start = None

        self.create_subscription(JointState, '/slave/joint_states', self.on_js, qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseStamped, '/master/pose', 10)
        self.grip_pub = self.create_publisher(Float64, '/master/gripper', 10)
        self.clutch_pub = self.create_publisher(Bool, '/master/clutch', 10)
        self.create_timer(0.01, self.tick)

    def on_js(self, msg):
        if self.s0 is not None:
            return
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES[:3]):
            q = np.array([pos[n] for n in JOINT_NAMES[:3]])
            self.s0 = self.arm.wrist_position(q)
            self.build_plan()

    def build_plan(self):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        L = self.arm.tip_length
        waypoints = [(self.s0, 0.0)]
        for tgt in self.targets:
            d = (tgt - self.arm.rcm) / np.linalg.norm(tgt - self.arm.rcm)
            hover = tgt - (L + g('hover_height')) * d
            press = tgt + (g('press_depth') - L) * d
            waypoints += [(hover, 0.0), (press, g('dwell')), (hover, 0.0)]
        waypoints.append((self.s0, 0.5))
        self.segments = []
        t = g('start_delay')
        for (a, _), (b, dwell) in zip(waypoints[:-1], waypoints[1:]):
            dur = max(0.5, np.linalg.norm(b - a) / g('speed'))
            self.segments.append((t, t + dur, a, b))
            t += dur + dwell
            if dwell > 0:
                self.segments.append((t - dwell, t, b, b))
        self.total = t
        self.get_logger().info('Geste expert planifié : %d cibles, durée %.1f s'
                               % (len(self.targets), self.total))

    def slave_goal(self, t):
        for t0, t1, a, b in self.segments:
            if t0 <= t <= t1:
                return a + (b - a) * min_jerk((t - t0) / (t1 - t0))
        if t < self.segments[0][0]:
            return self.segments[0][2]
        return self.segments[-1][3]

    def tick(self):
        if self.segments is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t_start is None:
            self.t_start = now
        t = now - self.t_start
        if self.get_parameter('loop').value and t > self.total:
            self.t_start = now
            t = 0.0
        s = self.slave_goal(t)
        m = self.R_wm.T @ (s - self.s0) / self.get_parameter('motion_scale').value
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'master'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in m)
        msg.pose.orientation.w = 1.0
        self.pose_pub.publish(msg)
        self.grip_pub.publish(Float64(data=0.0))
        self.clutch_pub.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    node = DemoMaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
