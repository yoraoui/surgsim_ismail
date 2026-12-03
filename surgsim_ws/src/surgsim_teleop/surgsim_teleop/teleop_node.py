"""Nœud de couplage bilatéral maître -> esclave (cœur de l'architecture de téléopération).

Entrées (côté maître)                    Sorties
  /master/pose      PoseStamped            /slave/joint_commands   JointState  (vers Gazebo)
  /master/gripper   Float64 [0..1]         /master/haptic_feedback WrenchStamped (vers le maître)
  /master/clutch    Bool (True=débrayé)    /teleop/slave_target    PoseStamped (debug / RViz)
Entrées (côté esclave)                     /teleop/status          String
  /slave/joint_states JointState
  /slave/tool_wrench  WrenchStamped

Schéma "position-position avec retour d'effort mesuré" (position-force) :
  1) filtrage du tremblement (passe-bas) de la position maître
  2) mise à l'échelle du mouvement + indexation (embrayage / clutch) incrémentale
  3) changement de repère maître -> monde (rotation autour de Z)
  4) MGI à RCM + butées -> consignes articulaires
  5) effort mesuré -> filtrage -> zone morte -> facteur d'échelle -> saturation
     + guide virtuel (ressort) si la consigne sort de l'espace atteignable
"""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String

from .filters import LowPass, deadband, saturate_norm
from .kinematics import JOINT_NAMES, RcmArm


def quat_to_rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class TeleopNode(Node):
    def __init__(self):
        super().__init__('master_slave_teleop')
        p = self.declare_parameter
        p('rate', 200.0)
        p('rcm_position', [0.0, 0.0, 0.95])
        p('tip_length', 0.030)
        p('motion_scale', 0.5)            # déplacement esclave / déplacement maître
        p('master_frame_yaw', math.pi / 2)  # orientation du repère maître dans le monde
        p('tremor_cutoff_hz', 6.0)
        p('force_scale', 0.6)             # effort maître / effort esclave
        p('force_max', 3.0)               # [N] saturation (ex. Geomagic Touch ~3.3 N)
        p('force_deadband', 0.05)         # [N]
        p('force_filter_hz', 15.0)
        p('virtual_fixture_stiffness', 150.0)  # [N/m] guide virtuel sur les limites
        p('jaw_max_angle', 0.6)           # [rad] ouverture max de chaque mâchoire
        p('enable_haptics', True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.arm = RcmArm(rcm=np.array(g('rcm_position'), dtype=float), tip_length=g('tip_length'))
        self.dt = 1.0 / g('rate')
        yaw = g('master_frame_yaw')
        self.R_wm = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                              [math.sin(yaw), math.cos(yaw), 0],
                              [0, 0, 1]])
        self.tremor_filter = LowPass(g('tremor_cutoff_hz'))
        self.force_filter = LowPass(g('force_filter_hz'))

        # état
        self.q_meas = None
        self.master_pos = None
        self.master_rpy = (0.0, 0.0, 0.0)
        self.gripper = 0.0
        self.clutch = False
        self.coupled = False
        self.m_ref = None
        self.s_ref = None
        self.s_cmd = None
        self.q_cmd = None
        self.f_env = np.zeros(3)
        self.saturated = False

        self.create_subscription(PoseStamped, '/master/pose', self.on_master_pose, 10)
        self.create_subscription(Float64, '/master/gripper', self.on_gripper, 10)
        self.create_subscription(Bool, '/master/clutch', self.on_clutch, 10)
        self.create_subscription(JointState, '/slave/joint_states', self.on_joint_states,
                                 qos_profile_sensor_data)
        self.create_subscription(WrenchStamped, '/slave/tool_wrench', self.on_wrench,
                                 qos_profile_sensor_data)

        self.cmd_pub = self.create_publisher(JointState, '/slave/joint_commands', 10)
        self.haptic_pub = self.create_publisher(WrenchStamped, '/master/haptic_feedback', 10)
        self.target_pub = self.create_publisher(PoseStamped, '/teleop/slave_target', 10)
        self.status_pub = self.create_publisher(String, '/teleop/status', 10)

        self.create_timer(self.dt, self.step)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info('Téléopération maître-esclave prête (échelle %.2f, effort x%.2f).'
                               % (g('motion_scale'), g('force_scale')))

    # ------------------------------------------------------------------ callbacks
    def on_master_pose(self, msg):
        self.master_pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.master_rpy = quat_to_rpy(msg.pose.orientation)

    def on_gripper(self, msg):
        self.gripper = min(1.0, max(0.0, msg.data))

    def on_clutch(self, msg):
        self.clutch = bool(msg.data)

    def on_joint_states(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES[:5]):
            self.q_meas = np.array([pos[n] for n in JOINT_NAMES[:5]])

    def on_wrench(self, msg):
        f = msg.wrench.force
        self.f_env = np.array([f.x, f.y, f.z])

    # ------------------------------------------------------------------ boucle
    def step(self):
        if self.q_meas is None or self.master_pos is None:
            return
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        m = self.tremor_filter(self.master_pos, self.dt)
        if self.s_cmd is None:
            self.s_cmd = self.arm.wrist_position(self.q_meas)

        want_coupled = not self.clutch
        if want_coupled and not self.coupled:
            # (ré)indexation : on mémorise les positions de référence
            self.m_ref = m.copy()
            self.s_ref = self.s_cmd.copy()
        self.coupled = want_coupled

        vf_force = np.zeros(3)
        if self.coupled:
            s_des = self.s_ref + g('motion_scale') * (self.R_wm @ (m - self.m_ref))
            q, s_ok, self.saturated = self.arm.inverse_clamped(s_des)
            # Guide virtuel : on repousse la main vers l'espace atteignable
            vf_force = g('virtual_fixture_stiffness') * (s_ok - s_des)
            self.s_cmd = s_ok
            self.q_cmd = q

        if self.q_cmd is None:
            self.q_cmd = self.q_meas[:3].copy()

        roll, pitch, _ = self.master_rpy
        jaw = g('jaw_max_angle') * self.gripper
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(JOINT_NAMES)
        cmd.position = [float(self.q_cmd[0]), float(self.q_cmd[1]), float(self.q_cmd[2]),
                        float(roll), float(pitch), float(jaw), float(-jaw)]
        self.cmd_pub.publish(cmd)

        # -------- retour haptique --------
        f = self.force_filter(self.f_env, self.dt)
        f = deadband(f, g('force_deadband'))
        f_world = g('force_scale') * f + vf_force
        f_master = self.R_wm.T @ f_world
        f_master = saturate_norm(f_master, g('force_max'))
        if not self.coupled or not g('enable_haptics'):
            f_master = np.zeros(3)
        h = WrenchStamped()
        h.header.stamp = cmd.header.stamp
        h.header.frame_id = 'master'
        h.wrench.force.x, h.wrench.force.y, h.wrench.force.z = (float(v) for v in f_master)
        self.haptic_pub.publish(h)

        t = PoseStamped()
        t.header.stamp = cmd.header.stamp
        t.header.frame_id = 'world'
        t.pose.position.x, t.pose.position.y, t.pose.position.z = (float(v) for v in self.s_cmd)
        t.pose.orientation.w = 1.0
        self.target_pub.publish(t)

    def publish_status(self):
        st = {
            'state': 'attente' if self.q_meas is None or self.master_pos is None
            else ('couplé' if self.coupled else 'débrayé'),
            'saturation': self.saturated,
            'force_env_N': round(float(np.linalg.norm(self.f_env)), 3),
        }
        self.status_pub.publish(String(data=json.dumps(st, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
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
