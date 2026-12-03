"""Évaluation pédagogique : métriques objectives de performance du geste.

Exercice par défaut : toucher successivement des cibles posées sur un fantôme de
tissu, sans exercer d'effort excessif (cible atteinte si la pointe de l'outil est
à moins de `target_tolerance` du centre).

Métriques (classiquement utilisées pour les simulateurs type dV-Trainer / RoSS) :
  * temps total d'exécution               * longueur du chemin de la pointe
  * économie de mouvement (chemin / chemin minimal)
  * effort moyen / max en contact          * nb d'événements "effort excessif"
  * temps passé au-dessus du seuil         * nb d'utilisations de l'embrayage
  * fluidité : log du jerk sans dimension (LDLJ, plus proche de 0 = plus fluide)

Sorties : /metrics/summary (String JSON), /metrics/markers (MarkerArray RViz),
service /metrics/reset (std_srvs/Trigger), fichiers CSV + JSON dans log_dir.
"""
import csv
import json
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, WrenchStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .kinematics import JOINT_NAMES, RcmArm


class SkillAssessment(Node):
    def __init__(self):
        super().__init__('skill_assessment')
        p = self.declare_parameter
        p('rcm_position', [0.0, 0.0, 0.95])
        p('tip_length', 0.030)
        p('targets', [0.0, 0.0, 0.80])           # liste plate x1,y1,z1,x2,...
        p('target_tolerance', 0.006)            # [m]
        p('force_threshold', 2.5)               # [N] effort jugé traumatique
        p('contact_threshold', 0.1)             # [N]
        p('motion_start_threshold', 0.002)      # [m] démarrage du chrono
        p('sample_rate', 50.0)
        p('log_dir', os.path.expanduser('~/.ros/surgsim_logs'))
        p('trainee_id', 'anonyme')

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.arm = RcmArm(rcm=np.array(g('rcm_position'), dtype=float), tip_length=g('tip_length'))
        flat = list(g('targets'))
        self.targets = np.array(flat, dtype=float).reshape(-1, 3)
        self.dt = 1.0 / g('sample_rate')

        self.q = None
        self.force = np.zeros(3)
        self.clutch = False
        self.reset()

        self.create_subscription(JointState, '/slave/joint_states', self.on_js, qos_profile_sensor_data)
        self.create_subscription(WrenchStamped, '/slave/tool_wrench', self.on_wrench,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/master/clutch', self.on_clutch, 10)
        self.summary_pub = self.create_publisher(String, '/metrics/summary', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/metrics/markers', 10)
        self.create_service(Trigger, '/metrics/reset', self.on_reset)
        self.create_timer(self.dt, self.sample)
        self.create_timer(0.5, self.publish_summary)
        self.get_logger().info('Évaluation : %d cibles, tolérance %.1f mm, seuil effort %.1f N'
                               % (len(self.targets), 1000 * g('target_tolerance'),
                                  g('force_threshold')))

    # ------------------------------------------------------------------
    def reset(self):
        self.idx = 0
        self.start_time = None
        self.end_time = None
        self.t0_pos = None
        self.prev_tip = None
        self.path = 0.0
        self.reach_times = []
        self.max_force = 0.0
        self.force_sum = 0.0
        self.force_n = 0
        self.over_time = 0.0
        self.over_events = 0
        self.was_over = False
        self.clutch_count = 0
        self.prev_clutch = False
        self.tips = []
        self.rows = []
        self.saved = False

    def on_reset(self, _req, resp):
        self.reset()
        resp.success = True
        resp.message = 'Métriques réinitialisées'
        return resp

    def on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES[:5]):
            self.q = np.array([pos[n] for n in JOINT_NAMES[:5]])

    def on_wrench(self, msg):
        f = msg.wrench.force
        self.force = np.array([f.x, f.y, f.z])

    def on_clutch(self, msg):
        self.clutch = bool(msg.data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    def sample(self):
        if self.q is None:
            return
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        t = self.now()
        tip = self.arm.tip_position(self.q)
        fn = float(np.linalg.norm(self.force))

        if self.t0_pos is None:
            self.t0_pos = tip.copy()
        if self.start_time is None:
            if np.linalg.norm(tip - self.t0_pos) > g('motion_start_threshold'):
                self.start_time = t
                self.prev_tip = tip.copy()
            return
        if self.end_time is not None:
            return

        self.path += float(np.linalg.norm(tip - self.prev_tip))
        self.prev_tip = tip.copy()
        self.tips.append(tip.copy())
        if fn > g('contact_threshold'):
            self.force_sum += fn
            self.force_n += 1
        self.max_force = max(self.max_force, fn)
        over = fn > g('force_threshold')
        if over:
            self.over_time += self.dt
            if not self.was_over:
                self.over_events += 1
        self.was_over = over
        if self.clutch and not self.prev_clutch:
            self.clutch_count += 1
        self.prev_clutch = self.clutch

        if self.idx < len(self.targets):
            if np.linalg.norm(tip - self.targets[self.idx]) < g('target_tolerance'):
                self.reach_times.append(t - self.start_time)
                self.get_logger().info('Cible %d atteinte à t=%.1f s' % (self.idx + 1,
                                                                          t - self.start_time))
                self.idx += 1
                if self.idx == len(self.targets):
                    self.end_time = t
                    self.get_logger().info('Exercice terminé : %s' % json.dumps(self.summary()))
                    self.save()

        self.rows.append([round(t - self.start_time, 4), *np.round(tip, 5),
                          *np.round(self.force, 4), round(fn, 4), int(self.clutch), self.idx])

    def log_dimensionless_jerk(self):
        """LDLJ (Balasubramanian et al., 2015) : -ln(jerk sans dimension).

        Plus la valeur est proche de 0, plus le geste est fluide (typiquement
        -6 pour un geste expert simple, < -12 pour un geste hésitant/saccadé).
        Les positions sont lissées (moyenne glissante) pour ne pas mesurer le
        bruit numérique de contact.
        """
        if len(self.tips) < 20 or self.path < 1e-4:
            return None
        P = np.array(self.tips)
        k = 5
        kernel = np.ones(k) / k
        P = np.column_stack([np.convolve(P[:, i], kernel, mode='valid') for i in range(3)])
        jerk = np.diff(P, n=3, axis=0) / self.dt ** 3
        duration = len(P) * self.dt
        dlj = 0.5 * np.sum(np.sum(jerk ** 2, axis=1)) * self.dt * duration ** 5 / self.path ** 2
        return float(-np.log(dlj)) if dlj > 0 else None

    def summary(self):
        t_end = self.end_time if self.end_time is not None else self.now()
        elapsed = 0.0 if self.start_time is None else t_end - self.start_time
        min_path = 0.0
        if self.t0_pos is not None and len(self.targets):
            pts = np.vstack([self.t0_pos, self.targets])
            min_path = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
        ldlj = self.log_dimensionless_jerk()
        return {
            'trainee_id': self.get_parameter('trainee_id').value,
            'targets_total': int(len(self.targets)),
            'targets_reached': int(self.idx),
            'completed': self.end_time is not None,
            'elapsed_s': round(elapsed, 2),
            'reach_times_s': [round(x, 2) for x in self.reach_times],
            'path_length_m': round(self.path, 4),
            'motion_economy': round(self.path / min_path, 3) if min_path > 0 and self.path > 0 else None,
            'mean_contact_force_N': round(self.force_sum / self.force_n, 3) if self.force_n else 0.0,
            'max_force_N': round(self.max_force, 3),
            'excess_force_events': int(self.over_events),
            'excess_force_time_s': round(self.over_time, 2),
            'clutch_count': int(self.clutch_count),
            'log_dimensionless_jerk': None if ldlj is None else round(ldlj, 2),
        }

    def publish_summary(self):
        self.summary_pub.publish(String(data=json.dumps(self.summary(), ensure_ascii=False)))
        self.publish_markers()

    def publish_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for k, tgt in enumerate(self.targets):
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp = stamp
            m.ns = 'targets'
            m.id = k
            m.type = Marker.SPHERE
            m.pose.position = Point(x=float(tgt[0]), y=float(tgt[1]), z=float(tgt[2]))
            m.pose.orientation.w = 1.0
            d = 2 * self.get_parameter('target_tolerance').value
            m.scale.x = m.scale.y = m.scale.z = d
            if k < self.idx:
                m.color = ColorRGBA(r=0.2, g=0.4, b=1.0, a=0.6)     # atteinte
            elif k == self.idx:
                m.color = ColorRGBA(r=0.1, g=1.0, b=0.2, a=0.9)     # cible courante
            else:
                m.color = ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.5)     # à venir
            arr.markers.append(m)
        if self.q is not None:
            tip = self.arm.tip_position(self.q)
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp = stamp
            m.ns = 'tip'
            m.id = 0
            m.type = Marker.SPHERE
            m.pose.position = Point(x=float(tip[0]), y=float(tip[1]), z=float(tip[2]))
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.004
            m.color = ColorRGBA(r=1.0, g=0.8, b=0.0, a=1.0)
            arr.markers.append(m)
        self.marker_pub.publish(arr)

    def save(self):
        if self.saved or not self.rows:
            return
        stamp = time.strftime('%Y%m%d_%H%M%S')
        d = os.path.join(self.get_parameter('log_dir').value,
                         '%s_%s' % (self.get_parameter('trainee_id').value, stamp))
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, 'trajectory.csv'), 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['t', 'tip_x', 'tip_y', 'tip_z', 'fx', 'fy', 'fz', 'f_norm', 'clutch',
                        'target_idx'])
            w.writerows(self.rows)
        with open(os.path.join(d, 'summary.json'), 'w') as fh:
            json.dump(self.summary(), fh, indent=2, ensure_ascii=False)
        self.saved = True
        self.get_logger().info('Session enregistrée dans %s' % d)


def main(args=None):
    rclpy.init(args=args)
    node = SkillAssessment()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
