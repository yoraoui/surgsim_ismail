"""Console maître virtuelle (Tkinter) — remplace un bras haptique physique.

Publie exactement les mêmes topics qu'un pilote de dispositif réel
(Geomagic Touch, Novint Falcon, maître "maison" à base d'Arduino/ESP32...) :
    /master/pose (PoseStamped, repère 'master' : x=droite, y=avant, z=haut)
    /master/gripper (Float64, 0=fermé, 1=ouvert)
    /master/clutch  (Bool, True = pédale d'embrayage enfoncée)
et s'abonne à /master/haptic_feedback (WrenchStamped).

Sans moteur, l'effort est "rendu" de deux façons :
  * visuellement (flèche, jauge, code couleur : pseudo-haptique)
  * mécaniquement simulé : la main est modélisée par un ressort de raideur
    k_main ; la position publiée vaut  x_main - F / k_main  ->  la boucle
    bilatérale est réellement fermée (étude stabilité / transparence possible).

Commandes clavier : flèches = X/Y, PageUp/PageDown (ou W/S) = Z,
                    Espace (maintenu) = embrayage, O / C = ouvrir / fermer la pince,
                    A / D = roulis, R / F = poignet, Home = recentrer.
"""
import json
import math
import threading
import tkinter as tk

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String

PAD = 380  # pixels


def rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class MasterRosInterface(Node):
    def __init__(self):
        super().__init__('virtual_master')
        self.declare_parameter('workspace_radius', 0.10)
        self.declare_parameter('publish_rate', 100.0)
        self.declare_parameter('simulate_hand_compliance', True)
        self.declare_parameter('hand_stiffness', 500.0)   # [N/m]
        self.declare_parameter('force_warning', 2.0)      # [N]
        self.pose_pub = self.create_publisher(PoseStamped, '/master/pose', 10)
        self.grip_pub = self.create_publisher(Float64, '/master/gripper', 10)
        self.clutch_pub = self.create_publisher(Bool, '/master/clutch', 10)
        self.create_subscription(WrenchStamped, '/master/haptic_feedback', self._on_force, 10)
        self.create_subscription(String, '/teleop/status', self._on_status, 10)
        self.create_subscription(String, '/metrics/summary', self._on_metrics, 10)
        self.force = np.zeros(3)
        self.status = {}
        self.metrics = {}
        self.lock = threading.Lock()

    def _on_force(self, msg):
        with self.lock:
            self.force = np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z])

    def _on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
        except ValueError:
            pass

    def _on_metrics(self, msg):
        try:
            self.metrics = json.loads(msg.data)
        except ValueError:
            pass

    def publish(self, pos, rpy, grip, clutch):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'master'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in pos)
        q = rpy_to_quat(*rpy)
        msg.pose.orientation.x, msg.pose.orientation.y = q[0], q[1]
        msg.pose.orientation.z, msg.pose.orientation.w = q[2], q[3]
        self.pose_pub.publish(msg)
        self.grip_pub.publish(Float64(data=float(grip)))
        self.clutch_pub.publish(Bool(data=bool(clutch)))


class MasterGui:
    def __init__(self, node: MasterRosInterface):
        self.node = node
        self.R = node.get_parameter('workspace_radius').value
        self.period_ms = int(1000.0 / node.get_parameter('publish_rate').value)
        self.hand = np.zeros(3)          # position "voulue" par la main
        self.master = np.zeros(3)        # position effective du maître (après compliance)
        self.clutch_key = False

        self.root = tk.Tk()
        self.root.title('SurgSim — Console maître virtuelle')
        self.root.configure(bg='#202428')
        style = dict(bg='#202428', fg='#e8e8e8')

        left = tk.Frame(self.root, bg='#202428')
        left.grid(row=0, column=0, padx=8, pady=8)
        tk.Label(left, text='Plan X / Y (glisser à la souris)', **style).pack()
        self.pad = tk.Canvas(left, width=PAD, height=PAD, bg='#2d3238', highlightthickness=0)
        self.pad.pack()
        self.pad.bind('<B1-Motion>', self._on_drag)
        self.pad.bind('<Button-1>', self._on_drag)
        self.pad.bind('<MouseWheel>', self._on_wheel)
        self.pad.bind('<Button-4>', lambda e: self._nudge(2, +0.004))
        self.pad.bind('<Button-5>', lambda e: self._nudge(2, -0.004))

        mid = tk.Frame(self.root, bg='#202428')
        mid.grid(row=0, column=1, padx=4, pady=8, sticky='ns')
        tk.Label(mid, text='Z', **style).pack()
        self.z_scale = tk.Scale(mid, from_=self.R, to=-self.R, resolution=0.001, length=PAD - 20,
                                command=self._on_z, showvalue=False, bg='#202428', fg='#e8e8e8',
                                troughcolor='#2d3238', highlightthickness=0)
        self.z_scale.pack()

        right = tk.Frame(self.root, bg='#202428')
        right.grid(row=0, column=2, padx=8, pady=8, sticky='n')
        tk.Label(right, text='Effort restitué', **style).pack()
        self.fbar = tk.Canvas(right, width=180, height=200, bg='#2d3238', highlightthickness=0)
        self.fbar.pack(pady=4)
        self.flabel = tk.Label(right, text='|F| = 0.00 N', font=('Helvetica', 14, 'bold'), **style)
        self.flabel.pack()
        self.status_label = tk.Label(right, text='', justify='left', font=('Courier', 10), **style)
        self.status_label.pack(pady=6, anchor='w')

        bottom = tk.Frame(self.root, bg='#202428')
        bottom.grid(row=1, column=0, columnspan=3, padx=8, pady=4, sticky='we')
        self.roll = self._slider(bottom, 'Roulis instrument [rad]', -math.pi, math.pi, 0, 0)
        self.pitch = self._slider(bottom, 'Poignet [rad]', -1.4, 1.4, 0, 1)
        self.grip = self._slider(bottom, 'Pince (0=fermée, 1=ouverte)', 0.0, 1.0, 0, 2)
        self.clutch_var = tk.BooleanVar(value=False)
        tk.Checkbutton(bottom, text='Embrayage (clutch)', variable=self.clutch_var,
                       selectcolor='#444', **style).grid(row=0, column=3, padx=10)
        self.compliance_var = tk.BooleanVar(
            value=node.get_parameter('simulate_hand_compliance').value)
        tk.Checkbutton(bottom, text='Simuler compliance main', variable=self.compliance_var,
                       selectcolor='#444', **style).grid(row=1, column=3, padx=10)
        tk.Button(bottom, text='Recentrer (Home)', command=self._recenter).grid(row=2, column=3)

        for key, fn in {
            '<Left>': lambda e: self._nudge(0, -0.003), '<Right>': lambda e: self._nudge(0, 0.003),
            '<Up>': lambda e: self._nudge(1, 0.003), '<Down>': lambda e: self._nudge(1, -0.003),
            '<Prior>': lambda e: self._nudge(2, 0.003), '<Next>': lambda e: self._nudge(2, -0.003),
            'w': lambda e: self._nudge(2, 0.003), 's': lambda e: self._nudge(2, -0.003),
            'o': lambda e: self.grip.set(min(1.0, self.grip.get() + 0.1)),
            'c': lambda e: self.grip.set(max(0.0, self.grip.get() - 0.1)),
            'a': lambda e: self.roll.set(self.roll.get() - 0.1),
            'd': lambda e: self.roll.set(self.roll.get() + 0.1),
            'r': lambda e: self.pitch.set(self.pitch.get() + 0.05),
            'f': lambda e: self.pitch.set(self.pitch.get() - 0.05),
            '<Home>': lambda e: self._recenter(),
            '<KeyPress-space>': lambda e: self._set_clutch_key(True),
            '<KeyRelease-space>': lambda e: self._set_clutch_key(False),
        }.items():
            self.root.bind(key, fn)

        self.root.protocol('WM_DELETE_WINDOW', self.root.quit)
        self.root.after(self.period_ms, self._tick)

    # ---------------------------------------------------------------- widgets
    def _slider(self, parent, label, lo, hi, init, row):
        tk.Label(parent, text=label, bg='#202428', fg='#e8e8e8').grid(row=row, column=0, sticky='w')
        s = tk.Scale(parent, from_=lo, to=hi, resolution=0.01, orient='horizontal', length=420,
                     bg='#202428', fg='#e8e8e8', troughcolor='#2d3238', highlightthickness=0)
        s.set(init)
        s.grid(row=row, column=1, columnspan=2)
        return s

    def _px(self, x, y):
        return (PAD / 2 + x / self.R * PAD / 2, PAD / 2 - y / self.R * PAD / 2)

    def _on_drag(self, e):
        self.hand[0] = np.clip((e.x - PAD / 2) / (PAD / 2) * self.R, -self.R, self.R)
        self.hand[1] = np.clip(-(e.y - PAD / 2) / (PAD / 2) * self.R, -self.R, self.R)

    def _on_wheel(self, e):
        self._nudge(2, 0.004 if e.delta > 0 else -0.004)

    def _on_z(self, v):
        self.hand[2] = float(v)

    def _nudge(self, axis, dv):
        self.hand[axis] = float(np.clip(self.hand[axis] + dv, -self.R, self.R))
        if axis == 2:
            self.z_scale.set(self.hand[2])

    def _recenter(self):
        self.hand[:] = 0.0
        self.z_scale.set(0.0)

    def _set_clutch_key(self, v):
        self.clutch_key = v

    # ---------------------------------------------------------------- boucle
    def _tick(self):
        with self.node.lock:
            f = self.node.force.copy()
        clutch = self.clutch_var.get() or self.clutch_key
        if self.compliance_var.get():
            k = self.node.get_parameter('hand_stiffness').value
            offset = np.clip(f / k, -0.03, 0.03)   # la main "cède" sous l'effort
            self.master = self.hand + offset
        else:
            self.master = self.hand.copy()
        self.node.publish(self.master, (self.roll.get(), self.pitch.get(), 0.0),
                          self.grip.get(), clutch)
        self._draw(f, clutch)
        self.root.after(self.period_ms, self._tick)

    def _draw(self, f, clutch):
        c = self.pad
        c.delete('all')
        for k in range(1, 4):
            r = k * PAD / 8
            c.create_oval(PAD / 2 - r, PAD / 2 - r, PAD / 2 + r, PAD / 2 + r, outline='#3c434b')
        c.create_line(PAD / 2, 0, PAD / 2, PAD, fill='#3c434b')
        c.create_line(0, PAD / 2, PAD, PAD / 2, fill='#3c434b')
        hx, hy = self._px(*self.hand[:2])
        mx, my = self._px(*self.master[:2])
        c.create_oval(hx - 9, hy - 9, hx + 9, hy + 9, outline='#6fa8dc', width=2)
        color = '#999999' if clutch else '#4caf50'
        rad = 6 + 4 * (self.master[2] + self.R) / (2 * self.R)   # taille ~ hauteur
        c.create_oval(mx - rad, my - rad, mx + rad, my + rad, fill=color, outline='')
        fn = float(np.linalg.norm(f))
        if fn > 1e-3:
            c.create_line(mx, my, mx + 40 * f[0], my - 40 * f[1], fill='#ff5252', width=3,
                          arrow=tk.LAST)
        c.create_text(8, 10, anchor='w', fill='#bbbbbb',
                      text='z = %+.3f m   %s' % (self.master[2], 'DÉBRAYÉ' if clutch else 'couplé'))

        # jauge Fz + norme
        b = self.fbar
        b.delete('all')
        fmax = 3.0
        warn = self.node.get_parameter('force_warning').value
        b.create_line(0, 100, 180, 100, fill='#555')
        h = max(-1.0, min(1.0, f[2] / fmax)) * 95
        b.create_rectangle(20, 100, 70, 100 - h, fill='#ff9800', outline='')
        b.create_text(45, 190, text='Fz', fill='#ddd')
        hn = min(1.0, fn / fmax) * 180
        col = '#4caf50' if fn < 0.5 * warn else ('#ffc107' if fn < warn else '#f44336')
        b.create_rectangle(110, 190 - hn, 160, 190, fill=col, outline='')
        b.create_text(135, 10, text='|F|', fill='#ddd')
        self.flabel.configure(text='|F| = %.2f N%s' % (fn, '  TROP FORT !' if fn >= warn else ''),
                              fg=col)

        st = self.node.status
        mt = self.node.metrics
        lines = ['Téléop : %s' % st.get('state', '—')]
        if st.get('saturation'):
            lines.append('  limite espace de travail')
        if mt:
            lines += ['Cibles  : %s/%s' % (mt.get('targets_reached', 0), mt.get('targets_total', 0)),
                      'Temps   : %.1f s' % mt.get('elapsed_s', 0.0),
                      'Chemin  : %.3f m' % mt.get('path_length_m', 0.0),
                      'F max   : %.2f N' % mt.get('max_force_N', 0.0),
                      'Excès F : %d' % mt.get('excess_force_events', 0)]
            if mt.get('completed'):
                lines.append('>>> EXERCICE TERMINÉ <<<')
        self.status_label.configure(text='\n'.join(lines))

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = MasterRosInterface()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        MasterGui(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
