#!/usr/bin/env python3
"""Analyse hors-ligne d'une ou plusieurs sessions d'entraînement (venv "ismail").

    python tools/analyze_session.py                       # dernière session
    python tools/analyze_session.py ~/.ros/surgsim_logs/etudiant01_*   # plusieurs
    python tools/analyze_session.py --compare             # tableau comparatif de toutes

Produit pour chaque session une figure (trajectoire de la pointe vue de dessus, effort de
contact au cours du temps, profil de vitesse) enregistrée à côté des données.
"""
import argparse
import glob
import json
import os

import warnings

import matplotlib

warnings.filterwarnings('ignore', message='Unable to import Axes3D')

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

LOG_ROOT = os.path.expanduser('~/.ros/surgsim_logs')


def plot_session(d):
    df = pd.read_csv(os.path.join(d, 'trajectory.csv'))
    with open(os.path.join(d, 'summary.json')) as fh:
        summary = json.load(fh)
    dt = np.gradient(df['t'].to_numpy())
    dt[dt <= 0] = np.nan
    speed = np.linalg.norm(np.gradient(df[['tip_x', 'tip_y', 'tip_z']].to_numpy(), axis=0), axis=1) / dt

    fig = plt.figure(figsize=(14, 4.5))
    ax = fig.add_subplot(1, 3, 1)
    sc = ax.scatter(df.tip_x.to_numpy() * 1000, df.tip_y.to_numpy() * 1000, c=df.f_norm.to_numpy(),
                    cmap='inferno', s=4)
    ax.set_aspect('equal')
    ax.set_xlabel('x [mm]'); ax.set_ylabel('y [mm]')
    ax.set_title('Pointe vue de dessus (couleur = |F|)')
    fig.colorbar(sc, ax=ax, shrink=0.8, label='N')

    ax = fig.add_subplot(1, 3, 2)
    ax.plot(df.t.to_numpy(), df.f_norm.to_numpy(), lw=1)
    ax.axhline(2.5, color='r', ls='--', lw=1, label='seuil traumatique')
    for t in summary.get('reach_times_s', []):
        ax.axvline(t, color='g', alpha=0.4)
    ax.set_xlabel('t [s]'); ax.set_ylabel('|F| [N]'); ax.set_title('Effort de contact'); ax.legend()

    ax = fig.add_subplot(1, 3, 3)
    ax.plot(df.t.to_numpy(), pd.Series(speed).rolling(5, center=True).mean().to_numpy() * 1000, lw=1)
    ax.set_xlabel('t [s]'); ax.set_ylabel('v [mm/s]'); ax.set_title('Vitesse de la pointe')

    fig.suptitle('%s — %.1f s, chemin %.0f mm, F max %.2f N, LDLJ %s' % (
        summary['trainee_id'], summary['elapsed_s'], 1000 * summary['path_length_m'],
        summary['max_force_N'], summary.get('log_dimensionless_jerk')))
    fig.tight_layout()
    out = os.path.join(d, 'session.png')
    fig.savefig(out, dpi=120)
    plt.close(fig)
    print('figure :', out)


def compare(dirs):
    rows = []
    for d in dirs:
        with open(os.path.join(d, 'summary.json')) as fh:
            s = json.load(fh)
        s['session'] = os.path.basename(d)
        rows.append(s)
    df = pd.DataFrame(rows).set_index('session')
    cols = ['trainee_id', 'completed', 'elapsed_s', 'path_length_m', 'motion_economy',
            'mean_contact_force_N', 'max_force_N', 'excess_force_events', 'clutch_count',
            'log_dimensionless_jerk']
    print(df[[c for c in cols if c in df.columns]].to_string())
    out = os.path.join(LOG_ROOT, 'comparaison.csv')
    df.to_csv(out)
    print('\ntableau :', out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('sessions', nargs='*')
    p.add_argument('--compare', action='store_true')
    a = p.parse_args()
    dirs = a.sessions or sorted(glob.glob(os.path.join(LOG_ROOT, '*/')), key=os.path.getmtime)
    dirs = [d.rstrip('/') for d in dirs if os.path.exists(os.path.join(d, 'summary.json'))]
    if not dirs:
        raise SystemExit('Aucune session trouvée dans %s' % LOG_ROOT)
    if a.compare:
        compare(dirs)
    else:
        for d in (dirs if a.sessions else dirs[-1:]):
            plot_session(d)


if __name__ == '__main__':
    main()
