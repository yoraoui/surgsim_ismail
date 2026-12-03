#!/usr/bin/env python3
"""Génère le monde Gazebo de l'exercice de palpation / atteinte de cibles.

Le "fantôme" de tissu est une grille de tuiles de collision dont la raideur de
contact (kp, N/m) et l'amortissement (kd) sont paramétrables : on peut ainsi
cacher un nodule dur (tumeur) que l'apprenant doit localiser par le seul retour
haptique. Les cibles visuelles (sans collision) doivent rester cohérentes avec
surgsim_teleop/config/task_targets.yaml.

Usage :
    python3 generate_world.py > ../worlds/palpation_training.world
    python3 generate_world.py --nodule 0.05 0.0 --show-nodule > mon_monde.world
"""
import argparse

TABLE_TOP = 0.75
SUPPORT_H = 0.02
TISSUE_H = 0.03
TILE = 0.05
GRID = 5  # 5 x 5 tuiles -> 0.25 m x 0.25 m

TARGETS = [  # (x, y) sur la surface du tissu, z = surface
    (0.00, 0.00),
    (0.03, 0.03),
    (-0.03, 0.04),
    (-0.04, -0.03),
    (0.04, -0.04),
]


def surface(kp, kd, mu=0.6):
    return f"""
          <surface>
            <contact><ode><kp>{kp}</kp><kd>{kd}</kd><max_vel>0.05</max_vel><min_depth>0.0005</min_depth></ode></contact>
            <friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>
          </surface>"""


def tissue_model(nodule_xy, kp_soft, kp_hard, show_nodule):
    z0 = TABLE_TOP + SUPPORT_H
    zc = z0 + TISSUE_H / 2.0
    half = (GRID - 1) / 2.0
    collisions = []
    for i in range(GRID):
        for j in range(GRID):
            x = (i - half) * TILE
            y = (j - half) * TILE
            hard = abs(x - nodule_xy[0]) < 1e-6 and abs(y - nodule_xy[1]) < 1e-6
            kp, kd = (kp_hard, 60) if hard else (kp_soft, 15)
            collisions.append(f"""
        <collision name="tile_{i}_{j}{'_nodule' if hard else ''}">
          <pose>{x:.3f} {y:.3f} {zc:.4f} 0 0 0</pose>
          <geometry><box><size>{TILE} {TILE} {TISSUE_H}</size></box></geometry>{surface(kp, kd)}
        </collision>""")
    size = GRID * TILE
    nodule_visual = ""
    if show_nodule:
        nodule_visual = f"""
        <visual name="nodule">
          <pose>{nodule_xy[0]} {nodule_xy[1]} {z0 + TISSUE_H + 0.0005:.4f} 0 0 0</pose>
          <geometry><cylinder><radius>{TILE/2*0.8}</radius><length>0.001</length></cylinder></geometry>
          <material><ambient>0.5 0.1 0.1 1</ambient><diffuse>0.6 0.1 0.1 1</diffuse></material>
        </visual>"""
    return f"""
    <!-- Fantôme de tissu mou : grille de {GRID}x{GRID} tuiles (kp souple={kp_soft} N/m, nodule={kp_hard} N/m) -->
    <model name="tissue_phantom">
      <static>true</static>
      <link name="tissue">
        <visual name="tissue_visual">
          <pose>0 0 {zc:.4f} 0 0 0</pose>
          <geometry><box><size>{size} {size} {TISSUE_H}</size></box></geometry>
          <material><ambient>0.85 0.45 0.45 1</ambient><diffuse>0.90 0.55 0.55 1</diffuse><specular>0.3 0.2 0.2 1</specular></material>
        </visual>{nodule_visual}{''.join(collisions)}
      </link>
    </model>"""


def targets_model():
    z = TABLE_TOP + SUPPORT_H + TISSUE_H
    visuals = []
    for k, (x, y) in enumerate(TARGETS):
        visuals.append(f"""
        <visual name="target_{k}">
          <pose>{x} {y} {z + 0.0005:.4f} 0 0 0</pose>
          <geometry><cylinder><radius>0.005</radius><length>0.001</length></cylinder></geometry>
          <material><ambient>0.1 0.8 0.2 1</ambient><diffuse>0.1 0.9 0.2 1</diffuse><emissive>0 0.3 0 1</emissive></material>
        </visual>""")
    return f"""
    <!-- Cibles visuelles (sans collision) — à garder cohérentes avec task_targets.yaml -->
    <model name="targets">
      <static>true</static>
      <link name="targets">{''.join(visuals)}
      </link>
    </model>"""


def world(args):
    support_z = TABLE_TOP + SUPPORT_H / 2.0
    return f"""<?xml version="1.0"?>
<!-- Fichier généré par surgsim_gazebo/scripts/generate_world.py — ne pas éditer à la main -->
<sdf version="1.6">
  <world name="surgsim_palpation">

    <physics name="ode_1khz" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
      <ode>
        <!-- solveur direct "world" : indispensable avec des liens très légers (mâchoires) ;
             "quick" (itératif) produit ici des vibrations et des efforts parasites -->
        <solver><type>world</type><iters>50</iters><sor>1.3</sor></solver>
        <constraints><cfm>0</cfm><erp>0.2</erp><contact_max_correcting_vel>0.1</contact_max_correcting_vel><contact_surface_layer>0.0005</contact_surface_layer></constraints>
      </ode>
    </physics>

    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>

    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.75 0.80 0.85 1</background>
      <shadows>false</shadows>
    </scene>

    <!-- Point de vue "console chirurgien" : face au patient, regard vers le site opératoire -->
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0.45 0.0 1.15 0 0.62 3.14159</pose>
      </camera>
    </gui>

    <!-- Table d'opération -->
    <model name="operating_table">
      <static>true</static>
      <link name="table">
        <collision name="top_col">
          <pose>0 0 {TABLE_TOP - 0.025} 0 0 0</pose>
          <geometry><box><size>0.9 0.6 0.05</size></box></geometry>
        </collision>
        <visual name="top">
          <pose>0 0 {TABLE_TOP - 0.025} 0 0 0</pose>
          <geometry><box><size>0.9 0.6 0.05</size></box></geometry>
          <material><ambient>0.2 0.45 0.45 1</ambient><diffuse>0.25 0.55 0.55 1</diffuse></material>
        </visual>
        <visual name="leg">
          <pose>0 0 {(TABLE_TOP - 0.05) / 2} 0 0 0</pose>
          <geometry><box><size>0.2 0.2 {TABLE_TOP - 0.05}</size></box></geometry>
          <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Support rigide du fantôme -->
    <model name="phantom_support">
      <static>true</static>
      <link name="support">
        <collision name="col">
          <pose>0 0 {support_z} 0 0 0</pose>
          <geometry><box><size>0.30 0.30 {SUPPORT_H}</size></box></geometry>
        </collision>
        <visual name="vis">
          <pose>0 0 {support_z} 0 0 0</pose>
          <geometry><box><size>0.30 0.30 {SUPPORT_H}</size></box></geometry>
          <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material>
        </visual>
      </link>
    </model>
{tissue_model(args.nodule, args.kp_soft, args.kp_hard, args.show_nodule)}
{targets_model()}
  </world>
</sdf>
"""


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--nodule', nargs=2, type=float, default=[0.05, 0.0],
                   help='centre (x y) de la tuile dure, multiple de 0.05 (défaut 0.05 0.0)')
    p.add_argument('--kp-soft', type=float, default=800.0, help='raideur tissu sain [N/m]')
    p.add_argument('--kp-hard', type=float, default=8000.0, help='raideur nodule [N/m]')
    p.add_argument('--show-nodule', action='store_true', help='rendre le nodule visible')
    print(world(p.parse_args()))


if __name__ == '__main__':
    main()
