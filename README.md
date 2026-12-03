# SurgSim — Simulateur pédagogique de chirurgie robotique (ROS 2 Humble + Gazebo 11)

Base logicielle du projet de thèse de doctorat **« Étude d'un simulateur pédagogique de chirurgie
robotique : modélisation et réalisation »**.

| | |
|---|---|
| **Doctorant** | Ismail Idrissi |
| **Directeur de thèse** | Pr. Abdeljelil Heddat |
| **Co-encadrant** | Pr. Younès Raoui |
| **Laboratoires** | UM6SS (Université Mohammed VI des Sciences et de la Santé) — L3S |

### Description

SurgSim est une plateforme de simulation **modulaire, open-source et économiquement accessible**
destinée à l'apprentissage des gestes de chirurgie robotique. Elle sert de point de départ au
doctorant pour développer, sous ROS 2 et Gazebo, les briques étudiées dans la thèse :

* **Architecture maître-esclave téléopérée** : console maître (virtuelle ou dispositif haptique
  réel) → couplage bilatéral → bras esclave simulé.
* **Bras esclave à centre de mouvement déporté (RCM)** de type *Patient Side Manipulator* :
  2 rotations au trocart, insertion, roulis, poignet, pince — modèles géométriques direct et
  inverse fournis et testés.
* **Retour haptique** fondé sur la mesure des efforts de contact outil/tissu et leur restitution
  contrôlée (filtrage, zone morte, facteur d'échelle, saturation, guides virtuels), avec simulation
  de la compliance de la main de l'opérateur (boucle bilatérale réellement fermée).
* **Environnement chirurgical** : fantôme de tissu mou paramétrable avec un **nodule dur caché**
  (exercice de palpation) et des cibles à atteindre.
* **Évaluation pédagogique objective** : temps, longueur du chemin, économie de mouvement,
  efforts moyens/maximaux, événements d'effort excessif, usage de l'embrayage, fluidité (LDLJ) ;
  enregistrement des sessions et outil d'analyse comparative (courbes d'apprentissage,
  novices vs experts).
* **Geste expert scripté** pour tester la chaîne complète et produire des données de référence
  (perspectives : apprentissage par démonstration / par renforcement, jumeau numérique).

### Aperçu

![Fenêtre Gazebo pendant l'exercice](docs/images/01_fenetre_gazebo.png)

| | |
|---|---|
| ![Vue d'ensemble](docs/images/02_vue_ensemble.png) | ![Pivot autour du RCM](docs/images/03_pivot_rcm.png) |
| **Scène simulée** : bras esclave, trocart (RCM), table et fantôme de tissu | **Contrainte RCM** : l'instrument pivote toujours autour du trocart |

![Séquence du geste expert](docs/images/06_sequence_geste.png)

État : chaîne complète validée en simulation (5/5 cibles atteintes par le geste expert,
temps réel à 1 kHz, discrimination tissu sain / nodule au retour d'effort).

```
projet_ismail/
├── ismail/                  environnement Python (venv) — numpy, scipy, pandas, matplotlib…
├── requirements.txt         dépendances du venv
├── setup_venv.sh            (re)création du venv
└── surgsim_ws/              workspace colcon
    ├── env.sh               à sourcer dans chaque terminal (ROS + venv + workspace + DDS local)
    ├── build.sh             compilation
    ├── tools/analyze_session.py   analyse hors-ligne des sessions (figures, comparaison)
    └── src/
        ├── surgsim_description/   URDF/xacro du bras esclave (PSM à RCM) + RViz
        ├── surgsim_gazebo/        plugin C++ (asservissement PID + capteur d'effort), monde, lancement
        ├── surgsim_teleop/        nœuds Python : téléopération, maître virtuel, métriques, démo
        └── surgsim_bringup/       lancement complet
```

## 1. Installation et compilation

Prérequis (déjà présents sur cette machine) : Ubuntu 22.04, ROS 2 Humble, Gazebo 11,
`gazebo_ros_pkgs`, `xacro`, `robot_state_publisher`, `python3-tk`.
Aucune dépendance supplémentaire `apt` n'est nécessaire (pas de `gazebo_ros2_control`).

```bash
cd ~/projet_ismail
./setup_venv.sh                 # seulement si le venv "ismail" doit être recréé
cd surgsim_ws
./build.sh                      # colcon build (C++ en Release)
source env.sh                   # dans CHAQUE nouveau terminal
colcon test --packages-select surgsim_teleop && colcon test-result --verbose   # 8 tests unitaires
```

> **Particularités de cette machine** (gérées par `env.sh`) :
> * `~/.bashrc` configure un **serveur de découverte DDS distant** (`ROS_DISCOVERY_SERVER`).
>   Sans serveur joignable, les nœuds ne se voient pas : `env.sh` le désactive et fixe
>   `ROS_DOMAIN_ID=42`. Pour garder la configuration réseau : `export SURGSIM_KEEP_DDS=1`.
> * `~/.local` contient un `setuptools` incompatible avec le `packaging` système (échec de
>   `colcon build` des paquets Python) : `env.sh` exporte `PYTHONNOUSERSITE=1`.
> * Ne pas utiliser `--symlink-install` si l'on veut que les nœuds Python tournent avec le venv.

## 2. Lancement

```bash
source ~/projet_ismail/surgsim_ws/env.sh

# Exercice avec la console maître virtuelle (souris/clavier) + Gazebo
ros2 launch surgsim_bringup surgsim.launch.py trainee:=etudiant01

# Geste "expert" automatique (test de la chaîne complète, données de référence)
ros2 launch surgsim_bringup surgsim.launch.py master:=demo

# Sans maître : brancher un vrai dispositif haptique (voir §4)
ros2 launch surgsim_bringup surgsim.launch.py master:=none

# Options : gui:=false (Gazebo sans fenêtre)  rviz:=true  world:=palpation_training_debug.world
# Visualisation cinématique seule (curseurs articulaires, sans physique) :
ros2 launch surgsim_description display.launch.py
```

![Console maître virtuelle](docs/images/07_console_maitre.png)

**Console maître virtuelle** : glisser à la souris dans le plan X/Y, molette ou curseur pour Z ;
clavier : flèches (X/Y), PageUp/PageDown ou W/S (Z), **Espace maintenu = embrayage (clutch)**,
O/C pince, A/D roulis, R/F poignet, Home recentre. La jauge affiche l'effort restitué ;
l'option *« Simuler compliance main »* modélise la main comme un ressort (500 N/m) : la
position publiée cède sous l'effort, la boucle bilatérale est donc réellement fermée.

**Exercice par défaut** : toucher dans l'ordre les 5 disques verts posés sur le tissu
(cible courante en vert dans RViz) sans dépasser 2.5 N. Un **nodule dur invisible**
(raideur ×10) est caché dans le tissu : le trouver uniquement au toucher
(`world:=palpation_training_debug.world` le rend visible pour la correction).

![Exercice de palpation](docs/images/05_palpation_nodule.png)

Après une session : `python tools/analyze_session.py` (figure de la dernière session) ou
`python tools/analyze_session.py --compare` (tableau de toutes les sessions,
`~/.ros/surgsim_logs/comparaison.csv`).

![Analyse d'une session](docs/images/08_analyse_session.png)
*Analyse automatique d'une session (geste expert) : trajectoire de la pointe, effort de contact
lors de chaque appui (sous le seuil traumatique de 2.5 N), profil de vitesse en cloche.*

## 3. Architecture

```
 ┌──────────── CONSOLE MAÎTRE ─────────────┐        ┌──────────── TÉLÉOPÉRATION (teleop) ─────────────┐
 │ virtual_master (Tk)  |  demo_master     │ pose   │ 1. filtre anti-tremblement (passe-bas 6 Hz)     │
 │ |  vrai dispositif haptique (§4)        ├───────►│ 2. échelle ×0.5 + indexation / embrayage        │
 │                                         │ clutch │ 3. repère maître → monde                        │
 │  rend l'effort (visuel / moteurs)       │gripper │ 4. MGI à RCM + butées → consignes articulaires  │
 │                                         │◄───────┤ 5. effort : filtre 15 Hz, zone morte, ×0.6,     │
 └─────────────────────────────────────────┘haptic_ │    saturation 3 N + guide virtuel (butées)      │
                                           feedback └──────────┬───────────────────────▲──────────────┘
                                                   joint_commands                tool_wrench, joint_states
                                                               ▼                       │
 ┌──────────────────────── GAZEBO 11 (ODE 1 kHz) ──────────────┴───────────────────────┴───────────────┐
 │ bras esclave URDF (RCM)  ◄── surgsim_arm_plugin (C++) : PID articulaire 1 kHz, joint_states 250 Hz, │
 │ fantôme de tissu 5×5 tuiles (kp 800 N/m, nodule 8000 N/m)     capteur d'effort sur l'articulation   │
 └──────────────────────────────────────────────────────────────────────────── tool_roll ─────────────┘
            skill_assessment : métriques (temps, chemin, économie, efforts, embrayage, fluidité LDLJ)
```

### Modèle géométrique du bras esclave (`kinematics.py`)
Deux rotations concourantes au trocart (q1 autour de X, q2 autour de Y), une translation
d'insertion q3, puis roulis q4, poignet q5 et deux mâchoires :

* direction de l'instrument : `d = Rx(q1) Ry(q2) [0,0,-1] = [-sin q2, cos q2 sin q1, -cos q2 cos q1]`
* poignet : `p = p_RCM + q3·d` ; MGI : `q3 = |p - p_RCM|`, `q2 = asin(-dx)`, `q1 = atan2(dy, -dz)`
* la contrainte de RCM (l'axe passe toujours par le trocart) est vérifiée par les tests unitaires.

![Chaîne cinématique](docs/images/04_chaine_cinematique.png)

### Topics

| Topic | Type | Sens |
|---|---|---|
| `/master/pose` | `geometry_msgs/PoseStamped` (repère `master` : x droite, y avant, z haut ; roulis/tangage → roulis instrument/poignet) | maître → téléop |
| `/master/gripper` | `std_msgs/Float64` 0 = fermé, 1 = ouvert | maître → téléop |
| `/master/clutch` | `std_msgs/Bool` True = débrayé | maître → téléop |
| `/master/haptic_feedback` | `geometry_msgs/WrenchStamped` (repère maître, N) | téléop → maître |
| `/slave/joint_commands` | `sensor_msgs/JointState` (positions [+ vitesses]) | téléop → Gazebo |
| `/slave/joint_states` | `sensor_msgs/JointState` (250 Hz, effort = couple moteur) | Gazebo → |
| `/slave/tool_wrench` | `geometry_msgs/WrenchStamped` (repère `world`, effort environnement → outil) | Gazebo → |
| `/teleop/slave_target`, `/teleop/status` | consigne cartésienne, état (JSON) | téléop → |
| `/metrics/summary`, `/metrics/markers` | métriques (JSON), cibles RViz | évaluation → |
| `/metrics/reset` | `std_srvs/Trigger` | service |

Les réglages (échelle, filtres, gains d'effort, raideur de main…) sont dans
`surgsim_teleop/config/teleop.yaml` et modifiables à chaud : `ros2 param set /master_slave_teleop force_scale 1.0`.
Les gains PID sont dans `surgsim_description/urdf/psm.gazebo.xacro`.

## 4. Brancher un vrai dispositif maître

Il suffit d'un pilote qui publie `/master/pose`, `/master/gripper`, `/master/clutch` et qui
applique la force reçue sur `/master/haptic_feedback` :
Geomagic Touch / Phantom Omni (pilotes ROS 2 communautaires), Novint Falcon (`libnifalcon`),
ou un maître "maison" (encodeurs + moteurs DC sur ESP32 avec **micro-ROS**). Lancer avec
`master:=none` et adapter `master_frame_yaw` / `motion_scale` à l'espace de travail du dispositif.

## 5. Choix de modélisation à connaître (validés expérimentalement)

* **Solveur ODE `world` (direct)** : le solveur itératif `quick` produit, avec des liens très
  légers (mâchoires), des vibrations et des efforts parasites de ~25 N sans aucun contact.
  Le solveur direct tient le temps réel (facteur 1.00 mesuré).
* **Pas de collision sur la base** du robot : elle est soudée au monde et touche le sol ; ce
  contact crée des contraintes contradictoires qui faisaient exploser la chaîne.
* **Pointe de contact = une sphère** (r = 3 mm) : ODE ajoute un ressort *par point de contact* ;
  avec des boîtes (4 à 8 points) la raideur apparente était multipliée par ~5.
  Raideurs mesurées : tissu sain ≈ 760 N/m, nodule ≈ 11 000 N/m.
* **Capteur d'effort = effort de liaison** de l'articulation `tool_roll` : exact en
  quasi-statique, mais il contient aussi les efforts d'inertie de la partie distale
  (bruit ~1 N lors des mouvements rapides) → filtré à 15 Hz côté téléopération.
* **Asservissement d'insertion raide** (3000 N/m) : en couplage position-position, cette
  raideur est en série avec le tissu ; trop faible, elle masque la différence tissu/nodule.
  Mesure en boucle fermée (main simulée, même geste) : 1.62 N sur tissu sain, 2.18 N sur le nodule.
* `/clock` publié à **1 kHz** (`surgsim_gazebo/config/gazebo_params.yaml`) : à 10 Hz (défaut),
  tous les timers ROS en temps simulé seraient limités à 10 Hz.
* Gravité désactivée sur le bras (compensation idéale) ; préhension non modélisée (les
  mâchoires n'ont qu'une géométrie visuelle).

## 6. Pistes de développement pour l'étudiant (alignées sur les objectifs de la thèse)

1. **Modélisation** — MGD/MGI complets avec le poignet (pointe et non centre du poignet),
   jacobienne analytique, manipulabilité, compensation de gravité réelle (réactiver la gravité).
2. **Retour haptique** — comparer les schémas position-position, position-force (actuel),
   4 canaux ; étudier transparence vs stabilité (passivité, *time-domain passivity*) en
   faisant varier `force_scale`, `hand_stiffness`, la raideur du tissu et un **retard réseau**
   ajouté dans `teleop_node.py` ; ajouter des **guides virtuels** (zones interdites autour d'organes).
3. **Tissus** — remplacer le contact ODE par un modèle viscoélastique (Kelvin-Voigt, Hunt-Crossley)
   calculé dans un plugin, déformation visuelle, coupure ; générer d'autres fantômes avec
   `scripts/generate_world.py --nodule X Y --kp-soft ... --kp-hard ...`.
4. **Exercices** — préhension (collisions de mâchoires, *peg transfer*), suture, suivi de
   trajectoire, caméra endoscopique (plugin caméra Gazebo sur un second bras).
5. **Évaluation pédagogique** — protocole expérimental novices/experts, validité de construit
   des métriques, score global (type GEARS/OSATS), courbes d'apprentissage sur plusieurs sessions
   (`analyze_session.py --compare`).
6. **Perspectives** — jumeau numérique (rejouer des logs sur le robot réel), apprentissage par
   renforcement / par démonstration à partir de `demo_master` et des logs, migration vers
   Gazebo Harmonic + `ros2_control`.
# surgsim_ismail
