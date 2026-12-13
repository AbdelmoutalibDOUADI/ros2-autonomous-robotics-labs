# Robotique Avancée pour les Systèmes Autonomes — Travaux pratiques ROS 2

Ce dépôt contient le package ROS 2 `robotics_labs`, qui regroupe mes travaux pratiques (TP1 à TP5) du module
« Robotique Avancée pour les Systèmes Autonomes » suivi en 5e année à l'ESIX Normandie.

Les TP sont réalisés sous **ROS 2 Jazzy** (Ubuntu 24.04) avec un **TurtleBot 4 simulé** : le modèle du robot est
affiché dans RViz2 grâce à `turtlebot4_description`, et les capteurs (encodeurs de roues, GPS, LiDAR, IMU) sont
simulés par des nœuds Python fournis avec le sujet.

| TP  | Thème                                              | Nœuds principaux                              |
|-----|----------------------------------------------------|-----------------------------------------------|
| TP1 | Cinématique différentielle et odométrie            | `odometry_node`, `mock_sensor_node.py`        |
| TP2 | Géoréférencement GNSS (WGS84 → ECEF → ENU)          | `gps_georef_node`, `mock_sensor_node.py`      |
| TP3 | Contrôle réactif à partir d'un LiDAR 2D            | `lidar_reactive_node`, `mock_maze_sim.py`     |
| TP4 | Fusion de capteurs par filtre de Kalman étendu     | `ekf_node` (robot_localization), `fusion_evaluator_node`, `mock_fusion_sim.py` |
| TP5 | SLAM avec slam_toolbox                             | `slam_toolbox`, `slam_monitor_node`, `mock_slam_sim.py` |

---

## Contributions

Le tableau ci-dessous distingue le code fourni par l'enseignant de mon travail personnel. Chemins relatifs à
`src/robotics_labs/` (sauf `README.md` et `.gitignore`, à la racine du dépôt).

- **Fourni** : fichier fourni avec le sujet, utilisé sans modification (ou avec une simple correction).
- **Squelette complété** : fichier fourni avec des TODO, que j'ai complétés.
- **Écrit par moi** : fichier écrit ou maintenu entièrement par moi.

| Fichier | Origine | Mon travail |
|---------|---------|-------------|
| `scripts/mock_maze_sim.py` | Fourni | — |
| `scripts/mock_fusion_sim.py` | Fourni | — |
| `scripts/mock_slam_sim.py` | Fourni | — |
| `launch/slam_launch.py` | Fourni | — |
| `maps/maze.png` | Fourni | — |
| `scripts/mock_sensor_node.py` | Fourni | Correction pour le rendre fonctionnel (`import rclcpp` → `rclpy`, indentation) |
| `src/kinematics_model.cpp` | Squelette complété | TP1 : cinématique directe et inverse |
| `src/odometry_node.cpp` | Squelette complété | TP1 : subscriber `/joint_states`, extraction sécurisée des vitesses de roues, intégration d'Euler, publication de `/odom` et de la TF `odom → base_link` |
| `launch/mock_launch.py` | Squelette complété | TP1 : ajout des nœuds et de la configuration RViz |
| `src/coordinate_converter.cpp` | Squelette complété | TP2 : conversions WGS84 → ECEF → ENU |
| `src/gps_georef_node.cpp` | Squelette complété | TP2 : origine locale, publication de `/gps/local_pose` |
| `src/parser_nmea.cpp` | Squelette complété | TP2 bonus : checksum XOR, trame GGA ; ajout personnel de `parseRMC()` (vitesse, cap) et d'un `main()` de test |
| `src/lidar_reactive_node.cpp` | Squelette complété | TP3 : freinage d'urgence, contrôleur proportionnel, évitement par 3 secteurs angulaires (TODO 7 optionnel non réalisé) |
| `launch/mock_reactive_launch.py` | Squelette complété | TP3 : ajout du nœud réactif |
| `src/fusion_evaluator_node.cpp` | Squelette complété | TP4 : erreur d'estimation, trajectoire `/path/filtered` |
| `config/ekf_config.yaml` | Squelette complété | TP4 : matrices de fusion roues + IMU + GPS, mode 2D |
| `launch/launch_tp4_ekf.py` | Squelette complété | TP4 : activation de l'EKF |
| `src/slam_monitoring.cpp` | Squelette complété | TP5 : trajectoires `/path/odom_raw` et `/path/slam`, `lookupTransform` `map → base_link`, dérive compensée, surface explorée |
| `config/slam_params_solution.yaml` | Squelette complété | TP5 : les 4 blocs TODO du modèle fourni |
| `CMakeLists.txt` | Écrit par moi | Ajout des exécutables, scripts et dossiers installés au fil des TP |
| `package.xml` | Écrit par moi | Ajout des dépendances au fil des TP |
| `config/*.rviz` | Écrit par moi | Configurations RViz des TP |
| `README.md` | Écrit par moi | Documentation du dépôt |
| `.gitignore` | Écrit par moi | Exclusion des artefacts de compilation |

Les énoncés et le code fourni appartiennent à l'enseignant, **Josselin Guéneron** (ESIX Normandie / Université
de Caen), et sont réutilisés ici dans un cadre pédagogique.

---

## Prérequis

- Ubuntu 24.04 avec **ROS 2 Jazzy** installé (`/opt/ros/jazzy`)
- `colcon` (outil de compilation)
- Paquets complémentaires :

```bash
sudo apt install \
  ros-jazzy-turtlebot4-description \
  ros-jazzy-robot-localization \
  ros-jazzy-rviz2 \
  ros-jazzy-slam-toolbox \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-nav2-map-server \
  python3-numpy \
  python3-pil
```

- `turtlebot4_description` : modèle URDF du TurtleBot 4 (inclus par tous les fichiers launch)
- `robot_localization` : nœud `ekf_node` utilisé au TP4
- `rviz2` : visualisation
- `python3-numpy` : utilisé par les simulateurs des TP3 et TP5
- `slam_toolbox` : SLAM 2D par graphe de poses utilisé au TP5
- `teleop_twist_keyboard` : téléopération du robot au clavier (TP5)
- `nav2_map_server` : sauvegarde de la carte construite (`map_saver_cli`, TP5)
- `python3-pil` : lecture de l'image du labyrinthe (`maps/maze.png`) par le simulateur du TP5

---

## Installation et compilation

Le package doit être placé dans le dossier `src/` d'un workspace ROS 2 (par exemple `~/ros2_ws`).

```bash
# 1. Cloner le dépôt
#    - option A : le dépôt devient le workspace
git clone https://github.com/AbdelmoutalibDOUADI/ros2-autonomous-robotics-labs.git ~/ros2_ws
#    - option B : dans le src/ d'un workspace existant
#      (colcon détecte le package récursivement dans src/)
cd ~/ros2_ws/src
git clone https://github.com/AbdelmoutalibDOUADI/ros2-autonomous-robotics-labs.git

# 2. Sourcer ROS 2
source /opt/ros/jazzy/setup.bash

# 3. Compiler DEPUIS LA RACINE DU WORKSPACE (et non depuis src/)
cd ~/ros2_ws
colcon build --packages-select robotics_labs

# 4. Sourcer l'environnement du workspace (dans chaque nouveau terminal)
source install/setup.bash
```

Important : `colcon build` doit toujours être lancé depuis `~/ros2_ws`. Lancé depuis `~/ros2_ws/src`, il crée des
dossiers `build/`, `install/` et `log/` parasites dans `src/` (voir « Problèmes fréquents »).

---

## Arborescence du package

```
src/robotics_labs/
├── CMakeLists.txt              # Déclaration des 5 exécutables C++ et installation scripts/launch/config/maps
├── package.xml                 # Métadonnées et dépendances du package
├── src/
│   ├── kinematics_model.cpp    # TP1 - Modèle cinématique différentiel (direct et inverse)
│   ├── odometry_node.cpp       # TP1 - Nœud d'odométrie (/joint_states -> /odom + TF odom->base_link)
│   ├── coordinate_converter.cpp# TP2 - Conversions WGS84 -> ECEF -> ENU
│   ├── gps_georef_node.cpp     # TP2 - Nœud de géoréférencement (/gps/fix -> /gps/local_pose)
│   ├── parser_nmea.cpp         # TP2 - Bonus : parser de trames NMEA GGA/RMC (hors CMakeLists)
│   ├── lidar_reactive_node.cpp # TP3 - Contrôle réactif LiDAR (/scan -> /cmd_vel)
│   ├── fusion_evaluator_node.cpp # TP4 - Évaluation de l'EKF (erreur + trajectoire filtrée)
│   └── slam_monitoring.cpp     # TP5 - Suivi du SLAM (trajectoires, dérive, surface explorée)
├── scripts/                    # Simulateurs fournis avec le sujet
│   ├── mock_sensor_node.py     # TP1/TP2 - Faux encodeurs de roues et faux GPS
│   ├── mock_maze_sim.py        # TP3 - Labyrinthe 2D, LiDAR simulé, carte d'occupation
│   ├── mock_fusion_sim.py      # TP4 - Vérité terrain, odométrie roues, IMU, GPS local
│   └── mock_slam_sim.py        # TP5 - Labyrinthe 15 m x 15 m, LiDAR 360°, odométrie dérivante
├── launch/
│   ├── mock_launch.py          # TP1 + TP2
│   ├── mock_reactive_launch.py # TP3
│   ├── launch_tp4_ekf.py       # TP4
│   └── slam_launch.py          # TP5
├── config/
│   ├── config.rviz             # Configuration RViz chargée par mock_launch.py (TP1/TP2)
│   ├── tp_robotics.rviz        # Configuration RViz complète (TP1 à TP4), à charger manuellement
│   ├── ekf_config.yaml         # TP4 - Paramètres du filtre EKF (robot_localization)
│   ├── slam_params_solution.yaml # TP5 - Paramètres de slam_toolbox
│   └── slam_config.rviz        # TP5 - Configuration RViz du SLAM, à charger manuellement
└── maps/
    ├── maze.png                # TP5 - Image du labyrinthe utilisée par le simulateur
    ├── maze_slam_map.pgm       # TP5 - Carte construite par slam_toolbox et sauvegardée
    └── maze_slam_map.yaml      # TP5 - Métadonnées de la carte sauvegardée (résolution, origine)
```

Note : les fichiers `kinematics_model.cpp` et `coordinate_converter.cpp` sont inclus par `#include`,
conformément aux squelettes fournis ; une version avec en-têtes `.hpp` serait plus conventionnelle.

---

## TP1 — Cinématique différentielle et odométrie

### Objectif

Modéliser la cinématique d'un robot à entraînement différentiel, puis estimer la pose du robot (x, y, θ) par
intégration des vitesses de roues (odométrie).

### Fichiers concernés

- `src/kinematics_model.cpp` : classe `KinematicsModel`
  - cinématique directe : `v = r (ω_r + ω_l) / 2` et `ω = r (ω_r − ω_l) / (2b)`
  - cinématique inverse : `ω_r = (v + b·ω) / r` et `ω_l = (v − b·ω) / r`
- `src/odometry_node.cpp` : nœud `odometry_node`
  - paramètres du TurtleBot 4 : rayon de roue **r = 0.036 m**, demi-entraxe **b = 0.1165 m**
  - lecture des vitesses `wheel_left_joint` / `wheel_right_joint` avec vérification de la taille de `velocity`
  - `dt` calculé à partir de l'horodatage des messages, intégration d'Euler
  - publication de l'odométrie et de la transformation TF `odom → base_link`
  - le timer de l'exercice 3 (consignes fixes v = 0.5 m/s, ω = 0.1 rad/s) est conservé mais désactivé
- `scripts/mock_sensor_node.py` : publie à 20 Hz des vitesses de roues constantes
  (ω_l = 8 rad/s, ω_r = 12 rad/s)
- `launch/mock_launch.py`

### Topics

| Sens    | Topic            | Type                       |
|---------|------------------|----------------------------|
| Entrée  | `/joint_states`  | `sensor_msgs/JointState`   |
| Sortie  | `/odom`          | `nav_msgs/Odometry`        |
| Sortie  | `/tf`            | `odom → base_link`         |

### Lancement

```bash
ros2 launch robotics_labs mock_launch.py
```

Ce launch démarre `mock_sensor_node.py`, `odometry_node`, `gps_georef_node` (TP2), la description du
TurtleBot 4 et RViz2 avec `config/config.rviz`.

### Résultat attendu

Avec ω_l = 8 rad/s et ω_r = 12 rad/s :

- v = 0.036 × (12 + 8) / 2 = **0.36 m/s**
- ω = 0.036 × (12 − 8) / (2 × 0.1165) ≈ **0.618 rad/s**
- le robot décrit un **cercle de rayon R = v / ω ≈ 0.58 m**

Vérification :

```bash
ros2 topic echo /odom --field twist.twist
```

---

## TP2 — Géoréférencement GNSS (WGS84 → ECEF → ENU)

### Objectif

Convertir les positions GPS (latitude, longitude, altitude) en coordonnées métriques locales exploitables par le
robot, dans un repère East-North-Up centré sur le premier point reçu.

### Fichiers concernés

- `src/coordinate_converter.cpp` : classe `CoordinateConverter`
  - ellipsoïde WGS84 : a = 6 378 137 m, f = 1 / 298.257223563, e² = 2f − f²
  - `geodeticToEcef()` : conversion géodésique → ECEF avec le rayon de courbure N
  - `ecefToEnu()` : différence avec l'origine puis rotation vers le repère local ENU
- `src/gps_georef_node.cpp` : nœud `gps_georef_node`
  - ignore les messages sans fix (`STATUS_NO_FIX`)
  - le premier point reçu définit l'origine locale (sauvegardée en radians et en ECEF)
  - les points suivants sont convertis en ENU et publiés (`frame_id = odom`, `child_frame_id = gps_link`)
- `scripts/mock_sensor_node.py` : publie un faux GPS décrivant un cercle d'environ 10 m autour d'un point de
  référence (48.8584° N, 2.2945° E, 35 m)

### Topics

| Sens    | Topic              | Type                       |
|---------|--------------------|----------------------------|
| Entrée  | `/gps/fix`         | `sensor_msgs/NavSatFix`    |
| Sortie  | `/gps/local_pose`  | `nav_msgs/Odometry`        |

### Lancement

Le nœud est lancé par le même fichier que le TP1 :

```bash
ros2 launch robotics_labs mock_launch.py
ros2 topic echo /gps/local_pose --field pose.pose.position
```

### Résultat attendu

Le message « Origine GPS locale enregistree ! » s'affiche au premier point, puis `/gps/local_pose` publie des
positions de l'ordre de la dizaine de mètres en Est/Nord (trajectoire circulaire du faux GPS), avec une faible
variation en altitude. La configuration `config.rviz` contient un affichage Odometry sur `/gps/local_pose`.

### Bonus — Parser NMEA

`src/parser_nmea.cpp` contient la structure `GpsData` et la classe `NmeaParser`. Ce fichier est un programme
autonome, indépendant de ROS, et n'est volontairement **pas déclaré dans le `CMakeLists.txt`**.

- `verifyChecksum()` : recalcule le checksum par un XOR sur tous les caractères compris entre `$` et `*`, puis
  le compare à la valeur hexadécimale à deux chiffres qui suit le `*`.
- `parseGGA()` : vérifie le checksum et le type de trame, puis extrait l'heure UTC, la latitude, la longitude,
  l'altitude et la qualité du fix. Les coordonnées sont converties du format `DDMM.MMMM` (ou `DDDMM.MMMM`) en
  degrés décimaux, avec un signe négatif pour les hémisphères S et W. Une trame sans fix est marquée non valide.
- `parseRMC()` : extrait l'heure UTC, le statut (`A` = valide, `V` = invalide), la position, la vitesse au sol
  en nœuds et en m/s (1 nœud = 0.514444 m/s) et le cap en degrés.
- `main()` : programme de test sur une trame GGA, une trame RMC et une trame GGA au checksum corrompu.

Compilation et exécution (depuis la racine du workspace) :

```bash
g++ -std=c++17 src/robotics_labs/src/parser_nmea.cpp -o parser_nmea && ./parser_nmea
```

Sortie obtenue :

```
GGA valide=1 heure=123519 lat=48.117300 lon=11.516667 alt=545.400000 m fix=1
RMC valide=1 heure=123519 vitesse=22.400000 noeuds (11.523546 m/s) cap=84.400000 deg
Trame corrompue -> valide=0
```

---

## TP3 — Contrôle réactif à partir d'un LiDAR

### Objectif

Faire naviguer le robot dans un labyrinthe 2D à partir des seules mesures LiDAR, sans carte ni planification,
en construisant progressivement une loi de commande réactive.

### Fichiers concernés

- `src/lidar_reactive_node.cpp` : nœud `lidar_reactive_node` (nom ROS `reactive_node`)
- `scripts/mock_maze_sim.py` : simulateur fourni
  - labyrinthe de 5 m × 5 m (grille 100 × 100, résolution 5 cm), robot initialement en (0.5, 0.5)
  - LiDAR simulé par lancer de rayons : champ de vision de −90° à +90°, résolution 1°, portée 0.1 à 8 m
  - intégration cinématique de `/cmd_vel` à 20 Hz avec détection de collision basique
  - publication de la carte d'occupation à 1 Hz et des TF `odom → base_link → lidar_link`
- `launch/mock_reactive_launch.py` : description du TurtleBot 4, TF statique `map → odom`, simulateur,
  nœud réactif et RViz2

### Topics

| Sens    | Topic       | Type                        |
|---------|-------------|-----------------------------|
| Entrée  | `/scan`     | `sensor_msgs/LaserScan`     |
| Sortie  | `/cmd_vel`  | `geometry_msgs/Twist`       |
| (simulateur) | `/map` | `nav_msgs/OccupancyGrid`   |

Les mesures non finies ou hors de `[range_min, range_max]` sont ignorées.

### Étapes réalisées

1. **Freinage tout-ou-rien (bang-bang)** : le robot avance à 0.2 m/s tant que la distance minimale mesurée est
   supérieure à un seuil (0.3 m dans le code actuel), et s'arrête sinon.
2. **Contrôleur proportionnel** : `v = Kp · (d_min − d_seuil)` avec Kp = 0.5, d_seuil = 0.4 m, saturé entre
   0 et 0.2 m/s, pour un ralentissement progressif à l'approche d'un obstacle.
3. **Évitement par 3 secteurs** : le scan est découpé en zone **Face** (−30° à +30°), **Gauche** (+30° à +90°)
   et **Droite** (−90° à −30°), et le minimum de chaque zone est calculé.
   - si la zone Face est dégagée (≥ 0.5 m) : avance à 0.2 m/s, sans rotation ;
   - sinon : arrêt et rotation sur place à ±0.5 rad/s du côté le plus dégagé.

Dans le code, les étapes 1 et 2 sont toujours calculées mais leur commande est écrasée par la logique de
l'étape 3, qui est celle effectivement publiée. L'exercice optionnel (contrôle angulaire proportionnel pour se
centrer dans les couloirs) n'est pas implémenté.

### Lancement

```bash
ros2 launch robotics_labs mock_reactive_launch.py
```

RViz2 est lancé sans configuration : ajouter les affichages indiqués dans « Configuration RViz », ou charger
`config/tp_robotics.rviz` (qui contient l'affichage Map).

### Résultat attendu

Le robot avance en ligne droite dans le labyrinthe, s'arrête devant un mur, pivote vers le côté le plus dégagé
puis repart, sans entrer en collision avec les murs.

---

## TP4 — Fusion de capteurs par filtre de Kalman étendu (EKF)

### Objectif

Mettre en évidence la dérive de l'odométrie à roues, puis la corriger en fusionnant plusieurs capteurs avec le
nœud `ekf_node` du package `robot_localization`, et mesurer l'erreur d'estimation par rapport à la vérité terrain.

### Fichiers concernés

- `config/ekf_config.yaml` : configuration du filtre (mode 2D, 30 Hz, `world_frame = odom`)
- `src/fusion_evaluator_node.cpp` : nœud `fusion_evaluator_node`
  - reconstruit la trajectoire estimée par l'EKF (limitée à 600 poses) et la publie
  - calcule l'erreur euclidienne entre la position estimée et la vérité terrain, affichée tous les 30 messages
- `scripts/mock_fusion_sim.py` : simulateur fourni
  - circuit cyclique de 28 s (lignes droites et virages)
  - odométrie roues volontairement biaisée : facteur d'échelle 0.96 sur v et biais de 0.035 rad/s sur ω, plus bruit
  - IMU à 50 Hz (lacet et vitesse angulaire peu bruités)
  - GPS local à 2 Hz (bruit gaussien σ = 0.4 m), désactivable par le paramètre `gps_blackout`
- `launch/launch_tp4_ekf.py` : description du TurtleBot 4, simulateur, `ekf_node`, `fusion_evaluator_node`, RViz2

### Topics

| Sens            | Topic                   | Type                  | Rôle                                   |
|-----------------|-------------------------|-----------------------|----------------------------------------|
| Entrée EKF      | `/odom/wheel`           | `nav_msgs/Odometry`   | odométrie roues (`odom0`)              |
| Entrée EKF      | `/imu/data`             | `sensor_msgs/Imu`     | centrale inertielle (`imu0`)           |
| Entrée EKF      | `/gps/odom`             | `nav_msgs/Odometry`   | GPS local ENU (`odom1`)                |
| Sortie EKF      | `/odometry/filtered`    | `nav_msgs/Odometry`   | état estimé                            |
| Référence       | `/ground_truth/odom`    | `nav_msgs/Odometry`   | vérité terrain                         |
| Visualisation   | `/path/ground_truth`    | `nav_msgs/Path`       | trajectoire réelle                     |
| Visualisation   | `/path/wheel_odom`      | `nav_msgs/Path`       | trajectoire de l'odométrie seule       |
| Visualisation   | `/path/filtered`        | `nav_msgs/Path`       | trajectoire estimée par l'EKF          |

### Configuration actuelle des capteurs (`ekf_config.yaml`)

| Capteur | Variables fusionnées       | Remarque                                   |
|---------|----------------------------|--------------------------------------------|
| `odom0` | vx, vy, vyaw               | positions x, y non utilisées (elles dérivent) |
| `imu0`  | yaw, vyaw                  | `imu0_relative: true`                      |
| `odom1` | x, y                       | `odom1_differential: false`                |

Avec `odom1_differential: false`, `robot_localization` fusionne directement la position GPS absolue (x, y) : cette
mesure, sans dérive à long terme, recale régulièrement l'estimation et borne ainsi la dérive accumulée par
l'odométrie roues.

Le fichier YAML étant installé dans `install/`, toute modification nécessite de relancer
`colcon build --packages-select robotics_labs` (ou de compiler avec `--symlink-install`).

### Lancement

```bash
ros2 launch robotics_labs launch_tp4_ekf.py
```

RViz2 est lancé sans configuration : charger `config/tp_robotics.rviz` (File > Open Config), qui contient
les trois trajectoires et l'affichage `/gps/odom`.

### Déroulé et résultats attendus

1. **Dérive de l'odométrie** : la trajectoire `/path/wheel_odom` s'écarte progressivement de
   `/path/ground_truth`, principalement à cause du biais angulaire (~2°/s).
2. **Fusion roues + IMU** : le lacet fourni par l'IMU corrige l'orientation ; la trajectoire filtrée suit
   beaucoup mieux la forme du circuit, mais une erreur de position subsiste et augmente lentement (facteur
   d'échelle de l'odométrie). Pour reproduire cette étape, passer toutes les valeurs de `odom1_config` à `false`
   puis recompiler.
3. **Ajout du GPS** : la position absolue borne l'erreur dans le temps ; l'erreur affichée par
   `fusion_evaluator_node` reste du même ordre de grandeur que le bruit GPS au lieu de croître.
4. **Coupure GPS** : en cours d'exécution, simuler une perte de signal :

   ```bash
   ros2 param set /mock_fusion_sim_node gps_blackout true
   # puis rétablir le signal
   ros2 param set /mock_fusion_sim_node gps_blackout false
   ```

   Pendant la coupure, l'EKF ne s'appuie plus que sur les roues et l'IMU : l'erreur recommence à croître, puis
   diminue de nouveau au retour du GPS.

L'erreur d'estimation est affichée dans le terminal sous la forme :

```
[fusion_evaluator_node]: Erreur euclidienne : e =  x.xxx m
```

---

## TP5 — SLAM avec slam_toolbox

### Objectif

Construire la carte d'un labyrinthe inconnu tout en s'y localisant (SLAM : localisation et cartographie
simultanées), sans GPS, à partir du LiDAR et de l'odométrie. L'odométrie dérive ; `slam_toolbox` estime la pose
du robot dans la carte par appariement de scans et optimisation d'un graphe de poses, et publie la correction
sous la forme de la TF **`map → odom`**. L'odométrie conserve la TF `odom → base_link` : la chaîne
`map → odom → base_link` donne ainsi la pose corrigée du robot dans la carte.

### Fichiers concernés

- `config/slam_params_solution.yaml` : configuration de `slam_toolbox` (mode `mapping`, solveur Ceres). Elle
  s'appuie sur le mode de cartographie asynchrone en ligne (`online_async`) de
  [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox), lancé par `online_async_launch.py`.
- `src/slam_monitoring.cpp` : nœud `slam_monitor_node`
  - TODO 1 : trajectoire odométrique brute publiée sur `/path/odom_raw` (limitée à 2000 poses)
  - TODO 2 : lecture de la TF `map → base_link` (`lookupTransform`) à 10 Hz
  - TODO 3 : dérive odométrique compensée `√((x_slam − x_odom)² + (y_slam − y_odom)²)`, affichée toutes les 2 s,
    et trajectoire SLAM publiée sur `/path/slam`
  - TODO 4 : parcours de la grille `/map` (−1 inconnu, 0 libre, 100 occupé) et calcul de la surface explorée
    (libre + occupée) en m², l'aire d'une cellule valant `resolution²`
- `scripts/mock_slam_sim.py` : simulateur fourni
  - labyrinthe lu dans `maps/maze.png` (600 × 600 pixels à 2.5 cm/pixel, soit 15 m × 15 m)
  - LiDAR 360° simulé par lancer de rayons (portée 0.12 à 8 m), publié à 10 Hz
  - odométrie volontairement dérivante : facteur 1.02 sur la vitesse linéaire et biais de 0.030 rad/s sur la
    vitesse angulaire, plus bruit
  - commande `/cmd_vel` limitée à ±0.5 m/s, robot arrêté après 0,5 s sans commande (sécurité)
- `launch/slam_launch.py` : description du TurtleBot 4, simulateur, `slam_toolbox` (`online_async_launch.py`),
  `slam_monitor_node` et RViz2
- `config/slam_config.rviz` : configuration RViz du TP5
- `maps/maze.png` : image du labyrinthe

### Topics et TF

| Sens          | Topic / TF                               | Type                       |
|---------------|------------------------------------------|----------------------------|
| Entrée        | `/scan`                                  | `sensor_msgs/LaserScan` (LiDAR 360°) |
| Entrée        | `/odom`                                  | `nav_msgs/Odometry`        |
| Entrée        | `/cmd_vel`                               | `geometry_msgs/Twist`      |
| Sortie        | `/map`                                   | `nav_msgs/OccupancyGrid` (slam_toolbox) |
| Visualisation | `/path/odom_raw`                         | `nav_msgs/Path` (odométrie brute) |
| Visualisation | `/path/slam`                             | `nav_msgs/Path` (pose SLAM) |
| TF            | `map → odom → base_link → base_scan`     | `map → odom` publiée par slam_toolbox |

### Paramètres principaux (`slam_params_solution.yaml`)

| Paramètre                                         | Valeur                      |
|---------------------------------------------------|-----------------------------|
| `map_frame` / `odom_frame` / `base_frame`         | `map` / `odom` / `base_link` |
| `scan_topic`                                      | `/scan`                     |
| `resolution`                                      | 0.05 m (5 cm par cellule)   |
| `max_laser_range`                                 | 8.0 m                       |
| `minimum_travel_distance` / `minimum_travel_heading` | 0.20 m / 0.20 rad (~11°) |
| `do_loop_closing`                                 | `true` (fermeture de boucle activée) |

Un nouveau nœud n'est ajouté au graphe de poses que lorsque le robot s'est déplacé d'au moins 0.20 m ou a
tourné d'au moins 0.20 rad.

### Lancement

```bash
# Terminal 1
ros2 launch robotics_labs slam_launch.py

# Terminal 2 : téléopération au clavier
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Il faut **maintenir la touche** de déplacement enfoncée : le simulateur arrête le robot s'il ne reçoit aucune
commande pendant 0,5 s.

Sauvegarde de la carte (exercice 3) :

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maze_slam_map
```

### RViz

RViz2 est lancé sans configuration : charger `config/slam_config.rviz` (File > Open Config), ou configurer :

- **Fixed Frame = `map`**
- Map : `/map`
- LaserScan : `/scan` (la configuration fournie affiche `/slam_toolbox/scan_visualization`)
- TF
- Path `/path/odom_raw` en **rouge** (odométrie brute)
- Path `/path/slam` en **vert** (trajectoire corrigée par le SLAM)

### Résultats observés

- Surface explorée affichée par `slam_monitor_node` : environ **185 m²**, dont environ **172 m² libres**, pour
  environ **179 m²** d'espace libre réel dans `maze.png` (15 m × 15 m).
- Dérive odométrique compensée atteignant environ **23 m**.
- Recalage brutal observé : la dérive affichée chute d'environ 16 m à environ 12,6 m et la carte est
  réoptimisée.

### Problèmes rencontrés

- **Déformation locale de la carte** lorsque le robot frotte contre un mur : le simulateur fait glisser le robot
  le long du mur, mais l'odométrie intègre toute la vitesse commandée. Elle peut aussi apparaître lors d'une
  fausse fermeture de boucle dans des zones du labyrinthe qui se ressemblent.
  Solutions : conduire lentement (~0,2 m/s), passer les portes au centre, durcir les seuils de fermeture de
  boucle (`loop_match_minimum_response_coarse`, `loop_match_minimum_response_fine`,
  `loop_match_minimum_chain_size`).
- **Avertissement Ceres sur `num_threads`** au démarrage de `slam_toolbox` : sans conséquence sur le
  fonctionnement.
- **Erreur `rcl_shutdown` au Ctrl+C** : elle provient du simulateur fourni (`mock_slam_sim.py`) à l'arrêt et
  n'affecte pas les résultats.

### État d'avancement

- Exercice 1 (configuration de `slam_toolbox`) : terminé.
- Exercice 2 (nœud `slam_monitor_node` : trajectoires, dérive, surface explorée) : terminé.
- Exercice 3 (fermeture de boucle et sauvegarde de la carte) : terminé, la carte sauvegardée avec
  `map_saver_cli` est fournie dans `maps/maze_slam_map.pgm` et `maps/maze_slam_map.yaml` (résolution 0.05 m).

---

## Configuration RViz

### Fixed Frame

Pour les TP1 à TP4 : **Fixed Frame = `odom`** (au TP3, `map` est aussi disponible grâce à la TF statique
`map → odom`). Au TP5 : **Fixed Frame = `map`** (TF `map → odom` publiée par slam_toolbox).

### Affichages à ajouter (bouton Add)

| TP  | Affichage    | Topic / paramètre                          |
|-----|--------------|--------------------------------------------|
| Tous | RobotModel  | Description Topic : `/robot_description`   |
| Tous | TF          | —                                          |
| TP1 | Odometry     | `/odom`                                    |
| TP2 | Odometry     | `/gps/local_pose`                          |
| TP3 | LaserScan    | `/scan`                                    |
| TP3 | Map          | `/map` (Durability Policy : **Volatile**)  |
| TP4 | Path         | `/path/ground_truth`                       |
| TP4 | Path         | `/path/wheel_odom`                         |
| TP4 | Path         | `/path/filtered`                           |
| TP4 | Odometry     | `/gps/odom` (mesures GPS brutes)           |
| TP5 | Map          | `/map`                                     |
| TP5 | LaserScan    | `/scan`                                    |
| TP5 | Path         | `/path/odom_raw` (rouge)                   |
| TP5 | Path         | `/path/slam` (vert)                        |

Choisir une couleur différente pour chaque Path afin de comparer les trajectoires.

### Fichiers `.rviz` fournis dans `config/`

| Fichier                 | Contenu                                                             | Utilisé par           |
|-------------------------|---------------------------------------------------------------------|-----------------------|
| `config.rviz`           | Grid, RobotModel, TF, Odometry `/odom` et `/gps/local_pose`         | `mock_launch.py`      |
| `tp_robotics.rviz`      | idem + Map `/map`, Path `/path/filtered`, `/path/ground_truth`, `/path/wheel_odom`, Odometry `/gps/odom` | chargement manuel |
| `slam_config.rviz`      | Fixed Frame `map`, RobotModel, TF, Map `/map`, LaserScan, graphe slam_toolbox, Path `/path/odom_raw` et `/path/slam` | chargement manuel (TP5) |

Chargement manuel : `rviz2 -d ~/ros2_ws/src/robotics_labs/config/tp_robotics.rviz`, ou File > Open Config
dans RViz2. Seule `slam_config.rviz` contient un affichage LaserScan : il faut l'ajouter au TP3.

---

## Problèmes fréquents

### Dossiers `build/`, `install/`, `log/` dans `src/`

Cause : `colcon build` a été lancé depuis `~/ros2_ws/src` au lieu de la racine du workspace.
Solution : toujours compiler depuis `~/ros2_ws`, puis supprimer les dossiers parasites :

```bash
cd ~/ros2_ws
rm -rf src/build src/install src/log
colcon build --packages-select robotics_labs
```

### La carte (Map) ne s'affiche pas dans RViz (TP3)

Cause : le simulateur publie `/map` avec une QoS par défaut (Durability = Volatile), alors que l'affichage Map
de RViz s'abonne par défaut en Transient Local. Les QoS sont incompatibles et aucun message n'est reçu.
Solution : dans l'affichage Map, déplier **Topic** et régler **Durability Policy = Volatile**.

### `ros2 launch` ne trouve pas un launch file ou utilise une ancienne version

Cause : les dossiers `launch/` et `config/` sont copiés dans `install/share/robotics_labs/` au moment de la
compilation. Un nouveau launch file (ou une modification de `ekf_config.yaml`, d'un `.rviz`...) n'est pas pris
en compte tant que le package n'est pas recompilé.
Solution :

```bash
cd ~/ros2_ws
colcon build --packages-select robotics_labs
source install/setup.bash
```

L'option `--symlink-install` permet d'éviter de recompiler après chaque modification de ces fichiers.

### `Package 'robotics_labs' not found`

Le terminal n'a pas été sourcé : exécuter `source ~/ros2_ws/install/setup.bash`.

---

## Auteur

**Abdelmoutalib DOUADI** — ESIX Normandie, 5e année.

Les squelettes de code, les simulateurs (`scripts/mock_*.py`), les fichiers launch de départ et la structure du
package sont fournis par l'enseignant, **Josselin Guéneron** (Université de Caen), dans le cadre du cours
« Robotique Avancée pour les Systèmes Autonomes ». Les implémentations des exercices (sections marquées TODO)
constituent mon travail personnel.

---

## Références

- slam_toolbox (TP5) : https://github.com/SteveMacenski/slam_toolbox
- robot_localization (TP4, EKF) : https://github.com/cra-ros-pkg/robot_localization
- Documentation ROS 2 Jazzy : https://docs.ros.org/en/jazzy/
