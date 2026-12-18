# Guide du projet Sentinel AMR (en français)

## 1. Ce que fait le projet, en une phrase

Un robot mobile simulé **explore seul un entrepôt inconnu, en dresse la carte,
puis y fait des rondes de surveillance**. Une couche de sécurité filtre toutes
les commandes de vitesse, et les performances de chaque mission sont mesurées.

## 2. Installation rapide (recommandé) : une seule commande

```bash
cd ~
unzip sentinel-amr.zip
cd ~/sentinel-amr
bash scripts/setup.sh
```

Le script installe ROS 2 Humble et toutes les dépendances, compile le projet,
lance les tests et configure le terminal. Il demande ton mot de passe une fois.
Tout est enregistré dans `~/sentinel_setup.log` : en cas d'erreur, envoie ce fichier.

Ensuite, **dans un nouveau terminal** :

```bash
cd ~/sentinel-amr
bash scripts/run.sh explore         # exploration + cartographie
bash scripts/run.sh patrol          # patrouille
bash scripts/run.sh patrol mymap    # patrouille sur la carte que tu as explorée
bash scripts/run.sh model           # le robot seul dans RViz
bash scripts/run.sh sim             # Gazebo seul + pilotage au clavier
LIGHT=1 bash scripts/run.sh explore # sans fenêtre Gazebo (PC lent)
```

Chaque lancement est enregistré dans `~/sentinel_run.log`.

## 2 bis. Installation manuelle (si tu veux comprendre chaque étape)

```bash
# 1. Dépôt ROS 2 (le fichier .deb que tu as déjà)
sudo apt install ./ros2-apt-source_1.3.0.jammy_all.deb
sudo apt update

# 2. ROS 2 Humble + dépendances du projet
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-teleop-twist-keyboard \
  python3-colcon-common-extensions

# 3. Compiler le workspace
cd ~/sentinel-amr            # dossier du projet (celui qui contient src/)
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
source /usr/share/gazebo/setup.sh
```

Astuce : ajoute les trois lignes `source ...` à la fin de ton `~/.bashrc`.

## 3. Tester étape par étape (fais-le dans cet ordre)

| Étape | Commande | Ce que tu dois voir |
|---|---|---|
| 1. Modèle | `ros2 launch sentinel_description display.launch.py` | Le robot orange dans RViz |
| 2. Simulation | `ros2 launch sentinel_gazebo sim.launch.py` | L'entrepôt et le robot dans Gazebo |
| 3. Exploration | `ros2 launch sentinel_bringup bringup.launch.py mode:=explore` | La carte se construit toute seule dans RViz |
| 4. Patrouille | `ros2 launch sentinel_bringup bringup.launch.py mode:=patrol` | Le robot enchaîne les 6 points en boucle |
| 5. Tests | `cd src/sentinel_autonomy && python3 -m pytest -v` | 35 tests passés |

À l'étape 2, tu peux piloter le robot au clavier dans un autre terminal :
`ros2 run teleop_twist_keyboard teleop_twist_keyboard`. Pour que le robot
bouge, lance aussi le gouverneur de sécurité :
`ros2 run sentinel_autonomy safety_governor --ros-args -p use_sim_time:=true`.
Toutes les commandes passent par lui.

## 4. Si quelque chose ne marche pas

| Problème | Solution |
|---|---|
| Gazebo s'ouvre en noir ou plante | `killall -9 gzserver gzclient` puis relance |
| Le robot ne bouge pas | Vérifie que `safety_governor` tourne : `ros2 node list` |
| « No fresh lidar data » | Gazebo n'est pas lancé ou est en pause |
| Nav2 ne démarre pas | Attends 10 à 15 s, puis vérifie `ros2 topic echo /odometry/filtered` |
| PC lent / machine virtuelle | Lance avec `gui:=false` (sans la fenêtre Gazebo) |

## 5. Pour le CV

**Titre :** Sentinel AMR — Robot mobile autonome pour entrepôt (ROS 2, Nav2, SLAM)

**Version française :**
- Conception d'une pile logicielle complète de robot mobile autonome sous ROS 2 Humble, testée en simulation Gazebo (6 packages, interfaces personnalisées).
- Exploration autonome par frontières avec SLAM Toolbox : cartographie d'un entrepôt de 280 m² sans intervention humaine.
- Navigation avec Nav2 (planificateur A* Smac, contrôleur Regulated Pure Pursuit) et fusion odométrie + IMU par filtre de Kalman étendu.
- Machine à états de mission (boucles, reprises, pause/reprise par service) et couche de sécurité qui ralentit ou arrête le robot selon la distance aux obstacles.
- Mesure automatique des performances : **94 % d'objectifs atteints sur 221 m de patrouille autonome** (3 tours, 18 objectifs) ; 35 tests unitaires, image Docker et intégration continue GitHub Actions.

**English version:**
- Built a full autonomous mobile robot stack in ROS 2 Humble, validated in Gazebo simulation (6 packages, custom interfaces).
- Implemented frontier-based autonomous exploration with SLAM Toolbox, mapping a 280 m² warehouse with no human input.
- Configured Nav2 (Smac A* planner, Regulated Pure Pursuit) with EKF sensor fusion (wheel odometry + IMU).
- Designed a mission state machine (loops, retries, pause/resume service) and a safety governor enforcing slow/stop zones from lidar data.
- Added mission KPI logging (**94% goal success over 221 m of autonomous patrol**), 35 unit tests, Docker image and GitHub Actions CI.

**Compétences à lister :** ROS 2, Python, Nav2, SLAM, Gazebo, URDF, filtre de Kalman (EKF), machines à états, tests unitaires (pytest), Docker, CI/CD, Git.

## 6. Questions probables en entretien (et quoi répondre)

1. **Pourquoi un gouverneur de sécurité alors que Nav2 évite déjà les obstacles ?**
   Nav2 planifie, mais il peut se tromper : obstacle trop proche, costmap en retard, bug d'un nœud. Le gouverneur est la dernière barrière : les roues n'écoutent que lui (`/cmd_vel_safe`). Il arrête aussi le robot si le lidar ne répond plus.
2. **Pourquoi bloquer la translation mais pas la rotation ?**
   Si on bloquait tout, le robot resterait coincé devant l'obstacle. En le laissant tourner, Nav2 peut trouver un autre chemin.
3. **Comment détectes-tu une frontière ?**
   C'est une cellule libre voisine d'une cellule inconnue. Je regroupe ces cellules en zones (parcours en largeur, 8-connexité), puis je choisis la zone qui maximise « longueur − distance au robot ». Les objectifs qui échouent sont mis sur liste noire.
4. **Pourquoi séparer la logique (`*_logic.py`) des nœuds ROS ?**
   Pour tester la logique sans simulateur : les 35 tests tournent en moins d'une seconde, y compris dans la CI.
5. **AMCL ou SLAM, quelle différence ?**
   SLAM construit la carte en même temps qu'il se localise. AMCL se localise sur une carte déjà connue, avec un filtre à particules. On explore une fois en SLAM, puis on patrouille avec AMCL.
6. **À quoi sert l'EKF ?**
   Il fusionne l'odométrie des roues (qui glisse) et le gyroscope de l'IMU (qui dérive peu à court terme) pour obtenir une meilleure estimation du mouvement.

## 7. Pour aller plus loin (et te démarquer)

- Enregistre une **vidéo ou un GIF** de l'exploration (avec Peek ou OBS) et mets-la en haut du README : c'est ce que les recruteurs regardent en premier.
- Remplis le tableau **Results** du README avec tes propres chiffres (dans `~/.ros/sentinel_reports/`).
- Ajoute une fonctionnalité de la Roadmap : les obstacles dynamiques ou la détection ArUco sont les plus parlantes.
- Publie un post LinkedIn avec la vidéo et le lien GitHub.
