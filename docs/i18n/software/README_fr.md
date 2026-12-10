<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  Un cerveau, n'importe quel robot.
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Website-000?logo=vercel&logoColor=white" alt="Site Web"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<h1 align="center">Workspace ROS2 BotBrain</h1>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Ubuntu_22.04-orange" alt="Ubuntu 22.04">
</p>

<p align="center">
  <a href="../../../botbrain_ws/README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-green" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

## Vue d'ensemble

Le **BotBrain Workspace** est un framework ROS2 modulaire et open source pour le contrôle autonome, la navigation et la localisation de robots. Conçu avec une architecture agnostique au robot, il permet le développement et le déploiement rapides d'applications robotiques avancées sur plusieurs plateformes.

**Caractéristiques principales :**
- 🤖 **Support multi-robot** : base de code unique pour Go2, Go2-W, G1, Tita et robots personnalisés
- 🗺️ **SLAM visuel et par LiDAR** : localisation basée sur RTABMap avec support double caméra, ou par LiDAR sur le G1
- 🎮 **Modes de contrôle multiples** : interface web et navigation autonome
- 👁️ **Vision IA** : détection d'objets YOLO26
- 🐳 **Prêt pour Docker** : déploiement conteneurisé avec accélération GPU
- 🔄 **Gestion du cycle de vie** : orchestration robuste des nœuds et récupération des pannes


## Table des matières

- [Prérequis matériels](#prérequis-matériels)
- [Démarrage rapide](#démarrage-rapide)
- [Structure du dépôt](#structure-du-dépôt)
- [Création d'un package robot personnalisé](#création-dun-package-robot-personnalisé)
- [Vue d'ensemble des packages](#vue-densemble-des-packages)
- [Services Docker](#services-docker)
- [Configuration](#configuration)

## Prérequis matériels

### Plateformes robot supportées
- **Unitree Go2**
- **Unitree Go2-W**
- **Unitree G1**
- **Tita**
- **Robots personnalisés** - Suivez le [Guide de package robot personnalisé](#création-dun-package-robot-personnalisé)

### Matériel requis
- **Plateforme robot** : un des robots supportés ci-dessus
- **Ordinateur embarqué** :
  - Nvidia Jetson Orin Series ou plus récent
- **Capteurs** :
  - Caméras Intel RealSense (pour le SLAM visuel)
  - LiDAR (pour le SLAM basé sur LiDAR)
- **Réseau** :
  - Connexion Ethernet au robot
  - Adaptateur Wi-Fi (pour le contrôle à distance)

## Démarrage rapide

### Lancement avec Docker Compose

Pour le déploiement conteneurisé, lancez ces commandes depuis la **racine du dépôt** (c'est là que se trouve
`docker-compose.yaml`) :

```bash
# Démarre la stack du robot comme le système le fait au démarrage
sudo systemctl start botbrain.service

# Ou les mêmes services à la main
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# Un sous-ensemble, pendant le débogage
docker compose up -d state_machine bringup

# Voir les logs
docker compose logs -f bringup

# Arrêter
sudo systemctl stop botbrain.service
```

> ⚠️ **Avertissement**
>
> **Passez toujours la liste des services.** Le compose ne déclare aucun `profiles`, donc
> un `docker compose up -d` nu démarre les 17 services — y compris les
> modèles `base` et `yolo_base`, les trois builders, les conteneurs de développement et les
> serveurs web de développement et de production en concurrence pour le même port.

### Vérifier que le système fonctionne

ROS tourne à l'intérieur des conteneurs, pas sur l'hôte :

```bash
# Vérifier les nœuds actifs
docker compose exec bringup bash -lc "ros2 node list"

# Vérifier les topics
docker compose exec bringup bash -lc "ros2 topic list"
```

### Conteneur de développement

Si vous voulez utiliser la même image Docker pour le développement, sans créer un nouveau service, il est possible d'exécuter un conteneur de développement interactif :

```bash
# Démarrer le conteneur de développement
docker compose up dev -d

# Ouvrir un terminal interactif
docker compose exec dev bash
```

Une fois le terminal interactif ouvert, vous pouvez l'utiliser pour créer, compiler et exécuter de nouvelles fonctionnalités qui ne sont pas encore intégrées aux services Docker.

## Structure du dépôt

```
botbrain_ws/
├── README.md                          # Ce fichier
├── robot_config.yaml                  # Fichier de configuration principal
├── robot_select.sh                    # Lit robot_model et source le setup du robot au démarrage
├── cyclonedds_config.xml              # Configuration DDS (générée par install.sh)
│
└── src/                               # Packages ROS 2
    │
    ├── Core System Packages
    │   ├── bot_bringup/               # Coordination principale du lancement et twist mux
    │   ├── bot_custom_interfaces/     # Messages, services et actions personnalisés
    │   └── bot_state_machine/         # Gestion du cycle de vie et des états
    │
    ├── Navigation & Localization
    │   ├── bot_localization/          # SLAM RTABMap (visuel et LiDAR)
    │   └── bot_navigation/            # Stack de navigation Nav2
    │
    ├── Perception
    │   └── bot_yolo/                  # Détection d'objets YOLO
    │
    ├── Monitoring
    │   └── bot_jetson_stats/          # Surveillance matérielle Jetson
    │
    └── Robot-Specific Packages
        ├── go2_pkg/                   # Interface matérielle Unitree Go2
        ├── go2w_pkg/                  # Interface matérielle Unitree Go2W
        ├── g1_pkg/                    # Interface matérielle Unitree G1
        ├── tita_pkg/                  # Interface matérielle Tita
        └── your_robot_pkg/            # Votre robot personnalisé (voir le guide ci-dessous)
```

## Création d'un package robot personnalisé

Pour ajouter le support d'une nouvelle plateforme robot, suivez ce guide en prenant [go2_pkg](../../../botbrain_ws/src/go2_pkg) comme référence.

> ℹ️ **Remarque**
>
> Le package go2_pkg communique avec le robot Unitree Go2 via des topics ROS 2 (en s'abonnant aux topics ROS 2 natifs d'Unitree et en les republiant au format BotBrain). Votre package robot personnalisé peut utiliser une communication par topics, des APIs matérielles directes ou des interfaces SDK, selon l'architecture de votre robot. L'idée est de créer une interface standard entre les packages de botbrain_ws et le robot.

### Structure de package requise

Votre package robot personnalisé doit suivre cette convention de nommage pour fonctionner avec tous les packages : `{robot_model}_pkg`

```
{robot_model}_pkg/
├── package.xml                        # Manifeste du package ROS 2
├── CMakeLists.txt                     # Configuration de build
├── README.md                          # Documentation du package
├── launch/
│   └── robot_interface.launch.py     # REQUIS : launch principal de l'interface
├── config/
│   └── nav2_params.yaml               # REQUIS : paramètres de navigation
├── scripts/
│   └── robot_node.py                  # REQUIS (Python) : le nœud d'interface matérielle
│                                      #   -- ou src/ + include/ si vous l'écrivez en C++
├── xacro/
│   └── robot.xacro                    # REQUIS : modèle du robot (ou urdf/robot.urdf)
├── maps/                              # REQUIS : où sont écrites les bases RTAB-Map et
│                                      #   leurs paires .pgm/.yaml
├── meshes/
│   └── *.dae, *.stl                   # Maillages visuels et de collision
└── {robot_model}_setup.bash           # REQUIS : sourcé à chaque démarrage
```

### Guide étape par étape

#### 1. Créer un nouveau package ROS 2

Créez la structure du package avec les outils ROS 2 (si ROS 2 n'est pas installé sur l'hôte, cela peut se faire depuis le conteneur de développement) :

```bash
cd src/
ros2 pkg create {robot_model}_pkg --build-type ament_cmake --dependencies rclcpp rclpy 
cd {robot_model}_pkg
```

Créez les répertoires nécessaires :
```bash
mkdir -p launch config scripts xacro meshes maps
```

#### 2. Configurer package.xml

Éditez `package.xml` et ajoutez les dépendances nécessaires :
- Ajoutez `bot_custom_interfaces` comme dépendance
- Mettez à jour le nom du package, la version, la description et les informations du mainteneur
- Assurez-vous que toutes les dépendances de messages de capteurs sont incluses

#### 3. Configurer CMakeLists.txt

Mettez à jour la configuration de build pour installer toutes les ressources du package :
- Installer le répertoire des fichiers launch
- Installer le répertoire de config
- Installer les scripts comme exécutables
- Installer les répertoires xacro, urdf et meshes

#### 4. Créer le fichier launch de l'interface matérielle

**CRITIQUE** : Créez `launch/robot_interface.launch.py` (nom exact requis)

Ce fichier launch doit :
- Lancer votre interface matérielle comme un `LifecycleNode` nommé `robot_node`, dans le namespace racine
- Lancer `robot_state_publisher` avec la description de votre robot
- Utiliser `LifecycleNode` de `launch_ros.actions`

Référence : voir [go2_pkg/launch/robot_interface.launch.py](../../../botbrain_ws/src/go2_pkg/launch/robot_interface.launch.py).

#### 5. Implémenter le nœud d'interface matérielle

**Créez un seul nœud de cycle de vie nommé `robot_node`** qui à la fois lit les données
des capteurs et accepte les commandes. Les quatre robots supportés suivent cette
forme — les versions antérieures de BotBrain séparaient lecture et écriture en deux nœuds,
et cette séparation a disparu.

Ce nœud de cycle de vie doit :
- S'initialiser comme `LifecycleNode` avec le nom `robot_node`
- Implémenter les callbacks de cycle de vie : `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`
- Dans `on_configure` : créer des publishers pour l'odométrie, l'IMU, les joint states et la batterie, et un subscriber pour `cmd_vel_out`
- Dans `on_activate` : démarrer la boucle de lecture des données et commencer à transmettre les commandes de vitesse
- Dans `on_deactivate` : envoyer une commande d'arrêt (vitesse nulle) et cesser de publier, en gardant les connexions ouvertes
- Dans `on_cleanup` : fermer les connexions matérielles et libérer les ressources
- Optionnel : implémenter des services spécifiques au robot (changement de mode, arrêt d'urgence, lumières)

Publiez dans le **namespace racine** — `odom`, `imu/data`, `joint_states`, `battery` —
et laissez `prefix`, si vous le supportez, ne s'appliquer qu'aux frame ids de TF.
`bot_navigation` comme le dashboard attendent les noms sans préfixe.

Un watchdog `cmd_vel` vaut la peine : si `cmd_vel_out` devient silencieux
pendant que le robot se déplace, freinez la base plutôt que de laisser la dernière commande en vigueur.
Les quatre packages in-tree le font.

Référence : [tita_pkg/scripts/robot_node.py](../../../botbrain_ws/src/tita_pkg/scripts/robot_node.py)
pour une implémentation complète en Python, ou `go2_pkg`, `go2w_pkg` et `g1_pkg`
pour l'équivalent en C++
([src/robot.cpp](../../../botbrain_ws/src/go2_pkg/src/robot.cpp) + [src/robot_node.cpp](../../../botbrain_ws/src/go2_pkg/src/robot_node.cpp)
+ [include/robot.hpp](../../../botbrain_ws/src/go2_pkg/include/robot.hpp)). Les deux langages fonctionnent.

#### 6. Créer les paramètres de navigation

Créez `config/nav2_params.yaml` avec les spécifications de votre robot. Voir la [Documentation Nav2](https://docs.nav2.org/) comme référence.

Vous devrez ajouter un caractère joker dans les sections de configuration des nœuds. Voir [go2_pkg/config/nav2_params.yaml](../../../botbrain_ws/src/go2_pkg/config/nav2_params.yaml).

#### 7. Créer la description du robot (XACRO)

Créez `xacro/robot.xacro` (ou `urdf/robot.urdf`) avec le modèle de votre robot :

Votre fichier XACRO doit définir :
- `base_link` comme le link principal du corps du robot
- `interface_link` comme la partie d'interface entre le robot et BotBrain
- Toutes les articulations et tous les links du robot (jambes, bras, etc.)
- Les links des capteurs (caméras, LiDAR, IMU)
- Les maillages visuels pour la visualisation dans RViz
- Les maillages de collision pour la navigation
- Les limites et la dynamique des articulations
- Les propriétés inertielles

Référence : voir [go2_pkg/xacro/robot.xacro](../../../botbrain_ws/src/go2_pkg/xacro/robot.xacro).

#### 8. Créer le script de setup

**CRITIQUE** : Créez `{robot_model}_setup.bash` à la racine de votre package (nom exact
requis).

À chaque démarrage, `botbrain_ws/robot_select.sh` lit `robot_model` depuis
`robot_config.yaml`, construit le chemin
`src/{robot_model}_pkg/{robot_model}_setup.bash` et le `source`. C'est le
seul point d'accroche dont vous disposez pour préparer l'hôte avant qu'un conteneur
ne démarre, et c'est là que les packages in-tree configurent l'interface reliée au robot : ils lisent
`network_interface` depuis `robot_config.yaml` et, dans les packages Unitree, lui attribuent une
IP statique sur le sous-réseau du robot via `nmcli`. Le DDS des conteneurs est déjà
configuré par `docker-compose.yaml`.

**Si ce fichier manque, la stack démarre quand même, mais l'interface n'est pas
configurée** et le robot devient injoignable. Il n'y a pas d'erreur au-delà d'une ligne d'avertissement
dans le log de démarrage, ce qui rend ce problème lent à diagnostiquer. Si votre robot
n'a besoin d'aucun setup côté hôte, livrez quand même le fichier, vide.

Référence : voir [go2_pkg/go2_setup.bash](../../../botbrain_ws/src/go2_pkg/go2_setup.bash).

#### 9. Configurer le workspace

Mettez à jour le `robot_config.yaml` du workspace (cela peut être fait depuis install.sh) :

```yaml
robot_configuration:
  robot_model: ""                      # Doit correspondre au nom du package sans "_pkg"
  serial_number: ""                    # Numéro de série du robot (optionnel)
  network_interface: ""                # Interface reliée au robot
  default_map: "dummy.db"              # Base de carte sous {robot_model}_pkg/maps/ (modifiable plus tard)
  camera_serial_number:                # '' d'un côté = pas de caméra là
    front: ''
    back: ''
```

Les numéros de série des caméras sont lus ici pour **tous** les modèles de robot :
`realsense.launch.py` lance un driver pour chaque côté dont le numéro de série
est rempli.

**IMPORTANT** : Le champ `robot_model` doit correspondre au nom du package **sans** le suffixe `_pkg` :
- Nom du package : `your_robot_pkg`
- robot_model : `your_robot`

#### 10. Compiler et tester

L'install space de colcon est une **copie**, pas un symlink : rien de ce que vous éditez
sous `src/` n'atteint un nœud en cours d'exécution tant que le package n'est pas recompilé.

Depuis le conteneur de développement (`docker compose up dev -d && docker compose exec dev bash`) :

```bash
# Compiler votre package
cd /botbrain_ws
colcon build --packages-select your_robot_pkg

# Sourcer le workspace
source install/setup.bash

# Tester l'interface matérielle seule
ros2 launch your_robot_pkg robot_interface.launch.py

# Ajouter twist_mux par-dessus (c'est tout ce que fait bringup.launch.py)
ros2 launch bot_bringup bringup.launch.py
```

`bringup.launch.py` n'est pas toute la stack — il démarre votre interface robot et
`twist_mux`, rien d'autre. Localisation, navigation, YOLO et le rosbridge auquel le
dashboard se connecte sont des services compose séparés ; démarrez le vrai système
avec `sudo systemctl start botbrain.service`, ou à la main avec la liste de services
de [Démarrage rapide](#démarrage-rapide).

Ou d'un coup, depuis la racine du dépôt, sans ouvrir de shell :

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select your_robot_pkg"
sudo systemctl restart botbrain.service
```

Éditer `bot_custom_interfaces` invalide tous les packages qui en dépendent —
recompilez-les tous avec `docker compose up builder_base`, après avoir ajouté
votre package à la liste de `builder_base` dans `docker-compose.yaml`.

### Points d'intégration du package

Le système BotBrain trouvera et utilisera automatiquement votre package sur la base de ces conventions :

1. **Nom du package** : format `{robot_model}_pkg`
2. **Fichier launch** : `launch/robot_interface.launch.py` (nom exact requis)
3. **Configuration de navigation** : `config/nav2_params.yaml` (utilisé par bot_navigation)
4. **Fichiers de description** : `xacro/robot.xacro` ou `urdf/robot.urdf` — chaque package robot porte son propre modèle et lance `robot_state_publisher` depuis son `robot_interface.launch.py`
5. **Cartes** : `maps/` — `bot_localization` résout `src/{robot_model}_pkg/maps/` pour la base RTAB-Map nommée par `default_map`, et écrit la paire `.pgm`/`.yaml` correspondante à côté
6. **Script de setup** : `{robot_model}_setup.bash` à la racine du package, sourcé par `robot_select.sh` à chaque démarrage

### Topics requis que votre package doit fournir

Pour une intégration complète, votre interface matérielle doit publier :

| Topic | Type de message | Description |
|-------|--------------|-------------|
| `odom` | nav_msgs/Odometry | Odométrie du robot |
| `imu/data` | sensor_msgs/Imu | Données IMU |
| `joint_states` | sensor_msgs/JointState | Positions/vitesses des articulations |
| `battery` | sensor_msgs/BatteryState | État de la batterie, affiché dans le dashboard |

Aucune fréquence n'est imposée. À titre de référence, `go2_pkg`, `go2w_pkg` et
`g1_pkg` publient tout cela depuis un unique timer à 20 Hz, tandis que
`tita_pkg` republie chaque message à son arrivée depuis le robot. Utilisez ce que votre
matériel peut tenir — Nav2 se soucie de la continuité de `odom` et de TF, pas
d'une fréquence particulière.

Et s'abonner à :

| Topic | Type de message | Description |
|-------|--------------|-------------|
| `cmd_vel_out` | geometry_msgs/Twist | Commandes de vitesse depuis twist_mux |

### Transformée requise

Votre nœud doit diffuser **`odom` → `base_link`**. Nav2 ne planifie pas sans elle, et
`bot_localization` complète la chaîne en publiant `map` → `odom` par-dessus. Le
reste de l'arbre cinématique vient de `robot_state_publisher`, que votre
`robot_interface.launch.py` démarre à partir de votre description.

Si votre robot n'a aucune source de position absolue, diffusez quand même la transformée
avec ce que vous avez, ne serait-ce qu'une position nulle et l'orientation de l'IMU,
pour que `base_link` ait un parent auquel se rattacher.


## Vue d'ensemble des packages

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">Packages système centraux</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_bringup"><b>bot_bringup</b></a> - Coordination principale du lancement, multiplexeur twist et orchestration du système · <a href="../../../botbrain_ws/src/bot_bringup/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_state_machine"><b>bot_state_machine</b></a> - Gestion du cycle de vie, coordination des nœuds et contrôle de l'état du système · <a href="../../../botbrain_ws/src/bot_state_machine/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_custom_interfaces"><b>bot_custom_interfaces</b></a> - Messages, services et actions ROS 2 personnalisés · <a href="../../../botbrain_ws/src/bot_custom_interfaces/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Navigation et localisation</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_localization"><b>bot_localization</b></a> - SLAM RTABMap avec support du mapping visuel et LiDAR · <a href="../../../botbrain_ws/src/bot_localization/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_navigation"><b>bot_navigation</b></a> - Stack de navigation Nav2 avec configuration agnostique · <a href="../../../botbrain_ws/src/bot_navigation/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">Perception</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_yolo"><b>bot_yolo</b></a> - Détection d'objets YOLO avec accélération TensorRT · <a href="../../../botbrain_ws/src/bot_yolo/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">Surveillance</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_jetson_stats"><b>bot_jetson_stats</b></a> - Surveillance matérielle Jetson (CPU, GPU, mémoire, températures) et contrôle du Wi-Fi · <a href="../../../botbrain_ws/src/bot_jetson_stats/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td colspan="2" valign="top">
      <p align="center"><img src="../../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Packages spécifiques aux robots</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/go2_pkg"><b>go2_pkg</b></a> - Interface matérielle et description de l'Unitree Go2 · <a href="../../../botbrain_ws/src/go2_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/go2w_pkg"><b>go2w_pkg</b></a> - Interface matérielle et description de l'Unitree Go2W · <a href="../../../botbrain_ws/src/go2w_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/g1_pkg"><b>g1_pkg</b></a> - Interface matérielle et description de l'Unitree G1 · <a href="../../../botbrain_ws/src/g1_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/tita_pkg"><b>tita_pkg</b></a> - Interface matérielle et description du Tita · <a href="../../../botbrain_ws/src/tita_pkg/README.md">README</a></li>
      </ul>
    </td>
  </tr>
</table>

## Services Docker

Le workspace inclut plusieurs services Docker pour le déploiement conteneurisé :

La colonne « Démarre après » est l'ordre dans lequel ces services s'attendent à démarrer, pas quelque chose
que Docker impose — le compose ne déclare aucun `depends_on`, donc démarrer
un service n'en démarre jamais un autre.

| Service | Description | Démarrage auto | Démarre après |
|---------|-------------|------------|--------------|
| `dev` | Conteneur de développement (interactif) | Non | - |
| `builder_base` | Compile les packages listés dans `docker-compose.yaml` | Non | - |
| `state_machine` | Service de gestion du cycle de vie | Oui | - |
| `bringup` | Bringup principal du robot | Oui | state_machine |
| `rosbridge` | Pont WebSocket auquel le dashboard se connecte | Oui | bringup |
| `localization` | Localisation RTABMap | Oui | bringup |
| `navigation` | Serveurs de navigation Nav2 | Oui | localization |
| `yolo` | Service de détection d'objets | Oui | bringup |
| `jetson_stats` | Surveillance matérielle Jetson | Oui | - |
| `builder_yolo` | Compile le package bot_yolo | Non | - |

### Utilisation de Docker

Toutes ces commandes se lancent depuis la **racine du dépôt** :

```bash
# Démarre la stack du robot
sudo systemctl start botbrain.service

# Ou les mêmes services à la main — toujours avec une liste de services
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# Un seul service. Le compose ne déclare pas de depends_on, donc rien d'autre
# n'est démarré avec lui
docker compose up -d navigation

# Voir les logs
docker compose logs -f bringup

# Arrêter
sudo systemctl stop botbrain.service
```

Après avoir modifié le code dans `src/`, `docker compose build` n'a rien
à faire — les images viennent de Docker Hub. Reconstruisez le workspace :

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"
sudo systemctl restart botbrain.service
```

## Configuration

### Fichier de configuration principal

Le fichier [robot_config.yaml](../../../botbrain_ws/robot_config.yaml) est le point central de configuration :

```yaml
robot_configuration:

  # Type de robot - détermine quel package matériel lancer
  robot_model: ""                   # Options : "go2", "go2w", "g1", "tita", "your_robot"

  # Numéro de série du robot (optionnel)
  serial_number: ""

  # Interface réseau reliée au robot
  network_interface: ""             # Exemple : "eth0", "eno1"

  # Tita : namespace interne du robot Tita
  tita_namespace: ""                # Utilisé uniquement quand robot_model: "tita"

  # Configuration Wi-Fi
  wifi_interface: ""                # Nom de l'interface Wi-Fi (ex. : "wlan0")
  wifi_ssid: ""                     # SSID du réseau Wi-Fi
  wifi_password: ""                 # Mot de passe du réseau Wi-Fi

  # Base de données de carte par défaut (sous {robot_model}_pkg/maps/) ; modifiable plus tard
  default_map: "dummy.db"
```

### Configuration réseau

Le workspace utilise CycloneDDS pour la communication ROS 2. Configuration dans [cyclonedds_config.xml](../../../botbrain_ws/cyclonedds_config.xml).

L'installeur génère ce fichier à partir du `network_interface` de [robot_config.yaml](../../../botbrain_ws/robot_config.yaml) ; si vous changez l'interface plus tard, ajustez les deux.

### Service systemd de démarrage automatique

Le fichier [botbrain.service](../../../utils/systemd/botbrain.service) active le démarrage automatique au boot :

```bash
# Installer le service (fait par utils/install.sh)
sed "s|BOTBRAIN_WORKSPACE_PATH|$PWD|g" utils/systemd/botbrain.service | sudo tee /etc/systemd/system/botbrain.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable botbrain.service

# Contrôle manuel
sudo systemctl start botbrain.service   # Démarrer maintenant
sudo systemctl stop botbrain.service    # Arrêter
sudo systemctl status botbrain.service  # Voir le statut

# Voir les logs
journalctl -u botbrain.service -f
```

### Ajout du support pour de nouveaux robots

Voir le guide [Création d'un package robot personnalisé](#création-dun-package-robot-personnalisé). Les contributions qui ajoutent le support de nouvelles plateformes sont plus que bienvenues !

---

<p align="center">Fait avec 💜 au Brésil</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
