<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  Un Cerveau, n'importe quel Robot.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Next.js-15-black?logo=next.js" alt="Next.js 15">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Jetson-76B900?logo=nvidia" alt="Jetson">
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Website-000?logo=vercel&logoColor=white" alt="Site Web"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/-Discord-5865F2?logo=discord&logoColor=white" alt="Discord"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<p align="center">
  <a href="../../README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-green" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

# BotBrain Open Source (BBOSS) <img src="../images/brand/bot_eyes.png" alt="🤖" width="50" style="vertical-align: middle;">

BotBrain est un cerveau open source pour robots : du logiciel et du matériel modulaires qui, montés sur une NVIDIA Jetson, permettent de téléopérer, cartographier, naviguer de manière autonome, détecter des objets avec YOLO et surveiller des robots ROS 2 à pattes ou à roues, le tout depuis un tableau de bord web. Tout tourne sur le robot lui-même, sans dépendre du cloud, et le boîtier et les supports imprimables en 3D vous permettent d'installer BotBrain sur votre robot sans complications.

- **Robots supportés :** Unitree Go2 et Go2-W, Unitree G1 et DirectDrive Tita, ou n'importe quel robot ROS 2 Humble avec son [propre package](../../botbrain_ws/README.md#creating-a-custom-robot-package)
- **Matériel de référence :** NVIDIA Jetson Orin Nano avec JetPack 6.2 (également compatible avec l'Orin AGX) et deux caméras Intel RealSense D435i



<h2 align="center">✨ Fonctionnalités en Aperçu</h2>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/dashboard_fleet.gif" alt="Tableau de Bord et Contrôle de Flotte" width="400"><br>
      <h3>Tableau de Bord et Contrôle de Flotte</h3>
      <p>Tableau de bord avec l'état de la flotte, les statistiques d'utilisation et des raccourcis vers les autres sections ; dans Flotte, connectez, changez et ajoutez des robots</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/cockpit.gif" alt="CockPit" width="400"><br>
      <h3>CockPit</h3>
      <p>Page de contrôle prête à l'emploi avec caméras avant et arrière (2D, profondeur et 3D), modèle 3D, carte et navigation, ainsi que des contrôles rapides</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/my_ui.gif" alt="Mon Interface" width="400"><br>
      <h3>Mon Interface</h3>
      <p>Composez votre propre tableau de bord avec des widgets de caméra, carte, modèle 3D, joystick, boutons et données du robot, à déplacer et redimensionner librement</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/waypoints.gif" alt="Waypoints" width="400"><br>
      <h3>Waypoints</h3>
      <p>Créez des trajets en cliquant sur la carte pour que le robot les parcoure de manière autonome, ainsi que des lieux et tracés enregistrés</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/botbrain.gif" alt="Moniteur BotBrain" width="400"><br>
      <h3>Moniteur BotBrain</h3>
      <p>Surveillez le Jetson : CPU/GPU/RAM, température, consommation et stockage, les nœuds de la machine à états avec diagnostics, et la connexion Wi-Fi</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/settings.gif" alt="Paramètres" width="400"><br>
      <h3>Paramètres</h3>
      <p>Choisissez la langue, la couleur du thème et le profil de vitesse, et configurez l'IA et le mappage de la manette</p>
    </td>
  </tr>
</table>

<p align="center">
  <img src="../../hardware/images/assembly.gif" alt="Assemblage de BotBrain" width="600"><br>
  <h3 align="center">Matériel Open Source</h3>
  <p>Rapide à imprimer en 3D, facile à assembler et conçu pour s'adapter à n'importe quel robot.
  Faites fonctionner votre robot avec BotBrain en moins de 30 minutes.</p>
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-Guide%20d%27assemblage%20du%20mat%C3%A9riel-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Regardez le guide d&#x27;assemblage du matériel de BotBrain"></a>
</p>


## Liste Complète des Fonctionnalités

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Support Multi-Robot</h3>
      <ul>
        <li><b>Unitree Go2 &amp; Go2-W</b> - Robots quadrupèdes avec interface matérielle et contrôle complets</li>
        <li><b>Unitree G1</b> - Humanoïde avec contrôle de locomotion et transitions FSM</li>
        <li><b>DirectDrive Tita</b> - Bipède à roues avec contrôle complet</li>
        <li><b>Robots personnalisés</b> - Framework extensible pour ajouter n&#x27;importe quelle plateforme compatible ROS2</li>
        <li><b>À pattes et à roues</b> - L&#x27;architecture supporte les deux types de locomotion</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/hardware.png" alt="" width="56"></p>
      <h3 align="center">Matériel et Capteurs</h3>
      <ul>
        <li><b>Boîtier imprimable en 3D</b> - Design à encliquetage avec adaptateurs de montage spécifiques à chaque robot (Go2, G1 et Direct drive Tita)</li>
        <li><b>Intel RealSense D435i</b> - Support de deux caméras pour la visualisation et le SLAM/Navigation</li>
        <li><b>IMU et odométrie</b> - Estimation de pose en temps réel sur toutes les plateformes supportées</li>
        <li><b>Surveillance de la batterie</b> - Charge, tension, courant et alerte de batterie faible</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">IA et Perception</h3>
      <ul>
        <li><b>Détection d&#x27;objets YOLO26</b> - Plus de 80 classes, optimisé avec TensorRT, suivi en temps réel sur BotBrain</li>
        <li><b>Historique des détections</b> - Page avec les détections de YOLO et les images de chacune</li>
        <li><b>Agent de chat IA</b> - Parlez au robot en langage naturel ; l&#x27;agent interroge et commande le robot en utilisant votre clé Anthropic, OpenAI ou Gemini</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Navigation Autonome</h3>
      <ul>
        <li><b>RTABMap SLAM</b> - Cartographie visuelle avec une ou deux caméras RealSense D435i, ou par LiDAR Livox MID360 sur le G1</li>
        <li><b>Intégration Nav2</b> - Planification de trajectoire, évitement d&#x27;obstacles dynamiques, comportements de récupération</li>
        <li><b>Planification de missions</b> - Créez et exécutez des patrouilles autonomes avec plusieurs waypoints</li>
        <li><b>Navigation par clic</b> - Définissez des destinations directement sur l&#x27;interface de la carte</li>
        <li><b>Gestion des cartes</b> - Cartographiez, reprenez une cartographie, sauvegardez, chargez, définissez la carte par défaut et la position initiale, et évaluez la qualité de la carte</li>
        <li><b>Édition de cartes</b> - Nettoyez une carte dans le navigateur et réécrivez-la sur le robot, avec une sauvegarde d&#x27;un niveau pour revenir en arrière</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">Orchestration du Système</h3>
      <ul>
        <li><b>Gestion du cycle de vie</b> - Démarrage/arrêt coordonné des nœuds avec ordonnancement des dépendances</li>
        <li><b>Machine d&#x27;état</b> - États du système avec marche/arrêt automatique</li>
        <li><b>Contrôle de vitesse par priorité</b> - Arbitrage des commandes par priorité (gamepad &gt; joystick virtuel &gt; navigation)</li>
        <li><b>Interrupteur de sécurité</b> - Verrouillage de sécurité logiciel pour toutes les commandes de mouvement</li>
        <li><b>Arrêt d&#x27;urgence</b> - Séquence d&#x27;e-stop complète</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/controls.png" alt="" width="56"></p>
      <h3 align="center">Interfaces de Contrôle</h3>
      <ul>
        <li><b>CockPit</b> - Page de contrôle préconfigurée avec caméras, modèle 3D, carte et actions rapides</li>
        <li><b>Mon Interface</b> - Tableau de bord personnalisable avec glisser-déposer et widgets redimensionnables</li>
        <li><b>Joysticks virtuels</b> - Contrôle à double stick tactile/souris avec réglage de la vitesse</li>
        <li><b>Support des gamepads</b> - N&#x27;importe quel gamepad compatible avec le navigateur, avec un mappage des boutons et des actions personnalisable</li>
        <li><b>Contrôle au clavier</b> - Contrôles WASD</li>
        <li><b>Profils de vitesse</b> - Plusieurs préréglages de vitesse pour différents modes opérationnels (Débutant, Normal et mode Insane)</li>
        <li><b>Actions du robot</b> - Se lever/se coucher, s&#x27;asseoir, gestes, verrouiller/déverrouiller, lumières, transitions de mode</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/camera.png" alt="" width="56"></p>
      <h3 align="center">Caméra et Vidéo</h3>
      <ul>
        <li><b>Streaming multi-caméra</b> - Découverte dynamique des topics de caméra avant, arrière et personnalisés</li>
        <li><b>Enregistrement dans le navigateur</b> - Enregistrez la vidéo des caméras et sauvegardez-la dans votre dossier de téléchargements</li>
        <li><b>Visualisation 3D</b> - Modèle du robot basé sur URDF avec superposition du scan laser et du chemin de navigation</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">Surveillance du Système</h3>
      <ul>
        <li><b>Statistiques Jetson</b> - Modèle de carte, version de JetPack, mode d&#x27;alimentation, temps de fonctionnement</li>
        <li><b>Surveillance CPU/GPU</b> - Utilisation par cœur, fréquence, mémoire, limitation thermique</li>
        <li><b>Suivi de l&#x27;alimentation</b> - Puissance actuelle et moyenne par rail</li>
        <li><b>Températures et ventilateurs</b> - Températures CPU/GPU/SOC avec statut du ventilateur</li>
        <li><b>Stockage et mémoire</b> - Alertes d&#x27;utilisation du disque, surveillance RAM/swap</li>
        <li><b>Redémarrage du système</b> - Redémarrez BotBrain depuis la page de santé</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/network.png" alt="" width="56"></p>
      <h3 align="center">Réseau et Flotte</h3>
      <ul>
        <li><b>Panneau de contrôle Wi-Fi</b> - Scan des réseaux, changement de réseau et surveillance du signal</li>
        <li><b>Modes de connexion</b> - Wi-Fi, 4G et hotspot, avec mesure de la latence</li>
        <li><b>Flotte</b> - Enregistrez plusieurs robots, voyez lesquels sont en ligne et passez de l&#x27;un à l&#x27;autre</li>
        <li><b>Diagnostics</b> - Santé des nœuds, logs d&#x27;erreur/d&#x27;avertissement, visualisation de la machine d&#x27;état</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/customization.png" alt="" width="56"></p>
      <h3 align="center">Personnalisation et UX</h3>
      <ul>
        <li><b>Thèmes clair/sombre</b> - Couleurs d&#x27;accentuation personnalisées, préférences persistantes</li>
        <li><b>Mises en page responsives</b> - Mobile, tablette et bureau avec support tactile</li>
        <li><b>Profil utilisateur</b> - Couleur du thème et profil de vitesse, sauvegardés dans Supabase</li>
        <li><b>Multi-langue</b> - Interface en anglais, portugais, espagnol, français et chinois</li>
        <li><b>Journal d&#x27;audit</b> - Historique d&#x27;événements consultable dans 10 catégories avec export CSV</li>
        <li><b>Analyse d&#x27;activité</b> - Cartes thermiques d&#x27;utilisation et suivi de l&#x27;utilisation du robot</li>
      </ul>
    </td>
  </tr>
</table>

## Table des Matières

- [Liste Complète des Fonctionnalités](#liste-complète-des-fonctionnalités)
- [Vue d'Ensemble](#vue-densemble)
- [Structure du Projet](#structure-du-projet)
- [Prérequis](#prérequis)
- [Installation](#installation)
  - [Configuration Matérielle](#1-configuration-matérielle)
  - [Configuration Logicielle](#2-configuration-logicielle)
  - [Après le Redémarrage](#3-après-le-redémarrage)
- [Développement Frontend](#développement-frontend)
- [Configuration](#configuration)
- [Développement](#développement)
- [Désinstallation et réinitialisation](#désinstallation-et-réinitialisation)
- [Robots Personnalisés](#ajouter-le-support-pour-dautres-robots--robots-personnalisés)
- [Dépannage](#dépannage)
- [Contribution](#contribution)
- [À propos de BotBot](#à-propos-de-botbot)
- [BotBrain Pro](#botbrain-pro)
- [Sécurité](#sécurité)
- [Bibliothèques Tierces](#bibliothèques-tierces)
- [Licence](#licence)

## Vue d'Ensemble

BotBrain se compose de trois composants principaux :

### Matériel
Un boîtier imprimable en 3D avec des supports internes conçus pour abriter une carte NVIDIA Jetson et deux caméras Intel RealSense D435i. La conception modulaire vous permet de connecter BotBrain à diverses plateformes robotiques sans fabrication sur mesure.

### Frontend
Un tableau de bord web Next.js 15 construit avec React 19 et TypeScript. Il fournit le contrôle du robot en temps réel, le streaming des caméras, la visualisation de la carte, la planification de missions, la surveillance du système et la gestion de flotte—le tout accessible depuis n'importe quel navigateur sur votre réseau.

### Robot (Workspace ROS2)
Une collection de packages ROS2 Humble qui gèrent :
- **Bringup et Orchestration** (`bot_bringup`) - Lancement et coordination du système
- **Localisation** (`bot_localization`) - SLAM basé sur RTABMap pour la cartographie et le positionnement
- **Navigation** (`bot_navigation`) - Intégration Nav2 pour le déplacement autonome
- **Perception** (`bot_yolo`) - Détection d'objets YOLO26
- **Pilotes de Robots** - Packages spécifiques à chaque plateforme pour Unitree Go2, Go2-W et G1, DirectDrive Tita et les robots personnalisés

<p align="center">
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-Rejoignez%20la%20communaut%C3%A9-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Rejoignez notre serveur Discord pour discuter de BotBrain et de robotique"></a>
</p>

---

## Structure du Projet

```
BotBrain/
├── docker-compose.yaml # Tous les groupes de nœuds ROS + le serveur web
├── frontend/          # Tableau de bord web Next.js 15 (React 19, TypeScript)
├── botbrain_ws/       # Workspace ROS 2 Humble
│   ├── robot_config.yaml         # Créé par l'installateur : modèle du robot, interfaces, caméras, Wi-Fi
│   └── src/
│       ├── bot_bringup/          # Lancement principal et orchestration du système
│       ├── bot_custom_interfaces/# Messages, services et actions ROS 2 personnalisés
│       ├── bot_jetson_stats/     # Surveillance du matériel Jetson
│       ├── bot_localization/     # SLAM RTABMap
│       ├── bot_navigation/       # Navigation autonome Nav2
│       ├── bot_state_machine/    # Gestion du cycle de vie et des états
│       ├── bot_yolo/             # Détection d'objets YOLO26
│       ├── g1_pkg/               # Support Unitree G1
│       ├── go2_pkg/              # Support Unitree Go2
│       ├── go2w_pkg/             # Support Unitree Go2W
│       └── tita_pkg/             # Support du robot DirectDrive Tita
├── supabase/          # Stack Supabase auto-hébergée (base de données, stockage et API)
├── utils/             # get-botbrain.sh, install.sh, link_robot.sh ; systemd/ (unités) et templates/ (configs)
├── hardware/          # Boîtier imprimable en 3D (STL/STEP/3MF)
└── docs/              # Documentation
```

Les modèles URDF/XACRO se trouvent dans chaque package de robot (`{robot_model}_pkg`),
et non dans un package de description partagé.

---

## Prérequis

<table>
  <tr>
    <th>Matériel</th>
    <th>Logiciel</th>
  </tr>
  <tr>
    <td valign="top">

| Composant | Prérequis |
|-----------|-------------|
| **Calcul** | NVIDIA Jetson Orin Nano (également compatible avec l'Orin AGX) |
| **Caméras** | 2x Intel RealSense D435i |
| **Robot** | Robot ROS2 Humble ou Unitree Go2 et Go2-W, Unitree G1, Direct Drive Tita, ou [robot personnalisé](../../botbrain_ws/README.md#creating-a-custom-robot-package) |
| **Réseau** | Connexion Ethernet ou WiFi |

</td>
    <td valign="top">

| Composant | Prérequis |
|-----------|-------------|
| **OS** | JetPack 6.2 (Ubuntu 22.04) recommandé |
| **Conteneur** | Docker & Docker Compose, avec le runtime NVIDIA (NVIDIA Container Toolkit de JetPack) |
| **Node.js** | v20+ (uniquement pour le développement frontend local) |

</td>
  </tr>
</table>

---

## Installation

BotBrain a deux composants principaux : le **matériel** (boîtier imprimé en 3D et composants internes) et le **logiciel** (application web frontend et workspace ROS2).

### 1. Configuration Matérielle

Imprimez le boîtier en 3D et assemblez les composants électroniques.

**Pièces Principales :** Imprimante 3D, filament PLA, NVIDIA Jetson, 2x RealSense D435i, convertisseur de tension.

> **[Guide d'Assemblage du Matériel](hardware/README_fr.md)** - Instructions détaillées pour construire votre BotBrain
>
> **[Vidéo Complète d'Assemblage](https://youtu.be/K1lyTW0uXOc)** - Tutoriel vidéo complet, étape par étape, du processus d'assemblage de BotBrain

### 2. Configuration Logicielle

> **[Guide d'Installation](../installation-guide.md)** - Première fois avec BotBrain ? Ce guide parcourt chaque écran de l'installateur, explique ce que demande chaque champ et où trouver la réponse, et liste les erreurs les plus courantes et comment les résoudre. Les deux méthodes d'installation ci-dessous ouvrent le même assistant.

**Système d'Exploitation :**
- **NVIDIA JetPack 6.2** (recommandé)
- D'autres distributions Linux peuvent fonctionner, mais ne sont pas officiellement supportées

#### Installation Rapide (recommandée)

Lancez cette unique commande sur l'ordinateur du robot :

```bash
curl -fsSL https://raw.githubusercontent.com/botbotrobotics/BotBrain/main/utils/get-botbrain.sh | bash
```

Elle installe d'abord les dépendances de base et Docker (avec son runtime NVIDIA), puis clone le
dépôt BotBrain (dans `~/BotBrain`) et ouvre l'assistant de configuration
interactif, où vous choisissez le modèle du robot, le réseau Wi-Fi, le backend et
les caméras (les interfaces réseau sont détectées automatiquement). Une fois que vous confirmez, elle télécharge les images des conteneurs,
installe les services systemd, met en place un backend [Supabase](https://supabase.com/docs/guides/self-hosting)
local pour le tableau de bord web (toutes les clés et tous les mots de passe générés automatiquement) et
compile le workspace ROS et le frontend.

Options : `--dir <chemin>` pour installer ailleurs, `--branch <nom>` pour
une autre branche, `--no-run` pour télécharger sans ouvrir l'assistant.

Quand l'assistant a terminé, redémarrez le système :

```bash
sudo reboot
```

#### Installation Manuelle (alternative)

Si vous préférez inspecter chaque étape :

1. Installez Docker Engine + le plugin compose — consultez le
   [guide officiel d'installation de Docker](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository)
   et les [étapes post-installation](https://docs.docker.com/engine/install/linux-postinstall/)
   pour utiliser Docker sans sudo. Enregistrez ensuite le runtime NVIDIA, utilisé
   par les conteneurs :

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

2. Clonez le dépôt et lancez l'installateur :

```bash
git clone https://github.com/botbotrobotics/BotBrain.git
cd BotBrain
sudo ./utils/install.sh
```

   Cela ouvre le même assistant de configuration que l'installation rapide — consultez le
   [Guide d'Installation](../installation-guide.md) pour un parcours de
   chaque écran.

3. Redémarrez le système :

```bash
sudo reboot
```

> ⚠️ **Avertissement**
>
> **Une installation par machine.** Les deux méthodes écrivent les mêmes
> unités systemd et les noms des conteneurs sont fixes : un second checkout
> sur la même carte prend la place du premier au lieu de tourner à côté de lui.
> Réinstaller dans un autre répertoire fait pointer `botbrain.service`,
> `web_server.service`, `supabase.service`, `clock_guard.service` et
> `clock_save.service` vers le nouvel emplacement, et la base de
> données (un bind mount à l'intérieur du checkout) est remplacée par une base vide. Pour
> déplacer une installation, désinstallez-la d'abord — voir
> [Désinstallation et réinitialisation](#désinstallation-et-réinitialisation).

#### À propos du backend Supabase

Le tableau de bord web utilise Supabase comme base de données et stockage de fichiers.
L'installateur met en place une instance **locale, auto-hébergée**, automatiquement — aucun
compte cloud n'est nécessaire. Elle tourne en tant que `supabase.service`, aux côtés des
autres services de BotBrain :

```bash
sudo systemctl start|stop supabase.service   # gérer le backend
sh supabase/run.sh secrets                   # afficher les clés/mots de passe générés
```

> **[supabase/README.md](../../supabase/README.md)** - Détails, maintenance et instructions de réinitialisation

> 🛑 **Attention**
>
> **Sans connexion.** Le tableau de bord tourne en tant qu'utilisateur local unique, sans mot de passe, et
> c'est pourquoi la clé anon donne un accès total à la base de données. Gardez le robot sur un réseau de confiance
> et n'exposez jamais les ports de Supabase à Internet — voir le
> [modèle de sécurité](../../supabase/README.md#security-model-one-local-user-no-rls).

### 3. Après le Redémarrage

Quelle que soit la méthode choisie, le système démarre désormais automatiquement, à chaque
démarrage, les conteneurs Docker de tous les nœuds ROS2, du serveur web et de Supabase.

#### Accédez à l'Interface Web

| Méthode d'Accès | URL |
|---------------|-----|
| Même ordinateur | `http://localhost` |
| Accès réseau | `http://<JETSON_IP>` |

Trouvez l'adresse IP de votre Jetson :
```bash
hostname -I
```

> ℹ️ **Remarque**
>
> Assurez-vous que les deux appareils sont sur le même réseau et que le port 80 n'est pas bloqué par un pare-feu.


#### Liaison du robot

Il n'y a pas de compte à créer : le tableau de bord tourne en tant qu'utilisateur local unique. Au
premier démarrage après l'installation, le robot apparaît de lui-même sur la page **Flotte** du
tableau de bord, sous le nom de son modèle, prêt à être connecté depuis n'importe quel appareil du réseau.
Au même démarrage, il émet lui-même la clé que bot_yolo
utilise pour envoyer ses détections et l'écrit dans un bloc géré du `.env` (qui est
dans le gitignore et jamais commité — vos propres valeurs dans ce fichier sont
préservées). C'est auto-réparateur : réinitialisez la base de données et le démarrage suivant émet une clé
nouvelle.

Pour lier immédiatement, sans attendre un redémarrage :

```bash
sudo ./utils/link_robot.sh
```

Jusqu'à la liaison, YOLO fonctionne normalement et n'envoie simplement rien. Vérifiez
avec :

```bash
docker logs yolo 2>&1 | grep "Supabase configured"
```

---

## Développement Frontend

Le tableau de bord se trouve dans `frontend/` (Next.js 15). Le serveur de développement a besoin d'un backend Supabase de BotBrain qui répond **sur la même machine** : dans le navigateur, l'hôte de l'URL Supabase est toujours remplacé par celui de la barre d'adresse, et seul le port vient de la configuration.

### Sur le robot

Le service `web_server_dev` lance `npm run dev` avec le même `.env` à la racine que le tableau de bord de production, sur le même port :

```bash
sudo systemctl stop web_server.service   # libère le port du tableau de bord
docker compose up web_server_dev
```

Il écrit dans le même `frontend/.next` que le build de production. Pour revenir au tableau de bord normal, recompilez avant de relancer le service :

```bash
docker compose up web_server_builder
sudo systemctl start web_server.service
```

### Sur votre machine

Lancez le backend en local ([supabase/README.md](../../supabase/README.md#setup)) puis :

```bash
cd frontend
cp .env.example .env.local   # URL et clé anon : `sh supabase/run.sh secrets`, depuis la racine
npm install
npm run dev
```

Les variables sont documentées dans `frontend/.env.example` lui-même. Le `.env.local` ne sert que dans ce cas : le tableau de bord conteneurisé l'ignore et lit le `.env` à la racine, généré par `utils/install.sh`.

Avant d'ouvrir une PR, lancez `npm run lint` et `npm run build`.

---

## Configuration

### Configuration du Robot

L'installateur crée `botbrain_ws/robot_config.yaml` à partir du modèle [`utils/templates/robot_config.yaml`](../../utils/templates/robot_config.yaml) et le remplit ; éditez-le pour changer quelque chose par la suite :

```yaml
robot_configuration:
  robot_model: ""                  # go2, go2w, g1, tita ou le nom de votre package personnalisé
  serial_number: ""                # Identifiant de ce BotBrain (optionnel)
  network_interface: ""            # Interface reliée au robot : reçoit une IP statique et est utilisée par DDS
  tita_namespace: ""               # Uniquement pour le Tita
  wifi_interface: ""               # Interface Wi-Fi contrôlée par le panneau Wi-Fi du tableau de bord
  wifi_ssid: ""
  wifi_password: ""
  default_map: "dummy.db"          # Carte chargée au démarrage, dans {robot_model}_pkg/maps/
  camera_serial_number:
    front: ''                      # Numéro de série de la caméra avant (vide = caméra désactivée)
    back: ''                       # Numéro de série de la caméra arrière
```

Après l'édition, redémarrez la stack : `sudo systemctl restart botbrain.service`. Si
vous changez la `network_interface`, ajustez aussi `botbrain_ws/cyclonedds_config.xml`,
que l'installateur génère à partir d'elle.

### Configuration des Caméras

**go2 / go2w** — les numéros de série des caméras se trouvent dans le `robot_config.yaml` du workspace, sous `camera_serial_number` (`front`/`back`) ; une caméra n'est lancée que si son numéro de série est présent. Les transformations de montage (TF) sont des articulations fixes dans la description du robot (`{robot_model}_pkg` xacro/urdf).

**tita** — comme ci-dessus : les numéros de série vont dans le `robot_config.yaml`. Les
costmaps du Tita sont construits à partir de `front_camera/scan` et
`back_camera/scan`, ses caméras sont donc le capteur d'obstacles principal, et non
un accessoire.

**g1** — les caméras sont **optionnelles et non activées par défaut**. Le G1 cartographie et navigue
avec le lidar MID360, donc aucune caméra ne participe à la cartographie ni à la navigation ;
elles servent uniquement à la visualisation dans le tableau de bord. Nous recommandons la
caméra de la tête du robot : débranchez-la de la Jetson du G1, branchez-la sur le port USB-C
de la Jetson du BotBrain et indiquez son numéro de série dans `front`. Le BotBrain active au
maximum deux caméras (`front` et `back`), donc celle de la tête occupe l'un de ces emplacements.

L'articulation `d435_joint` commentée dans `botbrain_ws/src/g1_pkg/xacro/robot.xacro` est la
transformation de la caméra de la tête, mesurée sur le torse.

Trouvez les numéros de série de vos caméras :
```bash
rs-enumerate-devices | grep "Serial Number"
```

---

## Développement

### Gérer les services

BotBrain tourne sous forme de trois unités systemd, et c'est la manière supportée de démarrer et
d'arrêter la stack :

```bash
sudo systemctl restart botbrain.service     # tous les conteneurs de nœuds ROS
sudo systemctl restart supabase.service     # base de données, auth, stockage
sudo systemctl status botbrain.service      # est-ce actif ?
journalctl -u botbrain.service -b           # logs du démarrage
```

### Recompiler après un changement de code

L'install space de colcon est une **copie**, pas un symlink. Rien de ce que vous éditez
dans `botbrain_ws/src/` n'atteint les nœuds en cours d'exécution tant que vous n'avez pas recompilé et redémarré le
conteneur qui les héberge :

```bash
# Un package (utilisez yolo_base au lieu de base pour bot_yolo)
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"

# Tout, comme le fait l'installateur
docker compose up builder_base builder_yolo

# Puis redémarrez la stack du robot pour que les nœuds prennent le nouveau build
sudo systemctl restart botbrain.service
```

Modifier `bot_custom_interfaces` a un effet en cascade : tout package qui en dépend
doit être recompilé, lancez donc le `builder_base` complet dans ce cas.
Si vous avez **supprimé** un message ou un service, effacez d'abord le build de ce package.
Le build incrémental conserve le code généré du type supprimé et casse le type
support Python de tous les nœuds Python :

```bash
docker compose run --rm --no-deps base bash -lc "rm -rf /botbrain_ws/build/bot_custom_interfaces /botbrain_ws/install/bot_custom_interfaces"
```

Le frontend suit la même règle — le conteneur de production sert un build, il faut donc
le recompiler et recréer le serveur après avoir modifié `frontend/` :

```bash
docker compose up web_server_builder
docker compose up -d --force-recreate web_server_prod
```

### Conteneurs de développement

`docker-compose.yaml` fournit deux shells jetables qui montent le workspace et
rejoignent le même réseau DDS, pratiques pour lancer des nœuds à la main :

```bash
# Image de base ROS
docker compose up dev -d
docker compose exec dev bash

# L'image YOLO (TensorRT, ultralytics)
docker compose up dev_yolo -d
docker compose exec dev_yolo bash
```

Ces conteneurs ouvrent seulement un shell et peuvent tourner en même temps que la stack. Si vous
lancez à la main un nœud que la stack fait déjà tourner (le même nom de nœud, ou la même caméra),
arrêtez d'abord la stack (`sudo systemctl stop botbrain.service`) pour que les deux ne
se disputent pas le nœud.

---

## Désinstallation et réinitialisation

Pour supprimer BotBrain, ou pour déplacer une installation vers un autre répertoire :

```bash
# 1. Arrêtez et désactivez les services
sudo systemctl disable --now botbrain.service web_server.service supabase.service \
    clock_guard.service clock_save.timer
sudo rm /etc/systemd/system/{botbrain,web_server,supabase,clock_guard,clock_save}.service \
    /etc/systemd/system/clock_save.timer
sudo systemctl daemon-reload
sudo systemctl start systemd-timesyncd        # le clock guard l'arrête à chaque démarrage
sudo rm -rf /var/lib/botbrain                 # la dernière heure enregistrée par le clock guard

# 2. Supprimez les conteneurs (depuis le répertoire d'installation)
docker compose down --remove-orphans
(cd supabase && docker compose down)

# 3. Optionnel : effacez la base de données et les ~55 Go d'images
sudo rm -rf supabase/volumes/db/data          # efface toutes les données
docker image rm botbotrobotics/botbrain:base botbotrobotics/botbrain:yolo
```

Pour réinitialiser uniquement le backend en conservant l'installation, voir
[supabase/README.md](../../supabase/README.md#resetting). Après avoir effacé la base de données, le
démarrage suivant émet automatiquement une nouvelle clé du robot.

---

## Ajouter le Support pour d'Autres Robots / Robots Personnalisés

Pour ajouter le support d'une nouvelle plateforme robotique à BotBrain :

1. **Backend/Stack ROS2** : Suivez le guide complet [Création d'un Package de Robot Personnalisé](../../botbrain_ws/README.md#creating-a-custom-robot-package)
2. **Frontend** : les profils de robot sont du code. Créez `frontend/src/config/robot-profiles/profiles/<id>.ts`, enregistrez-le dans `index.ts` et dans `model-slug-map.ts` (dans le même dossier), placez l'URDF et les maillages dans `frontend/public/robot-models/<nom>/` et incluez le modèle dans `frontend/src/components/robot-3d-viewer.tsx`

---

## Dépannage

### Échec de la Connexion WebSocket
rosbridge tourne dans son propre conteneur, pas dans `bringup`.
- Vérifiez que le conteneur est actif : `docker compose ps rosbridge`
- Consultez ses logs : `docker compose logs -f rosbridge`
- Vérifiez que le nœud est en cours d'exécution : `docker compose exec rosbridge bash -lc "ros2 node list | grep rosbridge"`
- Vérifiez que le pare-feu autorise le port 9090 : `sudo ufw allow 9090`
- Assurez-vous que l'IP est correcte dans les paramètres de connexion du robot dans l'interface

### Caméra Non Détectée
- Listez les caméras connectées : `rs-enumerate-devices`
- Vérifiez les connexions USB et assurez-vous que les caméras sont alimentées
- Vérifiez les numéros de série des caméras dans `camera_serial_number`, dans le `robot_config.yaml` (valable pour tous les modèles)
- Vérifiez les permissions USB : `sudo usermod -a -G video $USER`

### Problèmes avec Docker
- Assurez-vous que Docker fonctionne sans sudo (voir les instructions d'installation)
- Vérifiez que le runtime NVIDIA est enregistré — chaque service de
  `docker-compose.yaml` exige `runtime: nvidia` :
  ```bash
  docker info --format '{{json .Runtimes}}' | grep -o nvidia
  ```
  Sur Jetson, `nvidia-smi` n'existe pas ; utilisez `jtop` ou `tegrastats` sur l'hôte pour
  surveiller le GPU.
- Consultez les logs du conteneur : `docker compose logs -f bringup`

### Un Nœud Ne Démarre Pas Après la Recréation du Conteneur
La plupart des nœuds de BotBrain sont des **LifecycleNodes** ROS 2 et rien ne les fait
passer d'un état à l'autre tout seul — `bot_state_machine` les pilote à partir des commandes du
tableau de bord. Un conteneur fraîchement recréé reste en `unconfigured` jusqu'à ce que quelqu'un
l'active, et un nœud bloqué bloque tout ce qui dépend de lui.

```bash
ros2 lifecycle get /<nom_du_noeud>            # voir l'état actuel
ros2 lifecycle set /<nom_du_noeud> configure  # faire la transition à la main
```

La page Health du tableau de bord affiche et contrôle toute la chaîne.

### Ma Modification d'un Package ROS N'a Aucun Effet
L'install space de colcon est une **copie**, pas un symlink : éditer quoi que ce soit
dans `botbrain_ws/src/` ne change rien tant que vous n'avez pas recompilé. Voir
[Recompiler après un changement de code](#recompiler-après-un-changement-de-code).

### Le Frontend Ne Charge Pas
- Vérifiez l'URL et la clé anon de Supabase. Pour le tableau de bord conteneurisé, elles
  se trouvent dans le `.env` à la **racine du dépôt** ; pour `npm run dev`, dans
  `frontend/.env.local`
- Vérifiez la console du navigateur pour les erreurs
- Si vous utilisez `npm run dev`, confirmez que Node.js est en v20 ou plus récent : `node --version`

### Le Robot Ne Bouge Pas
- Vérifiez que twist_mux publie : `docker compose exec bringup bash -lc "ros2 topic echo /cmd_vel_out"`
- Vérifiez que l'interface matérielle du robot est active : `docker compose exec bringup bash -lc "ros2 lifecycle get /robot_node"`
- Vérifiez si l'arrêt d'urgence est activé dans l'interface

### Besoin de Plus d'Aide ?
Rejoignez notre [communauté Discord](https://discord.gg/CrTbJzxXes) pour un support en temps réel et des discussions avec la communauté BotBrain.

---

## Contribution

Nous acceptons les contributions ! Que vous corrigiez des bugs, ajoutiez des fonctionnalités, amélioriez la documentation ou ajoutiez le support de nouveaux robots, votre aide est appréciée. Si vous pouvez rendre BotBrain meilleur ou plus rapide, apportez votre contribution.

Rejoignez notre [serveur Discord](https://discord.gg/CrTbJzxXes) pour discuter d'idées, obtenir de l'aide ou vous coordonner avec d'autres contributeurs.

### Flux de Développement

1. **Forkez le Dépôt**
   ```bash
   # Forkez via l'interface de GitHub et clonez votre fork
   git clone https://github.com/<votre-utilisateur>/BotBrain.git
   cd BotBrain
   ```

2. **Créez une Branche de Fonctionnalité**
   ```bash
   git checkout -b feature/your-amazing-feature
   ```

3. **Effectuez Vos Modifications**
   - Ajoutez des tests pour les nouvelles fonctionnalités
   - Mettez à jour les fichiers README pertinents
   - Assurez-vous que tous les packages compilent avec succès
   - Suivez les standards de codage ROS 2

4. **Testez Soigneusement**

5. **Committez Vos Modifications**
   ```bash
   git add .
   git commit -m "Add feature: brief description of changes"
   ```

6. **Poussez vers Votre Fork**
   ```bash
   git push origin feature/your-amazing-feature
   ```

7. **Soumettez une Pull Request**
   - Fournissez une description claire de vos modifications
   - Référencez les issues liées
   - Incluez des captures d'écran ou des vidéos pour les changements d'UI/de comportement

---

## À propos de BotBot

<p align="center">
  <a href="https://www.botbot.bot/aboutus/"><img src="../images/brand/botbot_logo.png" alt="BotBot" width="200"></a>
</p>

BotBot transforme les robots en systèmes qui travaillent : nous développons le matériel, le logiciel et les intégrations qui aident les organisations à mettre des robots en service. Nous sommes un intégrateur indépendant, sans lien avec les fabricants, avec des bureaux et des équipes d'ingénierie à São Paulo (Brésil) et à Lisbonne (Portugal). Ce dépôt est BotBrain Open Source, la version gratuite et open source. Pour un usage professionnel, BotBot propose BotBrain Pro et des accessoires comme la CamCam, la Charge Utile de Livraison et le BotNet.

<p align="center">
  <a href="https://www.botbot.bot/"><img src="https://img.shields.io/badge/Site%20web-botbot.bot-821DB7?style=for-the-badge" alt="Site web"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/LinkedIn-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/YouTube-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="YouTube"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Discord"></a>
</p>

---

## BotBrain Pro

<p align="center">
  <a href="https://www.youtube.com/watch?v=RvX8-R4WAJE">
    <img src="https://img.youtube.com/vi/RvX8-R4WAJE/maxresdefault.jpg" alt="Vidéo de BotBrain Pro" width="600">
  </a>
  <br>
  <em>▶ Regardez la vidéo sur YouTube</em>
</p>

Le BotBrain le plus puissant. Le Pro fait tout ce que fait la version Open Source et ajoute ce dont les équipes et les entreprises ont besoin pour des déploiements professionnels : jusqu'à 275 TOPS d'IA en périphérie (Jetson AGX Orin 64 Go), LiDAR L2, deux RealSense D455 et un GPS RTK d'une précision centimétrique, connectivité 4G/5G, Wi-Fi 6 et HaLow, applications natives pour iOS, Android, Windows et macOS et modèles d'IA sur mesure. Il fonctionne avec des charges utiles comme la CamCam (RGB + thermique), la Charge Utile de Livraison et le BotNet, avec configuration, maintenance et support dédié de BotBot.

<p align="center">
  <a href="https://www.botbot.bot/products/botbrain-pro/"><img src="https://img.shields.io/badge/En%20savoir%20plus-BotBrain%20Pro-2a1745?style=for-the-badge" alt="En savoir plus"></a>
  <a href="https://www.botbot.bot/testdrive"><img src="https://img.shields.io/badge/R%C3%A9servez%20votre-essai-8A2BE2?style=for-the-badge" alt="Réservez votre essai"></a>
</p>

---

## Sécurité

Les robots peuvent blesser des personnes et s'endommager eux-mêmes lorsqu'ils sont mal utilisés ou pendant le développement. Veuillez observer ces pratiques de sécurité :

- **Utilisez un E-stop physique** - Ne comptez jamais uniquement sur les arrêts logiciels
- **Changez les clés API** en cas de fuite
- **Testez d'abord les modifications avec le robot suspendu ou dans une zone isolée**, avant de l'utiliser près de personnes
- **Gardez vos distances avec le robot** pendant les tests initiaux

> ⚠️ **Avertissement**
>
> BotBot n'est pas responsable des défaillances, accidents ou dommages résultant de l'utilisation de ce logiciel ou matériel. L'utilisateur assume l'entière responsabilité de l'exploitation sécurisée, des tests et du déploiement des robots utilisant BotBrain.

---

## Bibliothèques Tierces

Consultez [docs/DEPENDENCIES.md](../DEPENDENCIES.md) pour une liste complète des packages frontend et ROS utilisés.

---

## Licence

Ce projet utilise **deux licences** :

- **Logiciel et documentation** — [GNU AGPL-3.0](../../LICENSE)
- **Matériel** — [CERN-OHL-S-2.0](../../hardware/LICENSE)

Consultez [LICENSING.md](../LICENSING.md) pour le détail de la licence qui s'applique à chaque partie.

---

<p align="center">Fait avec 💜 au Brésil</p>

<p align="right">
  <img src="../images/brand/icon.png" width="110">
</p>
