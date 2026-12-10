<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">Manuel d'Assemblage du Matériel BotBrain</h1>

<p align="center">
  Boîtiers imprimables en 3D et pièces d'interface pour les robots du BotBrain.<br>
  Impression, nomenclature et assemblage étape par étape.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/licence-CERN--OHL--S--2.0-blue" alt="Licence CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/imprimante-Bambu%20Lab%20H2D-00AE42" alt="Bambu Lab H2D">
  <img src="https://img.shields.io/badge/mat%C3%A9riau-PLA%2B-8A2BE2" alt="PLA+">
  <img src="https://img.shields.io/badge/robots-Go2%20%C2%B7%20Go2--W%20%C2%B7%20G1%20%C2%B7%20Tita-555555" alt="Robots pris en charge">
</p>

<p align="center">
  <a href="../../../hardware/README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-green" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

<p align="center">
  <img src="../../../hardware/images/assembly.gif" alt="Assemblage du BotBrain" width="600">
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-Vid%C3%A9o%20compl%C3%A8te%20d%27assemblage-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Vidéo complète d'assemblage"></a>
</p>

---

## Choisissez votre parcours

<table align="center">
  <tr>
    <td align="center" width="25%">
      <a href="#assemblage-du-botbrain"><b>🧠 BotBrain</b></a><br>
      <sub>Boîtier et électronique.<br>Commencez ici.</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interface-unitree-go2--go2-w"><b>🐕 Go2 / Go2-W</b></a><br>
      <sub>Interface pour les quadrupèdes Unitree</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interface-unitree-g1"><b>🤖 G1</b></a><br>
      <sub>Interface pour l'humanoïde Unitree</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interface-tita"><b>🛞 Tita</b></a><br>
      <sub>Interface pour le Direct Drive Tita</sub>
    </td>
  </tr>
</table>

### Sommaire

- [Vue d'Ensemble](#vue-densemble)
- [Prérequis Généraux](#prérequis-généraux)
- [Paramètres d'Impression](#paramètres-dimpression)
- [Assemblage du BotBrain](#assemblage-du-botbrain)
- [Assemblages d'Interface du Robot](#assemblages-dinterface-du-robot)
  - [Interface Unitree Go2 / Go2-W](#interface-unitree-go2--go2-w)
  - [Interface Unitree G1](#interface-unitree-g1)
  - [Interface Tita](#interface-tita)
- [Licence](#licence)

---

## Vue d'Ensemble

Le matériel du BotBrain se compose de deux éléments principaux :

| | Élément | Rôle |
|:---:|---|---|
| 🧠 | **BotBrain** | Le boîtier principal qui abrite toute l'électronique |
| 🔩 | **Interface du Robot** | Un adaptateur de montage propre à votre plateforme robotique |

Vous devrez d'abord assembler le BotBrain, puis le fixer sur l'interface adaptée à votre plateforme.

### Structure des Répertoires

```
hardware/
├── BotBrain/          # Fichiers du boîtier principal
├── G1/                # Interface Unitree G1
├── Go2/               # Interface Unitree Go2/Go2-W
└── Tita/              # Interface Direct Drive Tita
```

### Formats de Fichier

| Format | Utilisation |
|---------|----------|
| **.3mf** | Projet Bambu Studio, avec les paramètres recommandés déjà appliqués. Les autres trancheurs n'ouvrent que la géométrie : utilisez les [paramètres d'impression](#paramètres-dimpression) recommandés |
| **.stl** | Format universel, compatible avec tous les trancheurs |
| **.step** | Format CAO pour les modifications |

---

## Prérequis Généraux

### Outils Nécessaires

| Outil | Usage |
|------|---------|
| 🖨️ Imprimante 3D | Impression du boîtier et des pièces d'interface |
| 🪛 Tournevis cruciforme et clés Allen | Fixation des composants |
| ✂️ Pince à dénuder | Préparation des câbles |
| 🤏 Pince brucelles | Manipulation des petits composants |
| 🔧 Pince coupante | Retrait des supports |
| 🧽 Papier de verre | Finition des pièces |
| 🧴 Colle instantanée (facultatif) | Collage des inserts filetés |
| 🔥 Fer à souder et étain (si vous fabriquez les câbles) | Soudure des pigtails et du câble DB25 de la Tita |

### Précautions de Sécurité

> 🛑 **Attention**
>
> Coupez toujours l'alimentation avant l'assemblage ou le démontage.
> Vérifiez la polarité avant de mettre sous tension.

- Manipulez les composants électroniques avec précaution pour éviter les décharges électrostatiques (portez un bracelet antistatique ESD si vous en avez un)
- Portez des lunettes de protection pour retirer les supports des impressions

---

## Paramètres d'Impression

Paramètres recommandés dans Bambu Studio pour toutes les pièces matérielles du BotBrain.

> 💡 **Astuce**
>
> **Buse recommandée : 0,2 mm**, pour plus de détail et de précision.

<table>
  <tr>
    <th>Couches et parois</th>
    <th>Supports</th>
  </tr>
  <tr>
    <td valign="top">

| Paramètre | Valeur |
|---|---|
| Layer Height | 0,2 mm |
| Initial Layer Height | 0,2 mm |
| Wall Loops | 4 |
| Sparse Infill Density | 30 % |

</td>
    <td valign="top">

| Paramètre | Valeur |
|---|---|
| Enable Support | Oui |
| Support Critical Regions Only | Oui |
| Top Z Distance | 0,24 mm |
| Top Interface Layers | 4 |
| Interface Pattern | Grid |
| Support/Object XY Distance | 0,5 mm |
| Z Overrides X/Y | Oui |

</td>
  </tr>
</table>

> ℹ️ **Remarque**
>
> **Configuration validée :** ces valeurs ont été ajustées sur une Bambu Lab H2D avec du filament PLA+ eSUN.

> ⚠️ **Avertissement**
>
> **Vous utilisez une autre imprimante ou un autre matériau ?** Les paramètres idéaux peuvent varier selon l'imprimante, la taille de la buse et le filament utilisés. D'autres matériaux et paramètres peuvent fonctionner, mais seule cette combinaison a été validée. Si vous en utilisez une autre, vérifiez la résistance thermique et mécanique des pièces ainsi que les tolérances dimensionnelles, pour garantir l'ajustement avec le robot et avec les composants.

---

## Assemblage du BotBrain

Le BotBrain est le boîtier principal qui abrite toute l'électronique. Terminez cet assemblage avant de fixer une interface robot.

### Nomenclature - BotBrain

<details open>
<summary><b>🖨️ Pièces imprimées en 3D</b></summary>

| Pièce | Quantité | Fichiers | Notes |
|------|:---:|------|-------|
| Couvercle Supérieur | 1 | [3MF](../../../hardware/BotBrain/top_lid.3mf) · [STL](../../../hardware/BotBrain/top_lid.stl) · [STEP](../../../hardware/BotBrain/top_lid.step) | Couvercle principal |
| Boîtier Inférieur | 1 | [3MF](../../../hardware/BotBrain/bottom_case.3mf) · [STL](../../../hardware/BotBrain/bottom_case.stl) · [STEP](../../../hardware/BotBrain/bottom_case.step) | Logement des composants |
| Vis Arrière | 1 | [3MF](../../../hardware/BotBrain/rear_screw.3mf) · [STL](../../../hardware/BotBrain/rear_screw.stl) · [STEP](../../../hardware/BotBrain/rear_screw.step) | |
| Insert fileté de la vis arrière | 1 | [3MF](../../../hardware/BotBrain/rear_screw_insert.3mf) · [STL](../../../hardware/BotBrain/rear_screw_insert.stl) · [STEP](../../../hardware/BotBrain/rear_screw_insert.step) | |

</details>

<details open>
<summary><b>⚡ Électronique</b></summary>

| Composant | Quantité | Notes |
|-----------|:---:|-------|
| Jetson Orin Nano Developer Kit | 1 | Kit complet, avec la structure en plastique qui maintient les antennes Wi-Fi |
| Câble USB-A/USB-C | 2 | Un de 20 cm et un de 30 cm, pour un meilleur ajustement |
| Caméra RealSense | 2 | D435i. Facultatives sur le G1 (voir [Interface Unitree G1](#interface-unitree-g1)) |
| Convertisseur DC-DC 12 V | 1 | Alimentation de la Jetson. L'entrée doit accepter la tension de la batterie du robot (par exemple, environ 30 V sur le Go2), la sortie doit être de 12 V et le courant doit suffire pour le matériel |
| Connecteur WAGO | 2 | 2 voies |
| Pigtail Jack Barrel | 1 | 5,5 mm x 2,5 mm, 10 cm |

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_01.jpg" alt="botbrain_assembly_01" width="75%">
</p>

> ℹ️ **Remarque**
>
> Il n'est pas nécessaire de couper les câbles du convertisseur DC-DC à la longueur montrée sur les images ; la longueur d'origine convient aussi.

</details>

<details open>
<summary><b>🔌 Câbles de connexion au robot</b></summary>

Ils relient le BotBrain au Unitree Go2/Go2-W et au G1. La Tita utilise le même pigtail XT-30, mais remplace le câble Ethernet par son propre câble DB25 (voir [Interface Tita](#interface-tita)).

| Câble | Quantité | Recommandé | Minimum | Notes |
|------|:---:|:---:|:---:|-------|
| Câble Ethernet RJ45–RJ45 | 1 | 40 cm | 30 cm | |
| Pigtail XT-30 | 1 | 30 cm | 20 cm | XT-30 mâle soudé à une extrémité ; l'autre dénudée pour le WAGO d'entrée |

<p align="center">
  <img src="../../../hardware/images/connection_cables.jpg" alt="connection_cables" width="75%">
</p>

</details>

> ❗ **Important**
>
> Le fil recommandé pour les pigtails (XT-30 et jack barrel) est du **16 AWG**.

### Étapes d'Assemblage - BotBrain

#### Étape 1 : Imprimez les Pièces du Boîtier

Imprimez le boîtier et les inserts avec les [paramètres d'impression](#paramètres-dimpression) ci-dessus.

#### Étape 2 : Préparez les Pièces du Boîtier

- Retirez tout le matériau de support avec la pince coupante
- Poncez les bords ou aspérités rugueux
- Vérifiez que tous les points de montage sont dégagés

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_02.jpg" alt="botbrain_assembly_02" width="60%"><br>
  <sub>Pièces terminées, prêtes pour l'assemblage</sub>
</p>

> 💡 **Astuce**
>
> Après l'impression, passez plusieurs fois la vis imprimée correspondante dans le filetage de l'insert, pour mieux former le filet. Cela vaut pour tous les inserts filetés, y compris ceux des interfaces.

- Mettez l'insert fileté en place

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_03.jpg" alt="botbrain_assembly_03" width="45%">
</p>

> ❗ **Important**
>
> L'insert a un sens de montage.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_04.jpg" alt="botbrain_assembly_04" width="100%"><br>
      <sub>❌ Incorrect</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_05.jpg" alt="botbrain_assembly_05" width="100%"><br>
      <sub>✅ Correct</sub>
    </td>
  </tr>
</table>

> 💡 **Astuce**
>
> Fixez l'insert au boîtier avec un peu de colle instantanée, ou servez-vous d'un reste de *brim* pour mieux le maintenir.

#### Étape 3 : Installez les Composants Électroniques

Le schéma montre comment l'électronique est câblée, de la batterie du robot jusqu'à la Jetson :

<p align="center">
  <img src="../../../hardware/images/wiring_diagram.png" alt="Comment tout se connecte" width="100%">
</p>

<table align="center">
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_06.jpg" alt="botbrain_assembly_06" width="100%"><br>
      <b>3.1</b> Branchez les connecteurs WAGO sur les bornes d'entrée et de sortie du convertisseur DC-DC 12 V, montez le convertisseur à l'emplacement prévu dans le boîtier inférieur et branchez le pigtail du jack barrel sur le connecteur WAGO de sortie.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_07.jpg" alt="botbrain_assembly_07" width="100%"><br>
      <b>3.2</b> Placez les caméras RealSense dans leurs emplacements de montage, avec les câbles USB déjà branchés.
    </td>
  </tr>
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_08.jpg" alt="botbrain_assembly_08" width="100%"><br>
      <b>3.3</b> Placez la Jetson Orin Nano dans la bonne position.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_09.jpg" alt="botbrain_assembly_09" width="100%"><br>
      <b>3.4</b> Branchez les câbles USB et le câble d'alimentation (jack barrel) sur la Jetson Orin Nano.
    </td>
  </tr>
</table>

**3.5** Faites passer le connecteur WAGO d'entrée par l'orifice inférieur.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_10.jpg" alt="botbrain_assembly_10" width="100%">
</p>

#### Étape 4 : Terminez Selon le Robot

> ⚠️ **Avertissement**
>
> **Go2 / Go2-W :** l'assemblage du BotBrain s'arrête à l'étape précédente. N'allez pas plus loin et continuez à [Interface Unitree Go2 / Go2-W](#interface-unitree-go2--go2-w).

**4.1** *(Tita et G1)* Branchez l'extrémité dénudée du pigtail XT-30 sur le WAGO d'entrée, déjà sorti par l'orifice inférieur.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_11.jpg" alt="botbrain_assembly_11" width="60%">
</p>

> ⚠️ **Avertissement**
>
> **Tita :** l'assemblage du BotBrain s'arrête ici. N'allez pas plus loin et continuez à [Interface Tita](#interface-tita).

**4.2** *(G1)* Faites passer le câble Ethernet par l'orifice inférieur et branchez-le sur la Jetson.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_12.jpg" alt="botbrain_assembly_12" width="60%">
</p>

**4.3** *(G1)* Emboîtez le couvercle sur le BotBrain à l'aide des rebords d'alignement.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_13.jpg" alt="botbrain_assembly_13" width="60%">
</p>

**4.4** *(G1)* Serrez la vis arrière.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_14.jpg" alt="botbrain_assembly_14" width="75%"><br>
  <sub>BotBrain terminé</sub>
</p>

---

## Assemblages d'Interface du Robot

Choisissez le guide d'assemblage de l'interface correspondant à votre plateforme robotique.

---

### Interface Unitree Go2 / Go2-W

Interface de montage pour les quadrupèdes Unitree Go2 et Go2-W. La pièce et la procédure sont les mêmes pour les deux modèles.

#### Nomenclature - Interface Go2

<details open>
<summary><b>🖨️ Pièces imprimées en 3D</b></summary>

| Pièce | Quantité | Fichiers | Notes |
|------|:---:|------|-------|
| Support d'Interface Go2 | 1 | [3MF](../../../hardware/Go2/go2_interface.3mf) · [STL](../../../hardware/Go2/go2_interface.stl) · [STEP](../../../hardware/Go2/go2_interface.step) | Support de montage principal |
| Vis BotBrain/Interface | 2 ou 4 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_screw.stl) · [STEP](../../../hardware/Go2/go2_interface_screw.step) | 2 fixent le BotBrain aux inserts filetés ; les 2 autres sont facultatives et maintiennent les inserts dans l'interface avant son montage sur le robot. 3MF commun avec les inserts |
| Insert fileté BotBrain/Interface | 2 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_insert.stl) · [STEP](../../../hardware/Go2/go2_interface_insert.step) | 3MF commun avec les vis |

</details>

<details open>
<summary><b>🔩 Visserie</b></summary>

| Article | Quantité | Notes |
|------|:---:|-------|
| M3x30 | 2 | Tête Allen (six pans creux) |
| M3x20 | 2 | Tête Allen (six pans creux) |
| Rondelle Élastique M3 | 4 | - |

</details>

> ℹ️ **Remarque**
>
> Câbles de connexion : voir [Câbles de connexion au robot](#nomenclature---botbrain).

#### Étapes d'Assemblage - Interface Go2

##### Étape 1 : Imprimez les pièces nécessaires

Imprimez l'interface et les inserts du Go2 avec les [paramètres d'impression](#paramètres-dimpression).

##### Étape 2 : Préparez les pièces imprimées

- Retirez tout le matériau de support
- Poncez les bords ou aspérités rugueux
- Vérifiez que tous les points de montage sont dégagés

<p align="center">
  <img src="../../../hardware/images/go2_mount_01.png" alt="go2_mount_01" width="60%"><br>
  <sub>Matériel utilisé</sub>
</p>

##### Étape 3 : Montez sur le Robot

**3.1** Dévissez les vis du capot supérieur du robot.

<p align="center">
  <img src="../../../hardware/images/go2_mount_02.jpg" alt="go2_mount_02" width="60%">
</p>

**3.2** Branchez le câble Ethernet et le pigtail XT-30 sur le robot.

<p align="center">
  <img src="../../../hardware/images/go2_mount_03.jpg" alt="go2_mount_03" width="60%">
</p>

**3.3** Mettez les deux inserts filetés en place dans l'interface.

> 💡 **Astuce**
>
> Si vous le souhaitez, maintenez chaque insert avec une vis imprimée : ainsi, ils ne bougent pas pendant le montage de l'interface sur le robot.

**3.4** Placez l'interface sur le dos du robot et serrez les deux vis M3x30 sur la bride avant et les deux M3x20 sur la bride arrière. Faites ensuite passer les câbles par l'ouverture de l'interface.

<p align="center">
  <img src="../../../hardware/images/go2_mount_04.jpg" alt="go2_mount_04" width="45%">
</p>

**3.5** Faites passer les câbles par l'orifice inférieur du BotBrain et emboîtez-le sur l'interface, la caméra avant tournée vers l'avant du robot et les inserts filetés entrant dans le boîtier inférieur. Serrez ensuite une vis imprimée de chaque côté, puis branchez le câble Ethernet sur la Jetson et l'extrémité dénudée du pigtail XT-30 sur le WAGO d'entrée.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_05.jpg" alt="go2_mount_05" width="100%"><br>
      <sub>Côté droit</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_06.jpg" alt="go2_mount_06" width="100%"><br>
      <sub>Côté gauche</sub>
    </td>
  </tr>
</table>

**3.6** Placez le couvercle sur le BotBrain à l'aide des rebords d'alignement et serrez la vis arrière.

<p align="center">
  <img src="../../../hardware/images/go2_mount_07.jpg" alt="go2_mount_07" width="45%">
</p>

---

### Interface Unitree G1

Interface de montage pour le robot humanoïde Unitree G1.

> ℹ️ **Remarque**
>
> Sur le G1, la cartographie et la navigation n'utilisent que le lidar MID360 du robot, et les caméras servent uniquement à la visualisation dans le tableau de bord. Le BotBrain peut donc être assemblé sans les caméras RealSense. Pour la visualisation, utilisez la caméra de la tête du robot : débranchez-la de la Jetson du G1 et branchez-la sur le port USB-C de la Jetson du BotBrain. La configuration se trouve dans [Configuration des Caméras](../README_fr.md#configuration-des-caméras).

#### Nomenclature - Interface G1

<details open>
<summary><b>🖨️ Pièces imprimées en 3D</b></summary>

| Pièce | Quantité | Fichiers | Notes |
|------|:---:|------|-------|
| Support d'Interface G1 | 1 | [3MF](../../../hardware/G1/g1_interface.3mf) · [STL](../../../hardware/G1/g1_interface.stl) · [STEP](../../../hardware/G1/g1_interface.step) | Support de montage principal |
| Vis BotBrain/Interface | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_screw.stl) · [STEP](../../../hardware/G1/g1_interface_screw.step) | Fixent le BotBrain aux inserts filetés. 3MF commun avec les inserts |
| Insert fileté BotBrain/Interface | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_insert.stl) · [STEP](../../../hardware/G1/g1_interface_insert.step) | 3MF commun avec les vis |

</details>

<details open>
<summary><b>🔩 Visserie</b></summary>

| Article | Quantité | Notes |
|------|:---:|-------|
| M6x30 | 4 | Tête Allen (six pans creux) |
| Rondelle Élastique M6 | 4 | - |
| Rondelle Plate M6 | 4 | - |

</details>

> ℹ️ **Remarque**
>
> Câbles de connexion : voir [Câbles de connexion au robot](#nomenclature---botbrain).

#### Étapes d'Assemblage - Interface G1

> 💡 **Astuce**
>
> Le montage est plus facile avec le robot allongé, le dos vers le haut, mais il est aussi possible de le faire avec le robot debout.

##### Étape 1 : Imprimez les pièces nécessaires

Imprimez l'interface et les inserts du G1 avec les [paramètres d'impression](#paramètres-dimpression).

##### Étape 2 : Préparez les pièces imprimées

- Retirez tout le matériau de support
- Poncez les bords ou aspérités rugueux
- Vérifiez que tous les points de montage sont dégagés

<p align="center">
  <img src="../../../hardware/images/g1_mount_01.jpg" alt="g1_mount_01" width="60%"><br>
  <sub>Matériel utilisé</sub>
</p>

##### Étape 3 : Montez sur le Robot

**3.1** Mettez les deux inserts filetés en place dans l'interface.

<p align="center">
  <img src="../../../hardware/images/g1_mount_02.jpg" alt="g1_mount_02" width="60%">
</p>

> 💡 **Astuce**
>
> Fixez chaque insert à l'interface avec une goutte de colle instantanée pour mieux le maintenir.

**3.2** Placez sur chaque vis M6x30 une rondelle élastique, puis une rondelle plate. La rondelle plate est en contact avec l'interface et empêche la rondelle élastique de marquer le plastique.

<p align="center">
  <img src="../../../hardware/images/g1_mount_03.jpg" alt="g1_mount_03" width="60%">
</p>

**3.3** Retirez la protection adhésive des quatre trous de fixation dans le dos du robot.

<p align="center">
  <img src="../../../hardware/images/g1_mount_04.jpg" alt="g1_mount_04" width="45%">
</p>

**3.4** Placez l'interface sur le dos du robot, le côté le plus large vers le haut et la découpe en arc vers le bas, puis serrez les quatre vis M6x30 avec les rondelles.

<p align="center">
  <img src="../../../hardware/images/g1_mount_05.jpg" alt="g1_mount_05" width="45%">
</p>

**3.5** Faites passer les extrémités libres des câbles par l'ouverture de l'interface et par l'ouverture du panneau, puis branchez-les sur le robot : le pigtail XT-30 sur le port 24 V (celui du milieu) et le câble Ethernet sur l'un des deux ports Ethernet. Emboîtez ensuite le BotBrain sur l'interface, la caméra avant tournée vers le haut et les inserts filetés entrant dans le boîtier inférieur, en logeant l'excédent de câble.

<p align="center">
  <img src="../../../hardware/images/g1_mount_06.jpg" alt="g1_mount_06" width="45%">
</p>

> ℹ️ **Remarque**
>
> Si nécessaire, selon la longueur des câbles du convertisseur DC-DC et du pigtail XT-30, le connecteur WAGO peut rester à l'intérieur du BotBrain.

**3.6** Serrez une vis imprimée de chaque côté.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_07.jpg" alt="g1_mount_07" width="100%"><br>
      <sub>Côté droit</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_08.jpg" alt="g1_mount_08" width="100%"><br>
      <sub>Côté gauche</sub>
    </td>
  </tr>
</table>

---

### Interface Tita

Interface de montage pour le robot Direct Drive Tita.

#### Nomenclature - Interface Tita

<details open>
<summary><b>🖨️ Pièces imprimées en 3D</b></summary>

| Pièce | Quantité | Fichiers | Notes |
|------|:---:|------|-------|
| Support d'Interface Tita | 1 | [3MF](../../../hardware/Tita/tita_interface.3mf) · [STL](../../../hardware/Tita/tita_interface.stl) · [STEP](../../../hardware/Tita/tita_interface.step) | Support de montage principal |
| Vis BotBrain/Interface | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_screw.stl) · [STEP](../../../hardware/Tita/tita_interface_screw.step) | Fixent le BotBrain aux inserts filetés. 3MF commun avec les inserts |
| Insert fileté BotBrain/Interface | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_insert.stl) · [STEP](../../../hardware/Tita/tita_interface_insert.step) | 3MF commun avec les vis |

</details>

<details open>
<summary><b>🔩 Visserie</b></summary>

| Article | Quantité | Notes |
|------|:---:|-------|
| M4x35 | 1 | Tête Allen (six pans creux) |
| Rondelle Plate M4 | 1 | - |

</details>

<details open>
<summary><b>🔌 Composants supplémentaires</b></summary>

| Article | Quantité | Notes |
|------|:---:|-------|
| Câble DB25 vers Ethernet/Alimentation | 1 | Fabriqué sur mesure. DB25 d'un côté ; RJ45 et XT-30 femelle de l'autre |
| Pigtail XT-30 | 1 | Le même que pour les autres robots ; voir [Câbles de connexion au robot](#nomenclature---botbrain) |

</details>

> ℹ️ **Remarque**
>
> Le câble d'alimentation et de communication du robot Tita utilise un connecteur DB25 côté Tita. Ce câble peut être fabriqué/soudé en prenant comme référence ce [schéma électrique de la Tita](../../../hardware/Tita/third_party/tita_conn_sch.pdf).

#### Étapes d'Assemblage - Interface Tita

##### Étape 1 : Imprimez les pièces nécessaires

Imprimez l'interface et les inserts de la Tita avec les [paramètres d'impression](#paramètres-dimpression).

##### Étape 2 : Préparez les pièces imprimées

- Retirez tout le matériau de support
- Poncez les bords ou aspérités rugueux
- Vérifiez que tous les points de montage sont dégagés

<p align="center">
  <img src="../../../hardware/images/tita_mount_01.jpg" alt="tita_mount_01" width="60%"><br>
  <sub>Matériel utilisé</sub>
</p>

##### Étape 3 : Montez sur le Robot

**3.1** Mettez les deux inserts filetés en place dans l'interface.

<p align="center">
  <img src="../../../hardware/images/tita_mount_02.jpg" alt="tita_mount_02" width="60%">
</p>

> 💡 **Astuce**
>
> Fixez chaque insert à l'interface avec une goutte de colle instantanée pour mieux le maintenir.

**3.2** Branchez l'extrémité DB25 du câble sur le connecteur de la Tita, devant les rails.

<p align="center">
  <img src="../../../hardware/images/tita_mount_03.jpg" alt="tita_mount_03" width="60%">
</p>

**3.3** Faites glisser l'interface sur les rails de la Tita en entrant par l'arrière, la patte de vis tournée vers l'arrière, jusqu'à ce que le trou de la patte soit aligné avec le dernier trou du rail central (le plus éloigné de l'avant). Pendant le glissement, guidez l'extrémité du câble avec le RJ45 et le XT-30 pour qu'elle passe sous l'interface, fasse le tour derrière les rails, repasse sous l'interface et ressorte par l'ouverture centrale.

<p align="center">
  <img src="../../../hardware/images/tita_mount_04.jpg" alt="tita_mount_04" width="60%">
</p>

**3.4** Serrez la vis M4x35 avec la rondelle plate dans le trou de la patte.

<p align="center">
  <img src="../../../hardware/images/tita_mount_05.jpg" alt="tita_mount_05" width="45%">
</p>

**3.5** Branchez le XT-30 femelle du câble sur le pigtail XT-30 mâle du BotBrain, faites passer le RJ45 par l'orifice inférieur du BotBrain et branchez-le sur la Jetson. Logez ensuite l'excédent de câble sous l'interface et emboîtez le BotBrain sur les inserts filetés, la caméra avant tournée vers l'avant de la Tita.

<p align="center">
  <img src="../../../hardware/images/tita_mount_06.jpg" alt="tita_mount_06" width="60%">
</p>

**3.6** Serrez une vis imprimée de chaque côté.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_07.jpg" alt="tita_mount_07" width="100%"><br>
      <sub>Côté droit</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_08.jpg" alt="tita_mount_08" width="100%"><br>
      <sub>Côté gauche</sub>
    </td>
  </tr>
</table>

**3.7** Placez le couvercle sur le BotBrain à l'aide des rebords d'alignement et serrez la vis arrière.

<p align="center">
  <img src="../../../hardware/images/tita_mount_09.jpg" alt="tita_mount_09" width="45%">
</p>


---

## Licence

> ❗ **Important**
>
> Le matériel (les pièces, ce guide, les photos et les schémas) est distribué sous la **CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S-2.0)**. Voir le [LICENSE](../../../hardware/LICENSE). Le schéma de la Tita dans `hardware/Tita/third_party/` provient d'un tiers et conserve sa propre licence.
>
> Le reste du dépôt (logiciel et documentation) est sous AGPL-3.0 ; voir le [LICENSING.md](../../LICENSING.md).

---

<p align="center">Fait avec 💜 au Brésil</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
