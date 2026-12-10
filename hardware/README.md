<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">BotBrain Hardware Assembly Manual</h1>

<p align="center">
  3D-printable cases and interface parts for BotBrain robots.<br>
  Printing, bill of materials and step-by-step assembly.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/license-CERN--OHL--S--2.0-blue" alt="License CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/printer-Bambu%20Lab%20H2D-00AE42" alt="Bambu Lab H2D">
  <img src="https://img.shields.io/badge/material-PLA%2B-8A2BE2" alt="PLA+">
  <img src="https://img.shields.io/badge/robots-Go2%20%C2%B7%20Go2--W%20%C2%B7%20G1%20%C2%B7%20Tita-555555" alt="Supported robots">
</p>

<p align="center">
  <a href="README.md"><img src="https://img.shields.io/badge/🇺🇸_English-green" alt="English"></a>
  <a href="../docs/i18n/hardware/README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="../docs/i18n/hardware/README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="../docs/i18n/hardware/README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="../docs/i18n/hardware/README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

<p align="center">
  <img src="images/assembly.gif" alt="BotBrain assembly" width="600">
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-Full%20assembly%20video-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Full assembly video"></a>
</p>

---

## Choose your path

<table align="center">
  <tr>
    <td align="center" width="25%">
      <a href="#botbrain-assembly"><b>🧠 BotBrain</b></a><br>
      <sub>Case and electronics.<br>Start here.</sub>
    </td>
    <td align="center" width="25%">
      <a href="#unitree-go2--go2-w-interface"><b>🐕 Go2 / Go2-W</b></a><br>
      <sub>Interface for the Unitree quadrupeds</sub>
    </td>
    <td align="center" width="25%">
      <a href="#unitree-g1-interface"><b>🤖 G1</b></a><br>
      <sub>Interface for the Unitree humanoid</sub>
    </td>
    <td align="center" width="25%">
      <a href="#tita-interface"><b>🛞 Tita</b></a><br>
      <sub>Interface for the Direct Drive Tita</sub>
    </td>
  </tr>
</table>

### Contents

- [Overview](#overview)
- [General Requirements](#general-requirements)
- [Print Settings](#print-settings)
- [BotBrain Assembly](#botbrain-assembly)
- [Robot Interface Assemblies](#robot-interface-assemblies)
  - [Unitree Go2 / Go2-W Interface](#unitree-go2--go2-w-interface)
  - [Unitree G1 Interface](#unitree-g1-interface)
  - [Tita Interface](#tita-interface)
- [License](#license)

---

## Overview

The BotBrain hardware consists of two main components:

| | Component | Role |
|:---:|---|---|
| 🧠 | **BotBrain** | The main case that houses all the electronics |
| 🔩 | **Robot Interface** | A mounting adapter specific to your robot platform |

You will need to assemble the BotBrain first and then attach it to the right robot interface for your platform.

### Directory Structure

```
hardware/
├── BotBrain/          # Main case files
├── G1/                # Unitree G1 interface
├── Go2/               # Unitree Go2/Go2-W interface
└── Tita/              # Direct Drive Tita interface
```

### File Formats

| Format | Use Case |
|---------|----------|
| **.3mf** | Bambu Studio project, with the recommended settings already applied. Other slicers open only the geometry: use the recommended [print settings](#print-settings) |
| **.stl** | Universal format, works with any slicer |
| **.step** | CAD format for modifications |

---

## General Requirements

### Required Tools

| Tool | Purpose |
|------|---------|
| 🖨️ 3D printer | Printing the case and interface parts |
| 🪛 Phillips screwdriver and Allen keys | Fastening components |
| ✂️ Wire stripper | Preparing cables |
| 🤏 Tweezers | Handling small components |
| 🔧 Flush cutters | Removing supports |
| 🧽 Sandpaper | Finishing the parts |
| 🧴 Super glue (optional) | Gluing the threaded inserts |
| 🔥 Soldering iron and solder (if you make the cables) | Soldering the pigtails and the Tita's DB25 cable |

### Safety Precautions

> 🛑 **Caution**
>
> Always disconnect power before assembly or disassembly.
> Check the polarity before powering on.

- Handle the electronic components with care to avoid static discharge (use an ESD wrist strap if available)
- Wear safety glasses when removing supports from the prints

---

## Print Settings

Recommended Bambu Studio settings for all BotBrain hardware parts.

> 💡 **Tip**
>
> **Recommended nozzle: 0.2 mm**, for more detail and precision.

<table>
  <tr>
    <th>Layers and walls</th>
    <th>Supports</th>
  </tr>
  <tr>
    <td valign="top">

| Parameter | Value |
|---|---|
| Layer Height | 0.2 mm |
| Initial Layer Height | 0.2 mm |
| Wall Loops | 4 |
| Sparse Infill Density | 30% |

</td>
    <td valign="top">

| Parameter | Value |
|---|---|
| Enable Support | Yes |
| Support Critical Regions Only | Yes |
| Top Z Distance | 0.24 mm |
| Top Interface Layers | 4 |
| Interface Pattern | Grid |
| Support/Object XY Distance | 0.5 mm |
| Z Overrides X/Y | Yes |

</td>
  </tr>
</table>

> ℹ️ **Note**
>
> **Validated setup:** these values were tuned on a Bambu Lab H2D with eSUN PLA+ filament.

> ⚠️ **Warning**
>
> **Using another printer or material?** The ideal settings may vary with the printer, nozzle size and filament used. Other materials and settings may work, but only this combination has been validated. If you use a different one, check the parts' thermal and mechanical strength and their dimensional tolerances, to make sure they fit the robot and the components.

---

## BotBrain Assembly

The BotBrain is the main case that houses all the electronics. Complete this assembly before attaching any robot interface.

### Bill of Materials - BotBrain

<details open>
<summary><b>🖨️ 3D-printed parts</b></summary>

| Part | Quantity | Files | Notes |
|------|:---:|------|-------|
| Top Lid | 1 | [3MF](BotBrain/top_lid.3mf) · [STL](BotBrain/top_lid.stl) · [STEP](BotBrain/top_lid.step) | Main lid |
| Bottom Case | 1 | [3MF](BotBrain/bottom_case.3mf) · [STL](BotBrain/bottom_case.stl) · [STEP](BotBrain/bottom_case.step) | Houses the components |
| Rear Screw | 1 | [3MF](BotBrain/rear_screw.3mf) · [STL](BotBrain/rear_screw.stl) · [STEP](BotBrain/rear_screw.step) | |
| Rear screw threaded insert | 1 | [3MF](BotBrain/rear_screw_insert.3mf) · [STL](BotBrain/rear_screw_insert.stl) · [STEP](BotBrain/rear_screw_insert.step) | |

</details>

<details open>
<summary><b>⚡ Electronics</b></summary>

| Component | Quantity | Notes |
|-----------|:---:|-------|
| Jetson Orin Nano Developer Kit | 1 | Complete kit, with the plastic frame that holds the Wi-Fi antennas |
| USB-A/USB-C cable | 2 | One 20 cm and one 30 cm, for a better fit |
| RealSense camera | 2 | D435i. Optional on the G1 (see [Unitree G1 Interface](#unitree-g1-interface)) |
| 12 V DC-DC converter | 1 | Powers the Jetson. The input must accept the robot's battery voltage (for example, about 30 V on the Go2), the output must be 12 V and the current must be enough for the hardware |
| WAGO connector | 2 | 2-way |
| Barrel jack pigtail | 1 | 5.5 mm x 2.5 mm, 10 cm |

<p align="center">
  <img src="images/botbrain_assembly_01.jpg" alt="botbrain_assembly_01" width="75%">
</p>

> ℹ️ **Note**
>
> The DC-DC converter's cables do not need to be cut to the length shown in the images; the original length works too.

</details>

<details open>
<summary><b>🔌 Robot connection cables</b></summary>

They connect the BotBrain to the Unitree Go2/Go2-W and to the G1. The Tita uses the same XT-30 pigtail, but swaps the Ethernet cable for its own DB25 cable (see [Tita Interface](#tita-interface)).

| Cable | Quantity | Recommended | Minimum | Notes |
|------|:---:|:---:|:---:|-------|
| RJ45–RJ45 Ethernet cable | 1 | 40 cm | 30 cm | |
| XT-30 pigtail | 1 | 30 cm | 20 cm | Male XT-30 soldered to one end; the other end stripped for the input WAGO |

<p align="center">
  <img src="images/connection_cables.jpg" alt="connection_cables" width="75%">
</p>

</details>

> ❗ **Important**
>
> The recommended wire for the pigtails (XT-30 and barrel jack) is **16 AWG**.

### Assembly Steps - BotBrain

#### Step 1: Print the Case Parts

Print the case and the threaded inserts using the [print settings](#print-settings) above.

#### Step 2: Prepare the Case Parts

- Remove all support material with flush cutters
- Sand any rough edges or bumps
- Check that all mounting points are clear

<p align="center">
  <img src="images/botbrain_assembly_02.jpg" alt="botbrain_assembly_02" width="60%"><br>
  <sub>Finished parts, ready for assembly</sub>
</p>

> 💡 **Tip**
>
> After printing, run the matching printed screw through the threaded insert a few times to form the thread better. This applies to every threaded insert, including the interfaces' ones.

- Fit the threaded insert in its place

<p align="center">
  <img src="images/botbrain_assembly_03.jpg" alt="botbrain_assembly_03" width="45%">
</p>

> ❗ **Important**
>
> The insert has to go in the right way round.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="images/botbrain_assembly_04.jpg" alt="botbrain_assembly_04" width="100%"><br>
      <sub>❌ Incorrect</sub>
    </td>
    <td align="center" width="50%">
      <img src="images/botbrain_assembly_05.jpg" alt="botbrain_assembly_05" width="100%"><br>
      <sub>✅ Correct</sub>
    </td>
  </tr>
</table>

> 💡 **Tip**
>
> Secure the insert to the case with a little super glue, or use some leftover *brim* to hold it more firmly.

#### Step 3: Install the Electronics

The diagram shows how the electronics are wired, from the robot's battery to the Jetson:

<p align="center">
  <img src="images/wiring_diagram.png" alt="How everything connects" width="100%">
</p>

<table align="center">
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="images/botbrain_assembly_06.jpg" alt="botbrain_assembly_06" width="100%"><br>
      <b>3.1</b> Connect the WAGO connectors to the input and output terminals of the 12 V DC-DC converter, mount the converter in its designated spot in the bottom case and connect the barrel jack pigtail to the output WAGO connector.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="images/botbrain_assembly_07.jpg" alt="botbrain_assembly_07" width="100%"><br>
      <b>3.2</b> Place the RealSense cameras in their mounting positions with the USB cables already connected.
    </td>
  </tr>
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="images/botbrain_assembly_08.jpg" alt="botbrain_assembly_08" width="100%"><br>
      <b>3.3</b> Place the Jetson Orin Nano in its correct position.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="images/botbrain_assembly_09.jpg" alt="botbrain_assembly_09" width="100%"><br>
      <b>3.4</b> Connect the USB cables and the power cable (barrel jack) to the Jetson Orin Nano.
    </td>
  </tr>
</table>

**3.5** Pass the input WAGO connector through the bottom hole.

<p align="center">
  <img src="images/botbrain_assembly_10.jpg" alt="botbrain_assembly_10" width="100%">
</p>

#### Step 4: Finish for Your Robot

> ⚠️ **Warning**
>
> **Go2 / Go2-W:** the BotBrain assembly ends at the previous step. Do not go any further; continue at [Unitree Go2 / Go2-W Interface](#unitree-go2--go2-w-interface).

**4.1** *(Tita and G1)* Connect the stripped end of the XT-30 pigtail to the input WAGO, which is already outside through the bottom hole.

<p align="center">
  <img src="images/botbrain_assembly_11.jpg" alt="botbrain_assembly_11" width="60%">
</p>

> ⚠️ **Warning**
>
> **Tita:** the BotBrain assembly ends here. Do not go any further; continue at [Tita Interface](#tita-interface).

**4.2** *(G1)* Pass the Ethernet cable through the bottom hole and connect it to the Jetson.

<p align="center">
  <img src="images/botbrain_assembly_12.jpg" alt="botbrain_assembly_12" width="60%">
</p>

**4.3** *(G1)* Fit the lid onto the BotBrain using the alignment flanges.

<p align="center">
  <img src="images/botbrain_assembly_13.jpg" alt="botbrain_assembly_13" width="60%">
</p>

**4.4** *(G1)* Tighten the rear screw.

<p align="center">
  <img src="images/botbrain_assembly_14.jpg" alt="botbrain_assembly_14" width="75%"><br>
  <sub>Finished BotBrain</sub>
</p>

---

## Robot Interface Assemblies

Choose the interface assembly guide for your specific robot platform.

---

### Unitree Go2 / Go2-W Interface

Mounting interface for the Unitree Go2 and Go2-W quadrupeds. The part and the procedure are the same for both models.

#### Bill of Materials - Go2 Interface

<details open>
<summary><b>🖨️ 3D-printed parts</b></summary>

| Part | Quantity | Files | Notes |
|------|:---:|------|-------|
| Go2 Interface Bracket | 1 | [3MF](Go2/go2_interface.3mf) · [STL](Go2/go2_interface.stl) · [STEP](Go2/go2_interface.step) | Main mounting bracket |
| BotBrain/Interface screw | 2 or 4 | [3MF](Go2/go2_interface_screw_and_inserts.3mf) · [STL](Go2/go2_interface_screw.stl) · [STEP](Go2/go2_interface_screw.step) | 2 fasten the BotBrain to the threaded inserts; the other 2 are optional and hold the inserts in the interface before it is mounted on the robot. 3MF shared with the inserts |
| BotBrain/Interface threaded insert | 2 | [3MF](Go2/go2_interface_screw_and_inserts.3mf) · [STL](Go2/go2_interface_insert.stl) · [STEP](Go2/go2_interface_insert.step) | 3MF shared with the screws |

</details>

<details open>
<summary><b>🔩 Fasteners</b></summary>

| Item | Quantity | Notes |
|------|:---:|-------|
| M3x30 | 2 | Allen head (hex socket) |
| M3x20 | 2 | Allen head (hex socket) |
| M3 lock washer | 4 | - |

</details>

> ℹ️ **Note**
>
> Connection cables: see [Robot connection cables](#bill-of-materials---botbrain).

#### Assembly Steps - Go2 Interface

##### Step 1: Print the required parts

Print the Go2 interface and threaded inserts using the [print settings](#print-settings).

##### Step 2: Prepare the printed parts

- Remove all support material
- Sand any rough edges or bumps
- Check that all mounting points are clear

<p align="center">
  <img src="images/go2_mount_01.png" alt="go2_mount_01" width="60%"><br>
  <sub>Materials used</sub>
</p>

##### Step 3: Mount on the Robot

**3.1** Remove the screws from the robot's top cover.

<p align="center">
  <img src="images/go2_mount_02.jpg" alt="go2_mount_02" width="60%">
</p>

**3.2** Connect the Ethernet cable and the XT-30 pigtail to the robot.

<p align="center">
  <img src="images/go2_mount_03.jpg" alt="go2_mount_03" width="60%">
</p>

**3.3** Fit the two threaded inserts into the interface.

> 💡 **Tip**
>
> If you like, hold each insert with a printed screw: that way they stay in place while the interface is mounted on the robot.

**3.4** Place the interface on the robot's back and tighten the two M3x30 screws in the front flange and the two M3x20 in the rear flange. Then pass the cables through the interface opening.

<p align="center">
  <img src="images/go2_mount_04.jpg" alt="go2_mount_04" width="45%">
</p>

**3.5** Pass the cables through the BotBrain's bottom hole and fit it onto the interface, with the front camera facing the front of the robot and the threaded inserts going into the bottom case. Then tighten one printed screw on each side and connect the Ethernet cable to the Jetson and the stripped end of the XT-30 pigtail to the input WAGO.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="images/go2_mount_05.jpg" alt="go2_mount_05" width="100%"><br>
      <sub>Right side</sub>
    </td>
    <td align="center" width="50%">
      <img src="images/go2_mount_06.jpg" alt="go2_mount_06" width="100%"><br>
      <sub>Left side</sub>
    </td>
  </tr>
</table>

**3.6** Place the lid on the BotBrain using the alignment flanges and tighten the rear screw.

<p align="center">
  <img src="images/go2_mount_07.jpg" alt="go2_mount_07" width="45%">
</p>

---

### Unitree G1 Interface

Mounting interface for the Unitree G1 humanoid robot.

> ℹ️ **Note**
>
> On the G1, mapping and navigation use only the robot's MID360 lidar, and the cameras are only for viewing in the dashboard. That is why the BotBrain can be assembled without the RealSense cameras. For viewing, use the robot's head camera: unplug it from the G1's Jetson and plug it into the USB-C port of the BotBrain Jetson. The setup is described in [Camera Configuration](../README.md#camera-configuration).

#### Bill of Materials - G1 Interface

<details open>
<summary><b>🖨️ 3D-printed parts</b></summary>

| Part | Quantity | Files | Notes |
|------|:---:|------|-------|
| G1 Interface Bracket | 1 | [3MF](G1/g1_interface.3mf) · [STL](G1/g1_interface.stl) · [STEP](G1/g1_interface.step) | Main mounting bracket |
| BotBrain/Interface screw | 2 | [3MF](G1/g1_interface_screw_and_inserts.3mf) · [STL](G1/g1_interface_screw.stl) · [STEP](G1/g1_interface_screw.step) | Fasten the BotBrain to the threaded inserts. 3MF shared with the inserts |
| BotBrain/Interface threaded insert | 2 | [3MF](G1/g1_interface_screw_and_inserts.3mf) · [STL](G1/g1_interface_insert.stl) · [STEP](G1/g1_interface_insert.step) | 3MF shared with the screws |

</details>

<details open>
<summary><b>🔩 Fasteners</b></summary>

| Item | Quantity | Notes |
|------|:---:|-------|
| M6x30 | 4 | Allen head (hex socket) |
| M6 lock washer | 4 | - |
| M6 flat washer | 4 | - |

</details>

> ℹ️ **Note**
>
> Connection cables: see [Robot connection cables](#bill-of-materials---botbrain).

#### Assembly Steps - G1 Interface

> 💡 **Tip**
>
> It is easier to mount with the robot lying down, back facing up, but it can also be done with the robot standing.

##### Step 1: Print the required parts

Print the G1 interface and threaded inserts using the [print settings](#print-settings).

##### Step 2: Prepare the printed parts

- Remove all support material
- Sand any rough edges or bumps
- Check that all mounting points are clear

<p align="center">
  <img src="images/g1_mount_01.jpg" alt="g1_mount_01" width="60%"><br>
  <sub>Materials used</sub>
</p>

##### Step 3: Mount on the Robot

**3.1** Fit the two threaded inserts into the interface.

<p align="center">
  <img src="images/g1_mount_02.jpg" alt="g1_mount_02" width="60%">
</p>

> 💡 **Tip**
>
> Secure each insert to the interface with a drop of super glue to hold it more firmly.

**3.2** Put a lock washer on each M6x30 screw, followed by a flat washer. The flat washer sits against the interface and keeps the lock washer from marking the plastic.

<p align="center">
  <img src="images/g1_mount_03.jpg" alt="g1_mount_03" width="60%">
</p>

**3.3** Remove the adhesive cover from the four mounting holes on the robot's back.

<p align="center">
  <img src="images/g1_mount_04.jpg" alt="g1_mount_04" width="45%">
</p>

**3.4** Place the interface on the robot's back, with the wider side up and the arched cutout down, and tighten the four M6x30 screws with their washers.

<p align="center">
  <img src="images/g1_mount_05.jpg" alt="g1_mount_05" width="45%">
</p>

**3.5** Pass the free ends of the cables through the interface opening and the panel opening and connect them to the robot: the XT-30 pigtail to the 24 V port (the middle one) and the Ethernet cable to either of the two Ethernet ports. Then fit the BotBrain onto the interface, with the front camera facing up and the threaded inserts going into the bottom case, tucking away the excess cable.

<p align="center">
  <img src="images/g1_mount_06.jpg" alt="g1_mount_06" width="45%">
</p>

> ℹ️ **Note**
>
> If needed, depending on the length of the DC-DC converter's cables and of the XT-30 pigtail, the WAGO connector can stay inside the BotBrain.

**3.6** Tighten one printed screw on each side.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="images/g1_mount_07.jpg" alt="g1_mount_07" width="100%"><br>
      <sub>Right side</sub>
    </td>
    <td align="center" width="50%">
      <img src="images/g1_mount_08.jpg" alt="g1_mount_08" width="100%"><br>
      <sub>Left side</sub>
    </td>
  </tr>
</table>

---

### Tita Interface

Mounting interface for the Direct Drive Tita robot.

#### Bill of Materials - Tita Interface

<details open>
<summary><b>🖨️ 3D-printed parts</b></summary>

| Part | Quantity | Files | Notes |
|------|:---:|------|-------|
| Tita Interface Bracket | 1 | [3MF](Tita/tita_interface.3mf) · [STL](Tita/tita_interface.stl) · [STEP](Tita/tita_interface.step) | Main mounting bracket |
| BotBrain/Interface screw | 2 | [3MF](Tita/tita_interface_screw_and_inserts.3mf) · [STL](Tita/tita_interface_screw.stl) · [STEP](Tita/tita_interface_screw.step) | Fasten the BotBrain to the threaded inserts. 3MF shared with the inserts |
| BotBrain/Interface threaded insert | 2 | [3MF](Tita/tita_interface_screw_and_inserts.3mf) · [STL](Tita/tita_interface_insert.stl) · [STEP](Tita/tita_interface_insert.step) | 3MF shared with the screws |

</details>

<details open>
<summary><b>🔩 Fasteners</b></summary>

| Item | Quantity | Notes |
|------|:---:|-------|
| M4x35 | 1 | Allen head (hex socket) |
| M4 flat washer | 1 | - |

</details>

<details open>
<summary><b>🔌 Additional components</b></summary>

| Item | Quantity | Notes |
|------|:---:|-------|
| DB25 to Ethernet/Power cable | 1 | Custom-made. DB25 on one end; RJ45 and female XT-30 on the other |
| XT-30 pigtail | 1 | The same one the other robots use; see [Robot connection cables](#bill-of-materials---botbrain) |

</details>

> ℹ️ **Note**
>
> The power and communication cable for the Tita robot uses a DB25 connector on the Tita side. This cable can be made/soldered using this [Tita wiring schematic](Tita/third_party/tita_conn_sch.pdf) as a reference.

#### Assembly Steps - Tita Interface

##### Step 1: Print the required parts

Print the Tita interface and threaded inserts using the [print settings](#print-settings).

##### Step 2: Prepare the printed parts

- Remove all support material
- Sand any rough edges or bumps
- Check that all mounting points are clear

<p align="center">
  <img src="images/tita_mount_01.jpg" alt="tita_mount_01" width="60%"><br>
  <sub>Materials used</sub>
</p>

##### Step 3: Mount on the Robot

**3.1** Fit the two threaded inserts into the interface.

<p align="center">
  <img src="images/tita_mount_02.jpg" alt="tita_mount_02" width="60%">
</p>

> 💡 **Tip**
>
> Secure each insert to the interface with a drop of super glue to hold it more firmly.

**3.2** Connect the DB25 end of the cable to the Tita's connector, in front of the rails.

<p align="center">
  <img src="images/tita_mount_03.jpg" alt="tita_mount_03" width="60%">
</p>

**3.3** Slide the interface onto the Tita's rails from the back, with the screw tab facing backward, until the tab's hole lines up with the last hole of the middle rail (the one farthest from the front). As you slide it, guide the cable end with the RJ45 and the XT-30 so that it passes under the interface, loops around behind the rails, passes under the interface again and comes out through the central opening.

<p align="center">
  <img src="images/tita_mount_04.jpg" alt="tita_mount_04" width="60%">
</p>

**3.4** Tighten the M4x35 screw with the flat washer in the tab's hole.

<p align="center">
  <img src="images/tita_mount_05.jpg" alt="tita_mount_05" width="45%">
</p>

**3.5** Connect the cable's female XT-30 to the BotBrain's male XT-30 pigtail, pass the RJ45 through the BotBrain's bottom hole and connect it to the Jetson. Then tuck the excess cable under the interface and fit the BotBrain onto the threaded inserts, with the front camera facing the front of the Tita.

<p align="center">
  <img src="images/tita_mount_06.jpg" alt="tita_mount_06" width="60%">
</p>

**3.6** Tighten one printed screw on each side.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="images/tita_mount_07.jpg" alt="tita_mount_07" width="100%"><br>
      <sub>Right side</sub>
    </td>
    <td align="center" width="50%">
      <img src="images/tita_mount_08.jpg" alt="tita_mount_08" width="100%"><br>
      <sub>Left side</sub>
    </td>
  </tr>
</table>

**3.7** Place the lid on the BotBrain using the alignment flanges and tighten the rear screw.

<p align="center">
  <img src="images/tita_mount_09.jpg" alt="tita_mount_09" width="45%">
</p>


---

## License

> ❗ **Important**
>
> The hardware (the parts, this guide, the photos and the diagrams) is licensed under the **CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S-2.0)**. See the [LICENSE](LICENSE). The Tita schematic in `hardware/Tita/third_party/` is third-party and keeps its own license.
>
> The rest of the repository (software and documentation) is under AGPL-3.0; see [LICENSING.md](../docs/LICENSING.md).

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../docs/images/brand/icon.png" width="110">
</p>
