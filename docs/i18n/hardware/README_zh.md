<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">BotBrain 硬件组装手册</h1>

<p align="center">
  适用于 BotBrain 所支持机器人的 3D 可打印外壳和接口件。<br>
  打印、物料清单和分步组装。
</p>

<p align="center">
  <img src="https://img.shields.io/badge/%E8%AE%B8%E5%8F%AF%E8%AF%81-CERN--OHL--S--2.0-blue" alt="许可证 CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/%E6%89%93%E5%8D%B0%E6%9C%BA-Bambu%20Lab%20H2D-00AE42" alt="Bambu Lab H2D">
  <img src="https://img.shields.io/badge/%E6%9D%90%E6%96%99-PLA%2B-8A2BE2" alt="PLA+">
  <img src="https://img.shields.io/badge/%E6%9C%BA%E5%99%A8%E4%BA%BA-Go2%20%C2%B7%20Go2--W%20%C2%B7%20G1%20%C2%B7%20Tita-555555" alt="支持的机器人">
</p>

<p align="center">
  <a href="../../../hardware/README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-green" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

<p align="center">
  <img src="../../../hardware/images/assembly.gif" alt="BotBrain 组装" width="600">
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-%E5%AE%8C%E6%95%B4%E7%BB%84%E8%A3%85%E8%A7%86%E9%A2%91-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="完整组装视频"></a>
</p>

---

## 选择您的路线

<table align="center">
  <tr>
    <td align="center" width="25%">
      <a href="#botbrain-组装"><b>🧠 BotBrain</b></a><br>
      <sub>外壳和电子元件。<br>从这里开始。</sub>
    </td>
    <td align="center" width="25%">
      <a href="#unitree-go2--go2-w-接口件"><b>🐕 Go2 / Go2-W</b></a><br>
      <sub>Unitree 四足机器人的接口件</sub>
    </td>
    <td align="center" width="25%">
      <a href="#unitree-g1-接口件"><b>🤖 G1</b></a><br>
      <sub>Unitree 人形机器人的接口件</sub>
    </td>
    <td align="center" width="25%">
      <a href="#tita-接口件"><b>🛞 Tita</b></a><br>
      <sub>Direct Drive Tita 的接口件</sub>
    </td>
  </tr>
</table>

### 目录

- [概述](#概述)
- [一般要求](#一般要求)
- [打印设置](#打印设置)
- [BotBrain 组装](#botbrain-组装)
- [机器人接口件组装](#机器人接口件组装)
  - [Unitree Go2 / Go2-W 接口件](#unitree-go2--go2-w-接口件)
  - [Unitree G1 接口件](#unitree-g1-接口件)
  - [Tita 接口件](#tita-接口件)
- [许可证](#许可证)

---

## 概述

BotBrain 硬件由两个主要部分组成：

| | 部分 | 作用 |
|:---:|---|---|
| 🧠 | **BotBrain** | 容纳全部电子元件的主外壳 |
| 🔩 | **机器人接口件** | 针对您的机器人平台的专用安装适配件 |

您需要先组装 BotBrain，然后再将它安装到与您的平台相对应的机器人接口件上。

### 目录结构

```
hardware/
├── BotBrain/          # 主外壳文件
├── G1/                # Unitree G1 接口件
├── Go2/               # Unitree Go2/Go2-W 接口件
└── Tita/              # Direct Drive Tita 接口件
```

### 文件格式

| 格式 | 用途 |
|---------|----------|
| **.3mf** | Bambu Studio 项目文件，已包含推荐设置。在其他切片软件中只会打开几何模型：请使用推荐的[打印设置](#打印设置) |
| **.stl** | 通用格式，适用于任何切片软件 |
| **.step** | 用于修改的 CAD 格式 |

---

## 一般要求

### 所需工具

| 工具 | 用途 |
|------|---------|
| 🖨️ 3D 打印机 | 打印外壳和接口件 |
| 🪛 十字螺丝刀和内六角扳手 | 固定组件 |
| ✂️ 剥线钳 | 处理线缆 |
| 🤏 镊子 | 夹取小型元件 |
| 🔧 斜口钳 | 去除支撑 |
| 🧽 砂纸 | 打磨零件 |
| 🧴 瞬干胶（可选） | 粘接螺纹嵌件 |
| 🔥 电烙铁和焊锡（如需自制线缆） | 焊接尾线和 Tita 的 DB25 线缆 |

### 安全注意事项

> 🛑 **当心**
>
> 组装或拆卸前务必断开电源。
> 通电前检查极性。

- 小心拿取电子元件，避免静电放电（如有条件，请佩戴防静电 ESD 手环）
- 去除打印件的支撑时请佩戴护目镜

---

## 打印设置

Bambu Studio 中适用于所有 BotBrain 硬件零件的推荐设置。

> 💡 **提示**
>
> **推荐喷嘴：0.2 mm**，可获得更多细节和更高精度。

<table>
  <tr>
    <th>层与墙</th>
    <th>支撑</th>
  </tr>
  <tr>
    <td valign="top">

| 参数 | 值 |
|---|---|
| Layer Height | 0.2 mm |
| Initial Layer Height | 0.2 mm |
| Wall Loops | 4 |
| Sparse Infill Density | 30% |

</td>
    <td valign="top">

| 参数 | 值 |
|---|---|
| Enable Support | 是 |
| Support Critical Regions Only | 是 |
| Top Z Distance | 0.24 mm |
| Top Interface Layers | 4 |
| Interface Pattern | Grid |
| Support/Object XY Distance | 0.5 mm |
| Z Overrides X/Y | 是 |

</td>
  </tr>
</table>

> ℹ️ **说明**
>
> **已验证的配置**：这些参数是在 Bambu Lab H2D 上使用 eSUN PLA+ 耗材调校的。

> ⚠️ **警告**
>
> **使用其他打印机或其他材料？** 理想设置可能因打印机、喷嘴尺寸和所用耗材而异。其他材料和设置也可能可行，但只有这一组合经过验证。如果使用其他组合，请检查零件的耐热性、机械强度和尺寸公差，以确保零件与机器人及各组件正确配合。

---

## BotBrain 组装

BotBrain 是容纳全部电子元件的主外壳。请先完成这部分组装，再安装任何机器人接口件。

### 物料清单 - BotBrain

<details open>
<summary><b>🖨️ 3D 打印零件</b></summary>

| 零件 | 数量 | 文件 | 备注 |
|------|:---:|------|-------|
| 上盖 | 1 | [3MF](../../../hardware/BotBrain/top_lid.3mf) · [STL](../../../hardware/BotBrain/top_lid.stl) · [STEP](../../../hardware/BotBrain/top_lid.step) | 主盖 |
| 下壳 | 1 | [3MF](../../../hardware/BotBrain/bottom_case.3mf) · [STL](../../../hardware/BotBrain/bottom_case.stl) · [STEP](../../../hardware/BotBrain/bottom_case.step) | 容纳各组件 |
| 后螺丝 | 1 | [3MF](../../../hardware/BotBrain/rear_screw.3mf) · [STL](../../../hardware/BotBrain/rear_screw.stl) · [STEP](../../../hardware/BotBrain/rear_screw.step) | |
| 后螺丝螺纹嵌件 | 1 | [3MF](../../../hardware/BotBrain/rear_screw_insert.3mf) · [STL](../../../hardware/BotBrain/rear_screw_insert.stl) · [STEP](../../../hardware/BotBrain/rear_screw_insert.step) | |

</details>

<details open>
<summary><b>⚡ 电子元件</b></summary>

| 组件 | 数量 | 备注 |
|-----------|:---:|-------|
| Jetson Orin Nano Developer Kit | 1 | 完整套件，包括固定 Wi-Fi 天线的塑料支架 |
| USB-A/USB-C 线缆 | 2 | 一根 20 cm，一根 30 cm，便于安装 |
| RealSense 摄像头 | 2 | D435i。在 G1 上为可选（参见 [Unitree G1 接口件](#unitree-g1-接口件)） |
| 12 V DC-DC 转换器 | 1 | 为 Jetson 供电。输入端必须能承受机器人电池电压（例如 Go2 约为 30 V），输出必须为 12 V，电流必须足以满足硬件需求 |
| WAGO 接线端子 | 2 | 2 位 |
| DC 圆头尾线 | 1 | 5.5 mm x 2.5 mm，10 cm |

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_01.jpg" alt="botbrain_assembly_01" width="75%">
</p>

> ℹ️ **说明**
>
> DC-DC 转换器的线缆不必剪到图中所示的长度，保留原长度同样适用。

</details>

<details open>
<summary><b>🔌 机器人连接线缆</b></summary>

用于将 BotBrain 连接到 Unitree Go2/Go2-W 和 G1。Tita 使用同一根 XT-30 尾线，但用其专用的 DB25 线缆代替以太网线（参见 [Tita 接口件](#tita-接口件)）。

| 线缆 | 数量 | 推荐长度 | 最短长度 | 备注 |
|------|:---:|:---:|:---:|-------|
| RJ45–RJ45 以太网线 | 1 | 40 cm | 30 cm | |
| XT-30 尾线 | 1 | 30 cm | 20 cm | 一端焊接 XT-30 公头；另一端剥线，接入输入端 WAGO |

<p align="center">
  <img src="../../../hardware/images/connection_cables.jpg" alt="connection_cables" width="75%">
</p>

</details>

> ❗ **重要**
>
> 尾线（XT-30 和 DC 圆头）推荐使用 **16 AWG** 导线。

### 组装步骤 - BotBrain

#### 步骤 1：打印外壳零件

使用上方的[打印设置](#打印设置)打印外壳和螺纹嵌件。

#### 步骤 2：准备外壳零件

- 用斜口钳去除所有支撑材料
- 打磨所有粗糙的边缘或凸起
- 检查所有安装点是否畅通无阻

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_02.jpg" alt="botbrain_assembly_02" width="60%"><br>
  <sub>处理完毕、可以组装的零件</sub>
</p>

> 💡 **提示**
>
> 打印完成后，用对应的打印螺丝在螺纹嵌件的螺纹中来回拧几次，让螺纹更加成形。所有螺纹嵌件都适用，包括接口件上的嵌件。

- 将螺纹嵌件装入相应位置

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_03.jpg" alt="botbrain_assembly_03" width="45%">
</p>

> ❗ **重要**
>
> 嵌件有正确的安装方向。

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_04.jpg" alt="botbrain_assembly_04" width="100%"><br>
      <sub>❌ 错误</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_05.jpg" alt="botbrain_assembly_05" width="100%"><br>
      <sub>✅ 正确</sub>
    </td>
  </tr>
</table>

> 💡 **提示**
>
> 用少量瞬干胶将嵌件固定在外壳上，或利用残留的 *brim*（裙边）使其更牢固。

#### 步骤 3：安装电子元件

下图展示了从机器人电池到 Jetson 的电子元件接线方式：

<p align="center">
  <img src="../../../hardware/images/wiring_diagram.png" alt="各部分如何连接" width="100%">
</p>

<table align="center">
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_06.jpg" alt="botbrain_assembly_06" width="100%"><br>
      <b>3.1</b> 将 WAGO 接线端子连接到 12 V DC-DC 转换器的输入和输出端，把转换器安装到下壳的指定位置，再将 DC 圆头尾线接到输出端 WAGO 接线端子上。
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_07.jpg" alt="botbrain_assembly_07" width="100%"><br>
      <b>3.2</b> 将已预先接好 USB 线缆的 RealSense 摄像头放到各自的安装位置。
    </td>
  </tr>
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_08.jpg" alt="botbrain_assembly_08" width="100%"><br>
      <b>3.3</b> 将 Jetson Orin Nano 放到正确的位置。
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_09.jpg" alt="botbrain_assembly_09" width="100%"><br>
      <b>3.4</b> 将 USB 线缆和电源线（DC 圆头）接到 Jetson Orin Nano 上。
    </td>
  </tr>
</table>

**3.5** 将输入端 WAGO 接线端子从底部开孔穿出。

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_10.jpg" alt="botbrain_assembly_10" width="100%">
</p>

#### 步骤 4：根据机器人完成组装

> ⚠️ **警告**
>
> **Go2 / Go2-W**：BotBrain 的组装到上一步即完成。请勿继续，直接转到 [Unitree Go2 / Go2-W 接口件](#unitree-go2--go2-w-接口件)。

**4.1** *（Tita 和 G1）* 将 XT-30 尾线的剥线端接到已从底部开孔穿出的输入端 WAGO 上。

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_11.jpg" alt="botbrain_assembly_11" width="60%">
</p>

> ⚠️ **警告**
>
> **Tita**：BotBrain 的组装到此完成。请勿继续，直接转到 [Tita 接口件](#tita-接口件)。

**4.2** *（G1）* 将以太网线穿过底部开孔，并接到 Jetson 上。

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_12.jpg" alt="botbrain_assembly_12" width="60%">
</p>

**4.3** *（G1）* 借助对位凸缘将上盖扣合到 BotBrain 上。

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_13.jpg" alt="botbrain_assembly_13" width="60%">
</p>

**4.4** *（G1）* 拧紧后螺丝。

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_14.jpg" alt="botbrain_assembly_14" width="75%"><br>
  <sub>组装完成的 BotBrain</sub>
</p>

---

## 机器人接口件组装

请选择与您的机器人平台对应的接口件组装指南。

---

### Unitree Go2 / Go2-W 接口件

用于 Unitree Go2 和 Go2-W 四足机器人的安装接口件。两种型号使用相同的零件和步骤。

#### 物料清单 - Go2 接口件

<details open>
<summary><b>🖨️ 3D 打印零件</b></summary>

| 零件 | 数量 | 文件 | 备注 |
|------|:---:|------|-------|
| Go2 接口支架 | 1 | [3MF](../../../hardware/Go2/go2_interface.3mf) · [STL](../../../hardware/Go2/go2_interface.stl) · [STEP](../../../hardware/Go2/go2_interface.step) | 主安装支架 |
| BotBrain/接口件螺丝 | 2 或 4 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_screw.stl) · [STEP](../../../hardware/Go2/go2_interface_screw.step) | 2 颗将 BotBrain 固定在螺纹嵌件上；另外 2 颗为可选，用于在接口件装到机器人之前把嵌件固定在接口件上。3MF 与嵌件共用 |
| BotBrain/接口件螺纹嵌件 | 2 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_insert.stl) · [STEP](../../../hardware/Go2/go2_interface_insert.step) | 3MF 与螺丝共用 |

</details>

<details open>
<summary><b>🔩 螺丝</b></summary>

| 项目 | 数量 | 备注 |
|------|:---:|-------|
| M3x30 | 2 | 内六角头 |
| M3x20 | 2 | 内六角头 |
| M3 弹簧垫圈 | 4 | - |

</details>

> ℹ️ **说明**
>
> 连接线缆：参见[机器人连接线缆](#物料清单---botbrain)。

#### 组装步骤 - Go2 接口件

##### 步骤 1：打印所需零件

使用[打印设置](#打印设置)打印 Go2 接口件和螺纹嵌件。

##### 步骤 2：准备打印件

- 去除所有支撑材料
- 打磨所有粗糙的边缘或凸起
- 检查所有安装点是否畅通无阻

<p align="center">
  <img src="../../../hardware/images/go2_mount_01.png" alt="go2_mount_01" width="60%"><br>
  <sub>所用材料</sub>
</p>

##### 步骤 3：安装到机器人上

**3.1** 拧下机器人顶盖上的螺丝。

<p align="center">
  <img src="../../../hardware/images/go2_mount_02.jpg" alt="go2_mount_02" width="60%">
</p>

**3.2** 将以太网线和 XT-30 尾线接到机器人上。

<p align="center">
  <img src="../../../hardware/images/go2_mount_03.jpg" alt="go2_mount_03" width="60%">
</p>

**3.3** 将两个螺纹嵌件装入接口件。

> 💡 **提示**
>
> 如有需要，可以用一颗打印螺丝固定每个嵌件，这样在把接口件装到机器人上时，嵌件不会移位。

**3.4** 将接口件放到机器人背部，在前凸缘拧紧两颗 M3x30 螺丝，在后凸缘拧紧两颗 M3x20 螺丝。然后将线缆穿过接口件的开口。

<p align="center">
  <img src="../../../hardware/images/go2_mount_04.jpg" alt="go2_mount_04" width="45%">
</p>

**3.5** 将线缆穿过 BotBrain 的底部开孔，再把 BotBrain 装到接口件上，前置摄像头朝向机器人前方，螺纹嵌件插入下壳。然后在两侧各拧紧一颗打印螺丝，将以太网线接到 Jetson 上，并将 XT-30 尾线的剥线端接到输入端 WAGO 上。

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_05.jpg" alt="go2_mount_05" width="100%"><br>
      <sub>右侧</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_06.jpg" alt="go2_mount_06" width="100%"><br>
      <sub>左侧</sub>
    </td>
  </tr>
</table>

**3.6** 借助对位凸缘将上盖盖到 BotBrain 上，并拧紧后螺丝。

<p align="center">
  <img src="../../../hardware/images/go2_mount_07.jpg" alt="go2_mount_07" width="45%">
</p>

---

### Unitree G1 接口件

用于 Unitree G1 人形机器人的安装接口件。

> ℹ️ **说明**
>
> 在 G1 上，建图和导航只使用机器人自带的 MID360 激光雷达，摄像头仅用于在仪表板中查看画面。因此，BotBrain 可以不装 RealSense 摄像头。如需查看画面，请使用机器人头部的摄像头：把它从 G1 的 Jetson 上拔下，接到 BotBrain Jetson 的 USB-C 接口。配置方法见[摄像头配置](../README_zh.md#摄像头配置)。

#### 物料清单 - G1 接口件

<details open>
<summary><b>🖨️ 3D 打印零件</b></summary>

| 零件 | 数量 | 文件 | 备注 |
|------|:---:|------|-------|
| G1 接口支架 | 1 | [3MF](../../../hardware/G1/g1_interface.3mf) · [STL](../../../hardware/G1/g1_interface.stl) · [STEP](../../../hardware/G1/g1_interface.step) | 主安装支架 |
| BotBrain/接口件螺丝 | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_screw.stl) · [STEP](../../../hardware/G1/g1_interface_screw.step) | 将 BotBrain 固定在螺纹嵌件上。3MF 与嵌件共用 |
| BotBrain/接口件螺纹嵌件 | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_insert.stl) · [STEP](../../../hardware/G1/g1_interface_insert.step) | 3MF 与螺丝共用 |

</details>

<details open>
<summary><b>🔩 螺丝</b></summary>

| 项目 | 数量 | 备注 |
|------|:---:|-------|
| M6x30 | 4 | 内六角头 |
| M6 弹簧垫圈 | 4 | - |
| M6 平垫圈 | 4 | - |

</details>

> ℹ️ **说明**
>
> 连接线缆：参见[机器人连接线缆](#物料清单---botbrain)。

#### 组装步骤 - G1 接口件

> 💡 **提示**
>
> 让机器人背部朝上平躺时更容易安装，但机器人站立时也可以安装。

##### 步骤 1：打印所需零件

使用[打印设置](#打印设置)打印 G1 接口件和螺纹嵌件。

##### 步骤 2：准备打印件

- 去除所有支撑材料
- 打磨所有粗糙的边缘或凸起
- 检查所有安装点是否畅通无阻

<p align="center">
  <img src="../../../hardware/images/g1_mount_01.jpg" alt="g1_mount_01" width="60%"><br>
  <sub>所用材料</sub>
</p>

##### 步骤 3：安装到机器人上

**3.1** 将两个螺纹嵌件装入接口件。

<p align="center">
  <img src="../../../hardware/images/g1_mount_02.jpg" alt="g1_mount_02" width="60%">
</p>

> 💡 **提示**
>
> 用一滴瞬干胶将每个嵌件固定在接口件上，使其更牢固。

**3.2** 在每颗 M6x30 螺丝上先套一个弹簧垫圈，再套一个平垫圈。平垫圈与接口件接触，可防止弹簧垫圈在塑料上压出痕迹。

<p align="center">
  <img src="../../../hardware/images/g1_mount_03.jpg" alt="g1_mount_03" width="60%">
</p>

**3.3** 撕下机器人背部四个安装孔上的保护贴。

<p align="center">
  <img src="../../../hardware/images/g1_mount_04.jpg" alt="g1_mount_04" width="45%">
</p>

**3.4** 将接口件放到机器人背部，较宽的一侧朝上，弧形缺口朝下，然后用垫圈拧紧四颗 M6x30 螺丝。

<p align="center">
  <img src="../../../hardware/images/g1_mount_05.jpg" alt="g1_mount_05" width="45%">
</p>

**3.5** 将线缆的自由端穿过接口件的开口和面板的开口，接到机器人上：XT-30 尾线接 24 V 接口（中间那个），以太网线接两个以太网口中的任意一个。然后将 BotBrain 装到接口件上，前置摄像头朝上，螺纹嵌件插入下壳，并收好多余的线缆。

<p align="center">
  <img src="../../../hardware/images/g1_mount_06.jpg" alt="g1_mount_06" width="45%">
</p>

> ℹ️ **说明**
>
> 如有需要，视 DC-DC 转换器线缆和 XT-30 尾线的长度而定，WAGO 接线端子可以放在 BotBrain 内部。

**3.6** 在两侧各拧紧一颗打印螺丝。

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_07.jpg" alt="g1_mount_07" width="100%"><br>
      <sub>右侧</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_08.jpg" alt="g1_mount_08" width="100%"><br>
      <sub>左侧</sub>
    </td>
  </tr>
</table>

---

### Tita 接口件

用于 Direct Drive Tita 机器人的安装接口件。

#### 物料清单 - Tita 接口件

<details open>
<summary><b>🖨️ 3D 打印零件</b></summary>

| 零件 | 数量 | 文件 | 备注 |
|------|:---:|------|-------|
| Tita 接口支架 | 1 | [3MF](../../../hardware/Tita/tita_interface.3mf) · [STL](../../../hardware/Tita/tita_interface.stl) · [STEP](../../../hardware/Tita/tita_interface.step) | 主安装支架 |
| BotBrain/接口件螺丝 | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_screw.stl) · [STEP](../../../hardware/Tita/tita_interface_screw.step) | 将 BotBrain 固定在螺纹嵌件上。3MF 与嵌件共用 |
| BotBrain/接口件螺纹嵌件 | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_insert.stl) · [STEP](../../../hardware/Tita/tita_interface_insert.step) | 3MF 与螺丝共用 |

</details>

<details open>
<summary><b>🔩 螺丝</b></summary>

| 项目 | 数量 | 备注 |
|------|:---:|-------|
| M4x35 | 1 | 内六角头 |
| M4 平垫圈 | 1 | - |

</details>

<details open>
<summary><b>🔌 其他组件</b></summary>

| 项目 | 数量 | 备注 |
|------|:---:|-------|
| DB25 转以太网/电源线缆 | 1 | 定制。一端为 DB25；另一端为 RJ45 和 XT-30 母头 |
| XT-30 尾线 | 1 | 与其他机器人使用的相同；参见[机器人连接线缆](#物料清单---botbrain) |

</details>

> ℹ️ **说明**
>
> Tita 机器人的电源和通信线缆在 Tita 一侧使用 DB25 接头。可以参考这份 [Tita 电气原理图](../../../hardware/Tita/third_party/tita_conn_sch.pdf)制作/焊接这根线缆。

#### 组装步骤 - Tita 接口件

##### 步骤 1：打印所需零件

使用[打印设置](#打印设置)打印 Tita 接口件和螺纹嵌件。

##### 步骤 2：准备打印件

- 去除所有支撑材料
- 打磨所有粗糙的边缘或凸起
- 检查所有安装点是否畅通无阻

<p align="center">
  <img src="../../../hardware/images/tita_mount_01.jpg" alt="tita_mount_01" width="60%"><br>
  <sub>所用材料</sub>
</p>

##### 步骤 3：安装到机器人上

**3.1** 将两个螺纹嵌件装入接口件。

<p align="center">
  <img src="../../../hardware/images/tita_mount_02.jpg" alt="tita_mount_02" width="60%">
</p>

> 💡 **提示**
>
> 用一滴瞬干胶将每个嵌件固定在接口件上，使其更牢固。

**3.2** 将线缆的 DB25 端接到 Tita 位于导轨前方的接口上。

<p align="center">
  <img src="../../../hardware/images/tita_mount_03.jpg" alt="tita_mount_03" width="60%">
</p>

**3.3** 从后方将接口件沿 Tita 的导轨滑入，螺丝耳片朝后，直到耳片上的孔与中间导轨的最后一个孔（离前方最远的那个）对齐。滑动时，引导带有 RJ45 和 XT-30 的线缆末端从接口件下方穿过，绕到导轨后方，再次从接口件下方穿过，最后从中央开口穿出。

<p align="center">
  <img src="../../../hardware/images/tita_mount_04.jpg" alt="tita_mount_04" width="60%">
</p>

**3.4** 将 M4x35 螺丝连同平垫圈拧入耳片上的孔中并拧紧。

<p align="center">
  <img src="../../../hardware/images/tita_mount_05.jpg" alt="tita_mount_05" width="45%">
</p>

**3.5** 将线缆的 XT-30 母头接到 BotBrain 的 XT-30 公头尾线上，把 RJ45 穿过 BotBrain 的底部开孔并接到 Jetson 上。然后将多余的线缆收到接口件下方，再把 BotBrain 装到螺纹嵌件上，前置摄像头朝向 Tita 的前方。

<p align="center">
  <img src="../../../hardware/images/tita_mount_06.jpg" alt="tita_mount_06" width="60%">
</p>

**3.6** 在两侧各拧紧一颗打印螺丝。

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_07.jpg" alt="tita_mount_07" width="100%"><br>
      <sub>右侧</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_08.jpg" alt="tita_mount_08" width="100%"><br>
      <sub>左侧</sub>
    </td>
  </tr>
</table>

**3.7** 借助对位凸缘将上盖盖到 BotBrain 上，并拧紧后螺丝。

<p align="center">
  <img src="../../../hardware/images/tita_mount_09.jpg" alt="tita_mount_09" width="45%">
</p>


---

## 许可证

> ❗ **重要**
>
> 硬件（零件、本指南、照片和图表）采用 **CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S-2.0)** 许可。参见 [LICENSE](../../../hardware/LICENSE)。`hardware/Tita/third_party/` 中的 Tita 原理图来自第三方，沿用其自身的许可证。
>
> 仓库的其余部分（软件和文档）采用 AGPL-3.0 许可；参见 [LICENSING.md](../../LICENSING.md)。

---

<p align="center">在巴西用 💜 制作</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
