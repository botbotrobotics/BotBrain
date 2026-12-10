<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">Manual de Ensamblaje del Hardware BotBrain</h1>

<p align="center">
  Carcasas imprimibles en 3D y piezas de interfaz para robots del BotBrain.<br>
  Impresión, lista de materiales y ensamblaje paso a paso.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/licencia-CERN--OHL--S--2.0-blue" alt="Licencia CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/impresora-Bambu%20Lab%20H2D-00AE42" alt="Bambu Lab H2D">
  <img src="https://img.shields.io/badge/material-PLA%2B-8A2BE2" alt="PLA+">
  <img src="https://img.shields.io/badge/robots-Go2%20%C2%B7%20Go2--W%20%C2%B7%20G1%20%C2%B7%20Tita-555555" alt="Robots compatibles">
</p>

<p align="center">
  <a href="../../../hardware/README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-green" alt="Español"></a>
</p>

<p align="center">
  <img src="../../../hardware/images/assembly.gif" alt="Ensamblaje del BotBrain" width="600">
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-Video%20completo%20de%20ensamblaje-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Video completo de ensamblaje"></a>
</p>

---

## Elige tu camino

<table align="center">
  <tr>
    <td align="center" width="25%">
      <a href="#ensamblaje-del-botbrain"><b>🧠 BotBrain</b></a><br>
      <sub>Carcasa y electrónica.<br>Empieza aquí.</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interfaz-unitree-go2--go2-w"><b>🐕 Go2 / Go2-W</b></a><br>
      <sub>Interfaz para los cuadrúpedos Unitree</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interfaz-unitree-g1"><b>🤖 G1</b></a><br>
      <sub>Interfaz para el humanoide Unitree</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interfaz-tita"><b>🛞 Tita</b></a><br>
      <sub>Interfaz para el Direct Drive Tita</sub>
    </td>
  </tr>
</table>

### Índice

- [Descripción General](#descripción-general)
- [Requisitos Generales](#requisitos-generales)
- [Configuración de Impresión](#configuración-de-impresión)
- [Ensamblaje del BotBrain](#ensamblaje-del-botbrain)
- [Ensamblajes de Interfaz del Robot](#ensamblajes-de-interfaz-del-robot)
  - [Interfaz Unitree Go2 / Go2-W](#interfaz-unitree-go2--go2-w)
  - [Interfaz Unitree G1](#interfaz-unitree-g1)
  - [Interfaz Tita](#interfaz-tita)
- [Licencia](#licencia)

---

## Descripción General

El hardware del BotBrain consta de dos componentes principales:

| | Componente | Función |
|:---:|---|---|
| 🧠 | **BotBrain** | La carcasa principal que aloja toda la electrónica |
| 🔩 | **Interfaz del Robot** | Un adaptador de montaje específico para tu plataforma de robot |

Primero tendrás que ensamblar el BotBrain y después conectarlo a la interfaz de robot adecuada para tu plataforma.

### Estructura de Directorios

```
hardware/
├── BotBrain/          # Archivos de la carcasa principal
├── G1/                # Interfaz Unitree G1
├── Go2/               # Interfaz Unitree Go2/Go2-W
└── Tita/              # Interfaz Direct Drive Tita
```

### Formatos de Archivo

| Formato | Caso de Uso |
|---------|----------|
| **.3mf** | Proyecto de Bambu Studio, ya con la configuración recomendada. En otros laminadores solo se abre la geometría: usa la [configuración de impresión](#configuración-de-impresión) recomendada |
| **.stl** | Formato universal, funciona con cualquier laminador |
| **.step** | Formato CAD para modificaciones |

---

## Requisitos Generales

### Herramientas Necesarias

| Herramienta | Finalidad |
|------|---------|
| 🖨️ Impresora 3D | Impresión de la carcasa y de las piezas de interfaz |
| 🪛 Destornillador Phillips y llaves Allen | Fijación de componentes |
| ✂️ Pelacables | Preparación de cables |
| 🤏 Pinzas | Manipulación de componentes pequeños |
| 🔧 Alicate de corte | Retiro de soportes |
| 🧽 Lija | Acabado de las piezas |
| 🧴 Pegamento instantáneo (opcional) | Pegado de los insertos roscados |
| 🔥 Cautín y estaño (si vas a hacer los cables) | Soldadura de los pigtails y del cable DB25 de la Tita |

### Precauciones de Seguridad

> 🛑 **Precaución**
>
> Desconecta siempre la energía antes del ensamblaje o desensamblaje.
> Revisa la polaridad antes de conectar la energía.

- Manipula los componentes electrónicos con cuidado para evitar descargas estáticas (usa una pulsera antiestática ESD si tienes una)
- Usa gafas de seguridad al retirar los soportes de las impresiones

---

## Configuración de Impresión

Configuración recomendada en Bambu Studio para todas las piezas de hardware del BotBrain.

> 💡 **Consejo**
>
> **Boquilla recomendada: 0.2 mm**, para mayor detalle y precisión.

<table>
  <tr>
    <th>Capas y paredes</th>
    <th>Soportes</th>
  </tr>
  <tr>
    <td valign="top">

| Parámetro | Valor |
|---|---|
| Layer Height | 0.2 mm |
| Initial Layer Height | 0.2 mm |
| Wall Loops | 4 |
| Sparse Infill Density | 30% |

</td>
    <td valign="top">

| Parámetro | Valor |
|---|---|
| Enable Support | Sí |
| Support Critical Regions Only | Sí |
| Top Z Distance | 0.24 mm |
| Top Interface Layers | 4 |
| Interface Pattern | Grid |
| Support/Object XY Distance | 0.5 mm |
| Z Overrides X/Y | Sí |

</td>
  </tr>
</table>

> ℹ️ **Nota**
>
> **Configuración validada:** estos valores se ajustaron en una Bambu Lab H2D con filamento PLA+ de eSUN.

> ⚠️ **Advertencia**
>
> **¿Usas otra impresora u otro material?** La configuración ideal puede variar según la impresora, el tamaño de la boquilla y el filamento que uses. Otros materiales y configuraciones pueden funcionar, pero solo esta combinación fue validada. Si vas a usar otra, verifica la resistencia térmica y mecánica de las piezas y las tolerancias dimensionales, para asegurar que encajen con el robot y con los componentes.

---

## Ensamblaje del BotBrain

El BotBrain es la carcasa principal que aloja toda la electrónica. Completa este ensamblaje antes de conectar cualquier interfaz de robot.

### Lista de Materiales - BotBrain

<details open>
<summary><b>🖨️ Piezas impresas en 3D</b></summary>

| Pieza | Cantidad | Archivos | Notas |
|------|:---:|------|-------|
| Tapa Superior | 1 | [3MF](../../../hardware/BotBrain/top_lid.3mf) · [STL](../../../hardware/BotBrain/top_lid.stl) · [STEP](../../../hardware/BotBrain/top_lid.step) | Tapa principal |
| Carcasa Inferior | 1 | [3MF](../../../hardware/BotBrain/bottom_case.3mf) · [STL](../../../hardware/BotBrain/bottom_case.stl) · [STEP](../../../hardware/BotBrain/bottom_case.step) | Aloja los componentes |
| Tornillo Trasero | 1 | [3MF](../../../hardware/BotBrain/rear_screw.3mf) · [STL](../../../hardware/BotBrain/rear_screw.stl) · [STEP](../../../hardware/BotBrain/rear_screw.step) | |
| Inserto roscado del tornillo trasero | 1 | [3MF](../../../hardware/BotBrain/rear_screw_insert.3mf) · [STL](../../../hardware/BotBrain/rear_screw_insert.stl) · [STEP](../../../hardware/BotBrain/rear_screw_insert.step) | |

</details>

<details open>
<summary><b>⚡ Electrónica</b></summary>

| Componente | Cantidad | Notas |
|-----------|:---:|-------|
| Jetson Orin Nano Developer Kit | 1 | Kit completo, con la estructura de plástico que sostiene las antenas Wi-Fi |
| Cable USB-A/USB-C | 2 | Uno de 20 cm y uno de 30 cm, para un mejor acomodo |
| Cámara RealSense | 2 | D435i. Opcionales en el G1 (consulta [Interfaz Unitree G1](#interfaz-unitree-g1)) |
| Convertidor DC-DC a 12 V | 1 | Alimentación de la Jetson. La entrada debe aceptar el voltaje de la batería del robot (por ejemplo, unos 30 V en el Go2), la salida tiene que ser de 12 V y la corriente tiene que ser suficiente para el hardware |
| Conector WAGO | 2 | 2 vías |
| Pigtail Jack Barrel | 1 | 5.5 mm x 2.5 mm, 10 cm |

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_01.jpg" alt="botbrain_assembly_01" width="75%">
</p>

> ℹ️ **Nota**
>
> No es necesario cortar los cables del convertidor DC-DC al largo que se muestra en las imágenes; el largo original también sirve.

</details>

<details open>
<summary><b>🔌 Cables de conexión con el robot</b></summary>

Conectan el BotBrain al Unitree Go2/Go2-W y al G1. La Tita usa el mismo pigtail XT-30, pero cambia el cable Ethernet por un cable DB25 propio (consulta [Interfaz Tita](#interfaz-tita)).

| Cable | Cantidad | Recomendado | Mínimo | Notas |
|------|:---:|:---:|:---:|-------|
| Cable Ethernet RJ45–RJ45 | 1 | 40 cm | 30 cm | |
| Pigtail XT-30 | 1 | 30 cm | 20 cm | XT-30 macho soldado en un extremo; el otro, pelado para el WAGO de entrada |

<p align="center">
  <img src="../../../hardware/images/connection_cables.jpg" alt="connection_cables" width="75%">
</p>

</details>

> ❗ **Importante**
>
> El cable recomendado para los pigtails (XT-30 y jack barrel) es de **16 AWG**.

### Pasos de Ensamblaje - BotBrain

#### Paso 1: Imprime las Piezas de la Carcasa

Imprime la carcasa y los insertos usando la [configuración de impresión](#configuración-de-impresión) de arriba.

#### Paso 2: Prepara las Piezas de la Carcasa

- Retira todo el material de soporte con el alicate de corte
- Lija cualquier borde o saliente áspero
- Verifica que todos los puntos de montaje estén libres

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_02.jpg" alt="botbrain_assembly_02" width="60%"><br>
  <sub>Piezas terminadas, listas para el ensamblaje</sub>
</p>

> 💡 **Consejo**
>
> Después de imprimir, pasa el tornillo impreso correspondiente por la rosca del inserto roscado algunas veces, para que la rosca quede mejor formada. Esto aplica a todos los insertos roscados, incluidos los de las interfaces.

- Coloca el inserto roscado en su lugar

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_03.jpg" alt="botbrain_assembly_03" width="45%">
</p>

> ❗ **Importante**
>
> El inserto tiene un lado correcto para colocarlo.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_04.jpg" alt="botbrain_assembly_04" width="100%"><br>
      <sub>❌ Incorrecto</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_05.jpg" alt="botbrain_assembly_05" width="100%"><br>
      <sub>✅ Correcto</sub>
    </td>
  </tr>
</table>

> 💡 **Consejo**
>
> Fija el inserto a la carcasa con un poco de pegamento instantáneo o aprovecha algún resto del *brim* para que quede más firme.

#### Paso 3: Instala los Componentes Electrónicos

El diagrama muestra cómo queda conectada la electrónica, desde la batería del robot hasta la Jetson:

<p align="center">
  <img src="../../../hardware/images/wiring_diagram.png" alt="Cómo se conecta todo" width="100%">
</p>

<table align="center">
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_06.jpg" alt="botbrain_assembly_06" width="100%"><br>
      <b>3.1</b> Conecta los conectores WAGO a los terminales de entrada y salida del convertidor DC-DC de 12 V, monta el convertidor en el lugar indicado de la carcasa inferior y conecta el pigtail del jack barrel al conector WAGO de salida.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_07.jpg" alt="botbrain_assembly_07" width="100%"><br>
      <b>3.2</b> Coloca las cámaras RealSense en sus posiciones de montaje con los cables USB ya conectados.
    </td>
  </tr>
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_08.jpg" alt="botbrain_assembly_08" width="100%"><br>
      <b>3.3</b> Coloca la Jetson Orin Nano en la posición correcta.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_09.jpg" alt="botbrain_assembly_09" width="100%"><br>
      <b>3.4</b> Conecta los cables USB y el cable de alimentación (jack barrel) a la Jetson Orin Nano.
    </td>
  </tr>
</table>

**3.5** Pasa el conector WAGO de entrada por el orificio inferior.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_10.jpg" alt="botbrain_assembly_10" width="100%">
</p>

#### Paso 4: Termina Según el Robot

> ⚠️ **Advertencia**
>
> **Go2 / Go2-W:** el ensamblaje del BotBrain termina en el paso anterior. No sigas adelante y continúa en [Interfaz Unitree Go2 / Go2-W](#interfaz-unitree-go2--go2-w).

**4.1** *(Tita y G1)* Conecta el extremo pelado del pigtail XT-30 al WAGO de entrada, que ya está afuera por el orificio inferior.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_11.jpg" alt="botbrain_assembly_11" width="60%">
</p>

> ⚠️ **Advertencia**
>
> **Tita:** el ensamblaje del BotBrain termina aquí. No sigas adelante y continúa en [Interfaz Tita](#interfaz-tita).

**4.2** *(G1)* Pasa el cable Ethernet por el orificio inferior y conéctalo a la Jetson.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_12.jpg" alt="botbrain_assembly_12" width="60%">
</p>

**4.3** *(G1)* Encaja la tapa sobre el BotBrain usando las pestañas de alineación.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_13.jpg" alt="botbrain_assembly_13" width="60%">
</p>

**4.4** *(G1)* Aprieta el tornillo trasero.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_14.jpg" alt="botbrain_assembly_14" width="75%"><br>
  <sub>BotBrain terminado</sub>
</p>

---

## Ensamblajes de Interfaz del Robot

Elige la guía de ensamblaje de la interfaz para tu plataforma de robot.

---

### Interfaz Unitree Go2 / Go2-W

Interfaz de montaje para los cuadrúpedos Unitree Go2 y Go2-W. La pieza y el procedimiento son los mismos para los dos modelos.

#### Lista de Materiales - Interfaz Go2

<details open>
<summary><b>🖨️ Piezas impresas en 3D</b></summary>

| Pieza | Cantidad | Archivos | Notas |
|------|:---:|------|-------|
| Soporte de Interfaz Go2 | 1 | [3MF](../../../hardware/Go2/go2_interface.3mf) · [STL](../../../hardware/Go2/go2_interface.stl) · [STEP](../../../hardware/Go2/go2_interface.step) | Soporte de montaje principal |
| Tornillo BotBrain/Interfaz | 2 o 4 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_screw.stl) · [STEP](../../../hardware/Go2/go2_interface_screw.step) | 2 fijan el BotBrain a los insertos roscados; los otros 2 son opcionales y sujetan los insertos en la interfaz antes de montarla en el robot. 3MF junto con los insertos |
| Inserto roscado BotBrain/Interfaz | 2 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_insert.stl) · [STEP](../../../hardware/Go2/go2_interface_insert.step) | 3MF junto con los tornillos |

</details>

<details open>
<summary><b>🔩 Tornillería</b></summary>

| Artículo | Cantidad | Notas |
|------|:---:|-------|
| M3x30 | 2 | Cabeza Allen (hexágono interior) |
| M3x20 | 2 | Cabeza Allen (hexágono interior) |
| Arandela de Presión M3 | 4 | - |

</details>

> ℹ️ **Nota**
>
> Cables de conexión: consulta [Cables de conexión con el robot](#lista-de-materiales---botbrain).

#### Pasos de Ensamblaje - Interfaz Go2

##### Paso 1: Imprime las piezas necesarias

Imprime la interfaz y los insertos del Go2 usando la [configuración de impresión](#configuración-de-impresión).

##### Paso 2: Prepara las piezas impresas

- Retira todo el material de soporte
- Lija cualquier borde o saliente áspero
- Verifica que todos los puntos de montaje estén libres

<p align="center">
  <img src="../../../hardware/images/go2_mount_01.png" alt="go2_mount_01" width="60%"><br>
  <sub>Materiales utilizados</sub>
</p>

##### Paso 3: Monta en el Robot

**3.1** Quita los tornillos de la cubierta superior del robot.

<p align="center">
  <img src="../../../hardware/images/go2_mount_02.jpg" alt="go2_mount_02" width="60%">
</p>

**3.2** Conecta el cable Ethernet y el pigtail XT-30 al robot.

<p align="center">
  <img src="../../../hardware/images/go2_mount_03.jpg" alt="go2_mount_03" width="60%">
</p>

**3.3** Coloca los dos insertos roscados en la interfaz.

> 💡 **Consejo**
>
> Si quieres, sujeta cada inserto con un tornillo impreso: así no se salen de su lugar mientras montas la interfaz en el robot.

**3.4** Coloca la interfaz en la espalda del robot y aprieta los dos tornillos M3x30 en la brida delantera y los dos M3x20 en la brida trasera. Después, pasa los cables por la abertura de la interfaz.

<p align="center">
  <img src="../../../hardware/images/go2_mount_04.jpg" alt="go2_mount_04" width="45%">
</p>

**3.5** Pasa los cables por el orificio inferior del BotBrain y encájalo en la interfaz, con la cámara frontal mirando hacia el frente del robot y los insertos roscados entrando en la carcasa inferior. Después, aprieta un tornillo impreso de cada lado y conecta el cable Ethernet a la Jetson y el extremo pelado del pigtail XT-30 al WAGO de entrada.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_05.jpg" alt="go2_mount_05" width="100%"><br>
      <sub>Lado derecho</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_06.jpg" alt="go2_mount_06" width="100%"><br>
      <sub>Lado izquierdo</sub>
    </td>
  </tr>
</table>

**3.6** Coloca la tapa sobre el BotBrain usando las pestañas de alineación y aprieta el tornillo trasero.

<p align="center">
  <img src="../../../hardware/images/go2_mount_07.jpg" alt="go2_mount_07" width="45%">
</p>

---

### Interfaz Unitree G1

Interfaz de montaje para el robot humanoide Unitree G1.

> ℹ️ **Nota**
>
> En el G1, el mapeo y la navegación usan solo el lidar MID360 del robot, y las cámaras sirven únicamente para visualización en el panel web. Por eso, el BotBrain se puede ensamblar sin las cámaras RealSense. Para la visualización, usa la cámara de la cabeza del robot: desconéctala de la Jetson del G1 y conéctala al puerto USB-C de la Jetson del BotBrain. La configuración está en [Configuración de Cámaras](../README_es.md#configuración-de-cámaras).

#### Lista de Materiales - Interfaz G1

<details open>
<summary><b>🖨️ Piezas impresas en 3D</b></summary>

| Pieza | Cantidad | Archivos | Notas |
|------|:---:|------|-------|
| Soporte de Interfaz G1 | 1 | [3MF](../../../hardware/G1/g1_interface.3mf) · [STL](../../../hardware/G1/g1_interface.stl) · [STEP](../../../hardware/G1/g1_interface.step) | Soporte de montaje principal |
| Tornillo BotBrain/Interfaz | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_screw.stl) · [STEP](../../../hardware/G1/g1_interface_screw.step) | Fijan el BotBrain a los insertos roscados. 3MF junto con los insertos |
| Inserto roscado BotBrain/Interfaz | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_insert.stl) · [STEP](../../../hardware/G1/g1_interface_insert.step) | 3MF junto con los tornillos |

</details>

<details open>
<summary><b>🔩 Tornillería</b></summary>

| Artículo | Cantidad | Notas |
|------|:---:|-------|
| M6x30 | 4 | Cabeza Allen (hexágono interior) |
| Arandela de Presión M6 | 4 | - |
| Arandela Plana M6 | 4 | - |

</details>

> ℹ️ **Nota**
>
> Cables de conexión: consulta [Cables de conexión con el robot](#lista-de-materiales---botbrain).

#### Pasos de Ensamblaje - Interfaz G1

> 💡 **Consejo**
>
> Es más fácil montarla con el robot acostado, con la espalda hacia arriba, pero también se puede montar con el robot de pie.

##### Paso 1: Imprime las piezas necesarias

Imprime la interfaz y los insertos del G1 usando la [configuración de impresión](#configuración-de-impresión).

##### Paso 2: Prepara las piezas impresas

- Retira todo el material de soporte
- Lija cualquier borde o saliente áspero
- Verifica que todos los puntos de montaje estén libres

<p align="center">
  <img src="../../../hardware/images/g1_mount_01.jpg" alt="g1_mount_01" width="60%"><br>
  <sub>Materiales utilizados</sub>
</p>

##### Paso 3: Monta en el Robot

**3.1** Coloca los dos insertos roscados en la interfaz.

<p align="center">
  <img src="../../../hardware/images/g1_mount_02.jpg" alt="g1_mount_02" width="60%">
</p>

> 💡 **Consejo**
>
> Fija cada inserto a la interfaz con una gota de pegamento instantáneo para que quede más firme.

**3.2** Coloca en cada tornillo M6x30 una arandela de presión y, después, una arandela plana. La arandela plana queda en contacto con la interfaz y evita que la arandela de presión marque el plástico.

<p align="center">
  <img src="../../../hardware/images/g1_mount_03.jpg" alt="g1_mount_03" width="60%">
</p>

**3.3** Retira la protección adhesiva de los cuatro orificios de montaje en la espalda del robot.

<p align="center">
  <img src="../../../hardware/images/g1_mount_04.jpg" alt="g1_mount_04" width="45%">
</p>

**3.4** Coloca la interfaz en la espalda del robot, con el lado más ancho hacia arriba y el recorte en arco hacia abajo, y aprieta los cuatro tornillos M6x30 con las arandelas.

<p align="center">
  <img src="../../../hardware/images/g1_mount_05.jpg" alt="g1_mount_05" width="45%">
</p>

**3.5** Pasa los extremos libres de los cables por la abertura de la interfaz y por la abertura del panel y conéctalos al robot: el pigtail XT-30 al puerto de 24 V (el del medio) y el cable Ethernet a cualquiera de los dos puertos Ethernet. Después, encaja el BotBrain en la interfaz, con la cámara frontal mirando hacia arriba y los insertos roscados entrando en la carcasa inferior, acomodando el sobrante de los cables.

<p align="center">
  <img src="../../../hardware/images/g1_mount_06.jpg" alt="g1_mount_06" width="45%">
</p>

> ℹ️ **Nota**
>
> Si es necesario, según el largo de los cables del convertidor DC-DC y del pigtail XT-30, el conector WAGO puede quedar dentro del BotBrain.

**3.6** Aprieta un tornillo impreso de cada lado.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_07.jpg" alt="g1_mount_07" width="100%"><br>
      <sub>Lado derecho</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_08.jpg" alt="g1_mount_08" width="100%"><br>
      <sub>Lado izquierdo</sub>
    </td>
  </tr>
</table>

---

### Interfaz Tita

Interfaz de montaje para el robot Direct Drive Tita.

#### Lista de Materiales - Interfaz Tita

<details open>
<summary><b>🖨️ Piezas impresas en 3D</b></summary>

| Pieza | Cantidad | Archivos | Notas |
|------|:---:|------|-------|
| Soporte de Interfaz Tita | 1 | [3MF](../../../hardware/Tita/tita_interface.3mf) · [STL](../../../hardware/Tita/tita_interface.stl) · [STEP](../../../hardware/Tita/tita_interface.step) | Soporte de montaje principal |
| Tornillo BotBrain/Interfaz | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_screw.stl) · [STEP](../../../hardware/Tita/tita_interface_screw.step) | Fijan el BotBrain a los insertos roscados. 3MF junto con los insertos |
| Inserto roscado BotBrain/Interfaz | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_insert.stl) · [STEP](../../../hardware/Tita/tita_interface_insert.step) | 3MF junto con los tornillos |

</details>

<details open>
<summary><b>🔩 Tornillería</b></summary>

| Artículo | Cantidad | Notas |
|------|:---:|-------|
| M4x35 | 1 | Cabeza Allen (hexágono interior) |
| Arandela Plana M4 | 1 | - |

</details>

<details open>
<summary><b>🔌 Componentes adicionales</b></summary>

| Artículo | Cantidad | Notas |
|------|:---:|-------|
| Cable DB25 a Ethernet/Energía | 1 | Hecho a medida. DB25 en un extremo; RJ45 y XT-30 hembra en el otro |
| Pigtail XT-30 | 1 | El mismo de los otros robots; consulta [Cables de conexión con el robot](#lista-de-materiales---botbrain) |

</details>

> ℹ️ **Nota**
>
> El cable de energía y comunicación para el robot Tita usa un conector DB25 del lado de la Tita. Este cable se puede hacer/soldar usando este [esquema eléctrico de la Tita](../../../hardware/Tita/third_party/tita_conn_sch.pdf) como referencia.

#### Pasos de Ensamblaje - Interfaz Tita

##### Paso 1: Imprime las piezas necesarias

Imprime la interfaz y los insertos de la Tita usando la [configuración de impresión](#configuración-de-impresión).

##### Paso 2: Prepara las piezas impresas

- Retira todo el material de soporte
- Lija cualquier borde o saliente áspero
- Verifica que todos los puntos de montaje estén libres

<p align="center">
  <img src="../../../hardware/images/tita_mount_01.jpg" alt="tita_mount_01" width="60%"><br>
  <sub>Materiales utilizados</sub>
</p>

##### Paso 3: Monta en el Robot

**3.1** Coloca los dos insertos roscados en la interfaz.

<p align="center">
  <img src="../../../hardware/images/tita_mount_02.jpg" alt="tita_mount_02" width="60%">
</p>

> 💡 **Consejo**
>
> Fija cada inserto a la interfaz con una gota de pegamento instantáneo para que quede más firme.

**3.2** Conecta el extremo DB25 del cable al conector de la Tita, delante de los rieles.

<p align="center">
  <img src="../../../hardware/images/tita_mount_03.jpg" alt="tita_mount_03" width="60%">
</p>

**3.3** Desliza la interfaz por los rieles de la Tita, entrando por detrás y con la lengüeta del tornillo hacia atrás, hasta que el orificio de la lengüeta quede alineado con el último orificio del riel central (el más alejado del frente). Mientras la deslizas, guía el extremo del cable con el RJ45 y el XT-30 para que pase por debajo de la interfaz, dé la vuelta por detrás de los rieles, vuelva a pasar por debajo de ella y salga por la abertura central.

<p align="center">
  <img src="../../../hardware/images/tita_mount_04.jpg" alt="tita_mount_04" width="60%">
</p>

**3.4** Aprieta el tornillo M4x35 con la arandela plana en el orificio de la lengüeta.

<p align="center">
  <img src="../../../hardware/images/tita_mount_05.jpg" alt="tita_mount_05" width="45%">
</p>

**3.5** Conecta el XT-30 hembra del cable al pigtail XT-30 macho del BotBrain, pasa el RJ45 por el orificio inferior del BotBrain y conéctalo a la Jetson. Después, acomoda el exceso de cable debajo de la interfaz y encaja el BotBrain en los insertos roscados, con la cámara frontal mirando hacia el frente de la Tita.

<p align="center">
  <img src="../../../hardware/images/tita_mount_06.jpg" alt="tita_mount_06" width="60%">
</p>

**3.6** Aprieta un tornillo impreso de cada lado.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_07.jpg" alt="tita_mount_07" width="100%"><br>
      <sub>Lado derecho</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_08.jpg" alt="tita_mount_08" width="100%"><br>
      <sub>Lado izquierdo</sub>
    </td>
  </tr>
</table>

**3.7** Coloca la tapa sobre el BotBrain usando las pestañas de alineación y aprieta el tornillo trasero.

<p align="center">
  <img src="../../../hardware/images/tita_mount_09.jpg" alt="tita_mount_09" width="45%">
</p>


---

## Licencia

> ❗ **Importante**
>
> El hardware (las piezas, esta guía, las fotos y los diagramas) está licenciado bajo la **CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S-2.0)**. Consulta el [LICENSE](../../../hardware/LICENSE). El esquema de la Tita en `hardware/Tita/third_party/` es de terceros y mantiene su propia licencia.
>
> El resto del repositorio (software y documentación) está bajo AGPL-3.0; consulta el [LICENSING.md](../../LICENSING.md).

---

<p align="center">Hecho con 💜 en Brasil</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
