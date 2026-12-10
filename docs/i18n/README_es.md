<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  Un Cerebro, cualquier Robot.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Next.js-15-black?logo=next.js" alt="Next.js 15">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Jetson-76B900?logo=nvidia" alt="Jetson">
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Sitio_Web-000?logo=vercel&logoColor=white" alt="Sitio Web"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/-Discord-5865F2?logo=discord&logoColor=white" alt="Discord"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<p align="center">
  <a href="../../README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-green" alt="Español"></a>
</p>

# BotBrain Open Source (BBOSS) <img src="../images/brand/bot_eyes.png" alt="🤖" width="50" style="vertical-align: middle;">

BotBrain es un cerebro de código abierto para robots: software y hardware modulares que, montados sobre una NVIDIA Jetson, permiten teleoperar, mapear, navegar de forma autónoma, detectar objetos con YOLO y monitorear robots ROS 2 con patas o ruedas, todo desde un panel web. Todo se ejecuta en el propio robot, sin depender de la nube, y la carcasa y los soportes imprimibles en 3D te permiten instalar BotBrain en tu robot sin complicaciones.

- **Robots soportados:** Unitree Go2 y Go2-W, Unitree G1 y DirectDrive Tita, o cualquier robot ROS 2 Humble con un [paquete propio](../../botbrain_ws/README.md#creating-a-custom-robot-package)
- **Hardware de referencia:** NVIDIA Jetson Orin Nano con JetPack 6.2 (también compatible con Orin AGX) y dos cámaras Intel RealSense D435i



<h2 align="center">✨ Características Destacadas</h2>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/dashboard_fleet.gif" alt="Panel y Control de Flota" width="400"><br>
      <h3>Panel y Control de Flota</h3>
      <p>Panel con el estado de la flota, estadísticas de uso y accesos directos a las otras secciones; en Flota, conecta, cambia y registra robots</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/cockpit.gif" alt="CockPit" width="400"><br>
      <h3>CockPit</h3>
      <p>Página de control lista para usar con cámaras frontal y trasera (2D, profundidad y 3D), modelo 3D, mapa y navegación, además de controles rápidos</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/my_ui.gif" alt="Mi Interfaz" width="400"><br>
      <h3>Mi Interfaz</h3>
      <p>Arma tu propio panel con widgets de cámara, mapa, modelo 3D, joystick, botones y datos del robot, arrastrándolos y redimensionándolos a tu gusto</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/waypoints.gif" alt="Waypoints" width="400"><br>
      <h3>Waypoints</h3>
      <p>Crea rutas haciendo clic en el mapa para que el robot las recorra de forma autónoma, además de guardar lugares y rutas dibujadas</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/botbrain.gif" alt="Monitor BotBrain" width="400"><br>
      <h3>Monitor BotBrain</h3>
      <p>Supervisa el Jetson: CPU/GPU/RAM, temperatura, energía y almacenamiento, los nodos de la máquina de estados con diagnósticos y la conexión Wi-Fi</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/settings.gif" alt="Configuración" width="400"><br>
      <h3>Configuración</h3>
      <p>Elige el idioma, el color del tema y el perfil de velocidad, y configura la IA y el mapeo del mando</p>
    </td>
  </tr>
</table>

<p align="center">
  <img src="../../hardware/images/assembly.gif" alt="Ensamblaje de BotBrain" width="600"><br>
  <h3 align="center">Hardware de Código Abierto</h3>
  <p>Rápido de imprimir en 3D, fácil de ensamblar y diseñado para encajar en cualquier robot.
  Pon tu robot a funcionar con BotBrain en menos de 30 minutos.</p>
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-Gu%C3%ADa%20de%20ensamblaje%20del%20hardware-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Mira la guía de ensamblaje del hardware de BotBrain"></a>
</p>


## Lista Completa de Características

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Soporte Multi-Robot</h3>
      <ul>
        <li><b>Unitree Go2 &amp; Go2-W</b> - Robots cuadrúpedos con interfaz de hardware y control completos</li>
        <li><b>Unitree G1</b> - Humanoide con control de locomoción y transiciones FSM</li>
        <li><b>DirectDrive Tita</b> - Bípedo con ruedas y control completo</li>
        <li><b>Robots personalizados</b> - Framework extensible para agregar cualquier plataforma compatible con ROS2</li>
        <li><b>Con patas y ruedas</b> - La arquitectura soporta ambos tipos de locomoción</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/hardware.png" alt="" width="56"></p>
      <h3 align="center">Hardware y Sensores</h3>
      <ul>
        <li><b>Carcasa imprimible en 3D</b> - Diseño de encaje con adaptadores de montaje específicos para cada robot (Go2, G1 y Direct drive Tita)</li>
        <li><b>Intel RealSense D435i</b> - Soporte de doble cámara para visualización y SLAM/Navegación</li>
        <li><b>IMU y odometría</b> - Estimación de pose en tiempo real de todas las plataformas soportadas</li>
        <li><b>Monitoreo de batería</b> - Carga, voltaje, corriente y alerta de batería baja</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">IA y Percepción</h3>
      <ul>
        <li><b>Detección de objetos YOLO26</b> - Más de 80 clases, optimizado con TensorRT, seguimiento en tiempo real en BotBrain</li>
        <li><b>Historial de detecciones</b> - Página con las detecciones de YOLO y las imágenes de cada una</li>
        <li><b>Agente de chat con IA</b> - Conversa con el robot en lenguaje natural; el agente consulta y comanda el robot usando tu clave de Anthropic, OpenAI o Gemini</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Navegación Autónoma</h3>
      <ul>
        <li><b>RTABMap SLAM</b> - Mapeo visual con una o dos cámaras RealSense D435i, o por LiDAR Livox MID360 en el G1</li>
        <li><b>Integración Nav2</b> - Planificación de trayectorias, evasión de obstáculos dinámicos, comportamientos de recuperación</li>
        <li><b>Planificación de misiones</b> - Crea y ejecuta patrullas autónomas con múltiples waypoints</li>
        <li><b>Navegación por clic</b> - Define destinos directamente en la interfaz del mapa</li>
        <li><b>Gestión de mapas</b> - Mapea, retoma un mapeo, guarda, carga, define el mapa por defecto y la posición inicial, y evalúa la calidad del mapa</li>
        <li><b>Edición de mapas</b> - Limpia un mapa en el navegador y escríbelo de vuelta en el robot, con un respaldo de un nivel para revertir</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">Orquestación del Sistema</h3>
      <ul>
        <li><b>Gestión del ciclo de vida</b> - Inicio/apagado coordinado de nodos con ordenamiento de dependencias</li>
        <li><b>Máquina de estados</b> - Estados del sistema con encendido/apagado automático</li>
        <li><b>Control de velocidad por prioridad</b> - Arbitraje de comandos por prioridad (gamepad &gt; joystick virtual &gt; navegación)</li>
        <li><b>Interruptor de seguridad</b> - Bloqueo de seguridad por software para todos los comandos de movimiento</li>
        <li><b>Parada de emergencia</b> - Secuencia completa de e-stop</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/controls.png" alt="" width="56"></p>
      <h3 align="center">Interfaces de Control</h3>
      <ul>
        <li><b>CockPit</b> - Página de control preconfigurada con cámaras, modelo 3D, mapa y acciones rápidas</li>
        <li><b>Mi Interfaz</b> - Panel personalizable con arrastrar y soltar y widgets redimensionables</li>
        <li><b>Joysticks virtuales</b> - Control de doble stick táctil/ratón con ajuste de velocidad</li>
        <li><b>Soporte de gamepad</b> - Cualquier gamepad compatible con el navegador, con mapeo de botones y acciones personalizable</li>
        <li><b>Control por teclado</b> - Controles WASD</li>
        <li><b>Perfiles de velocidad</b> - Múltiples preajustes de velocidad para diferentes modos operacionales (Principiante, Normal y modo Insano)</li>
        <li><b>Acciones del robot</b> - Levantarse/acostarse, sentarse, gestos, bloquear/desbloquear, luces, transiciones de modo</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/camera.png" alt="" width="56"></p>
      <h3 align="center">Cámara y Video</h3>
      <ul>
        <li><b>Streaming multi-cámara</b> - Descubrimiento dinámico para topics de cámara frontal, trasera y personalizados</li>
        <li><b>Grabación en el navegador</b> - Graba video de las cámaras y guárdalo en tu carpeta de descargas</li>
        <li><b>Visualización 3D</b> - Modelo del robot basado en URDF con superposición de escaneo láser y ruta de navegación</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">Monitoreo del Sistema</h3>
      <ul>
        <li><b>Estadísticas Jetson</b> - Modelo de la placa, versión de JetPack, modo de energía, tiempo de actividad</li>
        <li><b>Monitoreo de CPU/GPU</b> - Uso por núcleo, frecuencia, memoria, limitación térmica</li>
        <li><b>Seguimiento de energía</b> - Potencia actual y promedio por riel</li>
        <li><b>Temperaturas y ventiladores</b> - Temperaturas de CPU/GPU/SOC con estado del ventilador</li>
        <li><b>Almacenamiento y memoria</b> - Alertas de uso de disco, monitoreo de RAM/swap</li>
        <li><b>Reinicio del sistema</b> - Reinicia BotBrain desde la página de salud</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/network.png" alt="" width="56"></p>
      <h3 align="center">Red y Flota</h3>
      <ul>
        <li><b>Panel de control Wi-Fi</b> - Escaneo de redes, cambio y monitoreo de señal</li>
        <li><b>Modos de conexión</b> - Wi-Fi, 4G y hotspot, con medición de latencia</li>
        <li><b>Flota</b> - Registra varios robots, ve cuáles están en línea y alterna entre ellos</li>
        <li><b>Diagnósticos</b> - Salud de los nodos, registros de error/advertencia, visualización de la máquina de estados</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/customization.png" alt="" width="56"></p>
      <h3 align="center">Personalización y UX</h3>
      <ul>
        <li><b>Temas claro/oscuro</b> - Colores de acento personalizados, preferencias persistentes</li>
        <li><b>Diseños responsivos</b> - Móvil, tablet y escritorio con soporte táctil</li>
        <li><b>Perfil de usuario</b> - Color del tema y perfil de velocidad, guardados en Supabase</li>
        <li><b>Multi-idioma</b> - Interfaz en inglés, portugués, español, francés y chino</li>
        <li><b>Registro de auditoría</b> - Historial de eventos buscable en 10 categorías con exportación CSV</li>
        <li><b>Análisis de actividad</b> - Mapas de calor de uso y seguimiento de utilización del robot</li>
      </ul>
    </td>
  </tr>
</table>

## Tabla de Contenidos

- [Lista Completa de Características](#lista-completa-de-características)
- [Descripción General](#descripción-general)
- [Estructura del Proyecto](#estructura-del-proyecto)
- [Requisitos](#requisitos)
- [Instalación](#instalación)
  - [Configuración del Hardware](#1-configuración-del-hardware)
  - [Configuración del Software](#2-configuración-del-software)
  - [Después del Reinicio](#3-después-del-reinicio)
- [Desarrollo Frontend](#desarrollo-frontend)
- [Configuración](#configuración)
- [Desarrollo](#desarrollo)
- [Desinstalar y resetear](#desinstalar-y-resetear)
- [Robots Personalizados](#agregar-soporte-para-otros-robots--robots-personalizados)
- [Solución de Problemas](#solución-de-problemas)
- [Contribuir](#contribuir)
- [Sobre BotBot](#sobre-botbot)
- [BotBrain Pro](#botbrain-pro)
- [Seguridad](#seguridad)
- [Bibliotecas de Terceros](#bibliotecas-de-terceros)
- [Licencia](#licencia)

## Descripción General

BotBrain consiste en tres componentes principales:

### Hardware
Una carcasa imprimible en 3D con soportes internos diseñados para alojar una placa NVIDIA Jetson y dos cámaras Intel RealSense D435i. El diseño modular te permite conectar BotBrain a varias plataformas de robots sin fabricación personalizada.

### Frontend
Un panel web Next.js 15 construido con React 19 y TypeScript. Proporciona control del robot en tiempo real, streaming de cámaras, visualización de mapas, planificación de misiones, monitoreo del sistema y gestión de flota—todo accesible desde cualquier navegador en tu red.

### Robot (Workspace ROS2)
Una colección de paquetes ROS2 Humble que gestionan:
- **Bringup y Orquestación** (`bot_bringup`) - Lanzamiento y coordinación del sistema
- **Localización** (`bot_localization`) - SLAM basado en RTABMap para mapeo y posicionamiento
- **Navegación** (`bot_navigation`) - Integración Nav2 para movimiento autónomo
- **Percepción** (`bot_yolo`) - Detección de objetos YOLO26
- **Drivers de Robot** - Paquetes específicos de plataforma para Unitree Go2, Go2-W y G1, DirectDrive Tita y robots personalizados

<p align="center">
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-%C3%9Anete%20a%20la%20comunidad-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Únete a nuestro servidor de Discord para discutir sobre BotBrain y Robótica"></a>
</p>

---

## Estructura del Proyecto

```
BotBrain/
├── docker-compose.yaml # Todos los grupos de nodos ROS + el servidor web
├── frontend/          # Panel web Next.js 15 (React 19, TypeScript)
├── botbrain_ws/       # Workspace ROS 2 Humble
│   ├── robot_config.yaml         # Creado por el instalador: modelo del robot, interfaces, cámaras, Wi-Fi
│   └── src/
│       ├── bot_bringup/          # Lanzamiento principal y orquestación del sistema
│       ├── bot_custom_interfaces/# Mensajes, servicios y acciones ROS 2 personalizados
│       ├── bot_jetson_stats/     # Monitoreo de hardware Jetson
│       ├── bot_localization/     # SLAM RTABMap
│       ├── bot_navigation/       # Navegación autónoma Nav2
│       ├── bot_state_machine/    # Gestión del ciclo de vida y estados
│       ├── bot_yolo/             # Detección de objetos YOLO26
│       ├── g1_pkg/               # Soporte Unitree G1
│       ├── go2_pkg/              # Soporte Unitree Go2
│       ├── go2w_pkg/             # Soporte Unitree Go2W
│       └── tita_pkg/             # Soporte del robot DirectDrive Tita
├── supabase/          # Stack Supabase self-hosted (base de datos, storage y API)
├── utils/             # get-botbrain.sh, install.sh, link_robot.sh; systemd/ (units) y templates/ (configs)
├── hardware/          # Carcasa imprimible en 3D (STL/STEP/3MF)
└── docs/              # Documentación
```

Los modelos URDF/XACRO están dentro de cada paquete de robot (`{robot_model}_pkg`),
no en un paquete de descripción compartido.

---

## Requisitos

<table>
  <tr>
    <th>Hardware</th>
    <th>Software</th>
  </tr>
  <tr>
    <td valign="top">

| Componente | Requisito |
|-----------|-------------|
| **Cómputo** | NVIDIA Jetson Orin Nano (también compatible con Orin AGX) |
| **Cámaras** | 2x Intel RealSense D435i |
| **Robot** | Robot ROS2 Humble o Unitree Go2 y Go2-W, Unitree G1, Direct Drive Tita, o [robot personalizado](../../botbrain_ws/README.md#creating-a-custom-robot-package) |
| **Red** | Conexión Ethernet o WiFi |

</td>
    <td valign="top">

| Componente | Requisito |
|-----------|-------------|
| **SO** | JetPack 6.2 (Ubuntu 22.04) recomendado |
| **Contenedor** | Docker & Docker Compose, con el runtime NVIDIA (NVIDIA Container Toolkit de JetPack) |
| **Node.js** | v20+ (solo para desarrollo frontend local) |

</td>
  </tr>
</table>

---

## Instalación

BotBrain tiene dos componentes principales: **hardware** (carcasa impresa en 3D y componentes internos) y **software** (aplicación web frontend y workspace ROS2).

### 1. Configuración del Hardware

Imprime la carcasa en 3D y ensambla los componentes electrónicos.

**Partes Principales:** Impresora 3D, filamento PLA, NVIDIA Jetson, 2x RealSense D435i, convertidor de voltaje.

> **[Guía de Ensamblaje del Hardware](hardware/README_es.md)** - Instrucciones detalladas sobre cómo construir tu BotBrain
>
> **[Video Completo de Ensamblaje](https://youtu.be/K1lyTW0uXOc)** - Recorrido completo en video, paso a paso, del proceso de ensamblaje de BotBrain

### 2. Configuración del Software

> **[Guía de Instalación](../installation-guide.md)** - ¿Primera vez con BotBrain? Esta guía recorre cada pantalla del instalador, explica qué pide cada campo y dónde encontrar la respuesta, además de listar los errores más comunes y cómo resolverlos. Las dos rutas de instalación de abajo abren el mismo asistente.

**Sistema Operativo:**
- **NVIDIA JetPack 6.2** (recomendado)
- Otras distribuciones Linux pueden funcionar, pero no están oficialmente soportadas

#### Instalación Rápida (recomendada)

Ejecuta este único comando en la computadora del robot:

```bash
curl -fsSL https://raw.githubusercontent.com/botbotrobotics/BotBrain/main/utils/get-botbrain.sh | bash
```

Primero instala las dependencias básicas y Docker (con su runtime de NVIDIA), luego clona el
repositorio de BotBrain (en `~/BotBrain`) y abre el asistente interactivo de
configuración, donde eliges el modelo del robot, la red Wi-Fi, el backend y las
cámaras (las interfaces de red se detectan automáticamente). Una vez que confirmas, descarga las imágenes de los contenedores, instala los
servicios systemd, levanta un backend [Supabase](https://supabase.com/docs/guides/self-hosting)
local para el panel web (todas las claves y contraseñas se generan automáticamente) y
compila el workspace ROS y el frontend.

Opciones: `--dir <ruta>` para instalar en otro lugar, `--branch <nombre>` para
otra rama, `--no-run` para descargar sin abrir el asistente.

Cuando el asistente termine, reinicia el sistema:

```bash
sudo reboot
```

#### Instalación Manual (alternativa)

Si prefieres inspeccionar cada paso:

1. Instala Docker Engine + el plugin compose — consulta la
   [guía oficial de instalación de Docker](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository)
   y los [pasos post-instalación](https://docs.docker.com/engine/install/linux-postinstall/)
   para ejecutar Docker sin sudo. Después registra en él el runtime NVIDIA, que usan
   los contenedores:

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

2. Clona el repositorio y ejecuta el instalador:

```bash
git clone https://github.com/botbotrobotics/BotBrain.git
cd BotBrain
sudo ./utils/install.sh
```

   Esto abre el mismo asistente de configuración que la instalación rápida — consulta la
   [Guía de Instalación](../installation-guide.md) para un recorrido por
   cada pantalla.

3. Reinicia el sistema:

```bash
sudo reboot
```

> ⚠️ **Aviso**
>
> **Una instalación por máquina.** Ambos caminos escriben las mismas
> units de systemd y los nombres de los contenedores son fijos, así que un segundo checkout
> en la misma placa toma el lugar del primero en lugar de correr junto a él.
> Instalar de nuevo en otro directorio reapunta `botbrain.service`,
> `web_server.service`, `supabase.service`, `clock_guard.service` y
> `clock_save.service` a la nueva ubicación, y la base de
> datos (un bind mount dentro del checkout) es reemplazada por una vacía. Para
> mover una instalación, desinstala primero — consulta
> [Desinstalar y resetear](#desinstalar-y-resetear).

#### Sobre el backend Supabase

El panel web usa Supabase como base de datos y almacenamiento de archivos. El
instalador levanta una instancia **local, self-hosted**, automáticamente — no se necesita
ninguna cuenta en la nube. Corre como `supabase.service`, junto a los
demás servicios de BotBrain:

```bash
sudo systemctl start|stop supabase.service   # gestionar el backend
sh supabase/run.sh secrets                   # ver las claves/contraseñas generadas
```

> **[supabase/README.md](../../supabase/README.md)** - Detalles, mantenimiento e instrucciones de reseteo

> 🛑 **Precaución**
>
> **Sin login.** El panel corre como un único usuario local, sin contraseña, y por
> eso la clave anon da acceso total a la base de datos. Mantén el robot en una red de confianza
> y nunca expongas los puertos de Supabase a internet — consulta el
> [modelo de seguridad](../../supabase/README.md#security-model-one-local-user-no-rls).

### 3. Después del Reinicio

Sea cual sea el camino, el sistema ahora levanta automáticamente, en cada
arranque, los contenedores Docker de todos los nodos ROS2, del servidor web y de Supabase.

#### Accede a la Interfaz Web

| Método de Acceso | URL |
|---------------|-----|
| Misma computadora | `http://localhost` |
| Acceso por red | `http://<JETSON_IP>` |

Encuentra la dirección IP de tu Jetson:
```bash
hostname -I
```

> ℹ️ **Nota**
>
> Asegúrate de que ambos dispositivos estén en la misma red y que el puerto 80 no esté bloqueado por un firewall.


#### Vinculación del robot

No hay cuenta que crear: el panel corre como un único usuario local. En el
primer arranque después de la instalación, el robot aparece por sí solo en la página **Flota** del
panel, con el nombre del modelo, listo para conectarse desde cualquier dispositivo de la red.
En ese mismo arranque, emite por sí solo la clave que bot_yolo
usa para enviar sus detecciones y la escribe en un bloque gestionado del `.env` (que está
en el gitignore y nunca se commitea — tus propios valores en ese archivo se
conservan). Es autorreparable: resetea la base de datos y el siguiente arranque emite una clave
nueva.

Para vincular de inmediato, sin esperar un reinicio:

```bash
sudo ./utils/link_robot.sh
```

Hasta la vinculación, YOLO funciona normalmente y simplemente no envía nada. Verifica
con:

```bash
docker logs yolo 2>&1 | grep "Supabase configured"
```

---

## Desarrollo Frontend

El panel está en `frontend/` (Next.js 15). El servidor de desarrollo necesita un backend Supabase de BotBrain respondiendo **en la misma máquina**: en el navegador, el host de la URL de Supabase siempre se reemplaza por el de la barra de direcciones, y solo el puerto viene de la configuración.

### En el robot

El servicio `web_server_dev` ejecuta `npm run dev` con el mismo `.env` de la raíz que el panel de producción, en el mismo puerto:

```bash
sudo systemctl stop web_server.service   # libera el puerto del panel
docker compose up web_server_dev
```

Escribe en el mismo `frontend/.next` que el build de producción. Para volver al panel normal, recompila antes de levantar el servicio de nuevo:

```bash
docker compose up web_server_builder
sudo systemctl start web_server.service
```

### En tu máquina

Levanta el backend localmente ([supabase/README.md](../../supabase/README.md#setup)) y luego:

```bash
cd frontend
cp .env.example .env.local   # URL y clave anon: `sh supabase/run.sh secrets`, desde la raíz
npm install
npm run dev
```

Las variables están documentadas en el propio `frontend/.env.example`. El `.env.local` sirve solo para este caso: el panel containerizado lo ignora y lee el `.env` de la raíz, generado por `utils/install.sh`.

Antes de abrir un PR, ejecuta `npm run lint` y `npm run build`.

---

## Configuración

### Configuración del Robot

El instalador crea `botbrain_ws/robot_config.yaml` a partir de la plantilla [`utils/templates/robot_config.yaml`](../../utils/templates/robot_config.yaml) y lo rellena; edítalo para cambiar algo más adelante:

```yaml
robot_configuration:
  robot_model: ""                  # go2, go2w, g1, tita o el nombre de tu paquete personalizado
  serial_number: ""                # Identificador de este BotBrain (opcional)
  network_interface: ""            # Interfaz conectada al robot: recibe IP estática y la usa el DDS
  tita_namespace: ""               # Solo para el Tita
  wifi_interface: ""               # Interfaz Wi-Fi controlada por el panel de Wi-Fi del panel web
  wifi_ssid: ""
  wifi_password: ""
  default_map: "dummy.db"          # Mapa cargado en el arranque, en {robot_model}_pkg/maps/
  camera_serial_number:
    front: ''                      # Serial de la cámara frontal (vacío = cámara apagada)
    back: ''                       # Serial de la cámara trasera
```

Después de editar, reinicia la stack: `sudo systemctl restart botbrain.service`. Si
cambias la `network_interface`, ajusta también `botbrain_ws/cyclonedds_config.xml`,
que el instalador genera a partir de ella.

### Configuración de Cámaras

**go2 / go2w** — los números de serie de las cámaras están en el `robot_config.yaml` del workspace, bajo `camera_serial_number` (`front`/`back`); una cámara solo se inicia si su serial está presente. Las transformaciones de montaje (TFs) son articulaciones fijas en la descripción del robot (`{robot_model}_pkg` xacro/urdf).

**tita** — igual que el caso anterior: los seriales van en `robot_config.yaml`. Los
costmaps del Tita se construyen a partir de `front_camera/scan` y
`back_camera/scan`, así que sus cámaras son el sensor primario de obstáculos, no
un accesorio.

**g1** — las cámaras son **opcionales y no vienen habilitadas**. El G1 mapea y navega
con el lidar MID360, así que ninguna cámara participa en el mapeo ni en la navegación;
solo sirven para visualización en el panel web. Recomendamos usar la cámara de la cabeza
del robot: desconéctala de la Jetson del G1, conéctala al puerto USB-C de la Jetson del
BotBrain y pon su número de serie en `front`. El BotBrain activa como máximo dos cámaras
(`front` y `back`), así que la de la cabeza ocupa uno de esos lugares.

La articulación `d435_joint` comentada en `botbrain_ws/src/g1_pkg/xacro/robot.xacro` es la
transformada de la cámara de la cabeza, medida en el torso.

Encuentra los números de serie de tus cámaras:
```bash
rs-enumerate-devices | grep "Serial Number"
```

---

## Desarrollo

### Gestionar los servicios

BotBrain corre como tres units de systemd, y estas son la forma soportada de levantar y
bajar la stack:

```bash
sudo systemctl restart botbrain.service     # todos los contenedores de nodos ROS
sudo systemctl restart supabase.service     # base de datos, auth, storage
sudo systemctl status botbrain.service      # ¿está arriba?
journalctl -u botbrain.service -b           # logs del arranque
```

### Recompilar tras un cambio de código

El install space de colcon es una **copia**, no un symlink. Nada de lo que edites
en `botbrain_ws/src/` llega a los nodos en ejecución hasta que recompilas y reinicias el
contenedor que los aloja:

```bash
# Un paquete (usa yolo_base en vez de base para bot_yolo)
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"

# Todo, igual que lo hace el instalador
docker compose up builder_base builder_yolo

# Luego reinicia la stack del robot para que los nodos tomen el nuevo build
sudo systemctl restart botbrain.service
```

Cambiar `bot_custom_interfaces` tiene efecto en cascada: todo paquete que dependa
de él tiene que recompilarse, así que en ese caso ejecuta el `builder_base` completo.
Si **eliminaste** un mensaje o un servicio, borra antes el build de ese paquete.
El build incremental conserva el código generado del tipo eliminado y rompe el type
support de Python de todos los nodos en Python:

```bash
docker compose run --rm --no-deps base bash -lc "rm -rf /botbrain_ws/build/bot_custom_interfaces /botbrain_ws/install/bot_custom_interfaces"
```

El frontend sigue la misma regla — el contenedor de producción sirve un build, así que
recompílalo y recrea el servidor después de tocar `frontend/`:

```bash
docker compose up web_server_builder
docker compose up -d --force-recreate web_server_prod
```

### Contenedores de desarrollo

`docker-compose.yaml` incluye dos shells desechables que montan el workspace y
se unen a la misma red DDS, útiles para ejecutar nodos a mano:

```bash
# Imagen base de ROS
docker compose up dev -d
docker compose exec dev bash

# La imagen de YOLO (TensorRT, ultralytics)
docker compose up dev_yolo -d
docker compose exec dev_yolo bash
```

Estos contenedores solo abren un shell y pueden correr junto con la stack. Si vas a
lanzar a mano un nodo que la stack ya ejecuta (el mismo nombre de nodo, o la misma cámara),
detén la stack antes (`sudo systemctl stop botbrain.service`) para que los dos no
se disputen el nodo.

---

## Desinstalar y resetear

Para eliminar BotBrain, o mover una instalación a otro directorio:

```bash
# 1. Detén y deshabilita los servicios
sudo systemctl disable --now botbrain.service web_server.service supabase.service \
    clock_guard.service clock_save.timer
sudo rm /etc/systemd/system/{botbrain,web_server,supabase,clock_guard,clock_save}.service \
    /etc/systemd/system/clock_save.timer
sudo systemctl daemon-reload
sudo systemctl start systemd-timesyncd        # el clock guard lo detiene en cada arranque
sudo rm -rf /var/lib/botbrain                 # la última hora guardada por el clock guard

# 2. Elimina los contenedores (desde el directorio de instalación)
docker compose down --remove-orphans
(cd supabase && docker compose down)

# 3. Opcional: borra la base de datos y los ~55 GB de imágenes
sudo rm -rf supabase/volumes/db/data          # borra todos los datos
docker image rm botbotrobotics/botbrain:base botbotrobotics/botbrain:yolo
```

Para resetear solo el backend, manteniendo la instalación, consulta
[supabase/README.md](../../supabase/README.md#resetting). Después de borrar la base de datos, el
siguiente arranque emite una nueva clave del robot automáticamente.

---

## Agregar Soporte para Otros Robots / Robots Personalizados

Para agregar soporte para una nueva plataforma de robot a BotBrain:

1. **Backend/Stack ROS2**: Sigue la guía completa [Creando un Paquete de Robot Personalizado](../../botbrain_ws/README.md#creating-a-custom-robot-package)
2. **Frontend**: los perfiles de robot son código. Crea `frontend/src/config/robot-profiles/profiles/<id>.ts`, regístralo en `index.ts` y en `model-slug-map.ts` (en la misma carpeta), coloca el URDF y las mallas en `frontend/public/robot-models/<nombre>/` e incluye el modelo en `frontend/src/components/robot-3d-viewer.tsx`

---

## Solución de Problemas

### Conexión WebSocket Falló
rosbridge corre en su propio contenedor, no dentro de `bringup`.
- Verifica que el contenedor esté arriba: `docker compose ps rosbridge`
- Revisa sus logs: `docker compose logs -f rosbridge`
- Verifica que el nodo esté en ejecución: `docker compose exec rosbridge bash -lc "ros2 node list | grep rosbridge"`
- Verifica que el firewall permita el puerto 9090: `sudo ufw allow 9090`
- Asegúrate de que la IP sea correcta en la configuración de conexión del robot en la interfaz

### Cámara No Detectada
- Lista las cámaras conectadas: `rs-enumerate-devices`
- Verifica las conexiones USB y asegúrate de que las cámaras tengan energía
- Verifica los seriales de las cámaras en `camera_serial_number`, en `robot_config.yaml` (aplica a todos los modelos)
- Verifica los permisos USB: `sudo usermod -a -G video $USER`

### Problemas con Docker
- Asegúrate de que Docker se ejecute sin sudo (ver instrucciones de instalación)
- Verifica que el runtime NVIDIA esté registrado — todo servicio de
  `docker-compose.yaml` requiere `runtime: nvidia`:
  ```bash
  docker info --format '{{json .Runtimes}}' | grep -o nvidia
  ```
  En Jetson no existe `nvidia-smi`; usa `jtop` o `tegrastats` en el host para
  seguir la GPU.
- Revisa los logs del contenedor: `docker compose logs -f bringup`

### Un Nodo No Arranca Después de Recrear el Contenedor
La mayoría de los nodos de BotBrain son **LifecycleNodes** de ROS 2 y nada los
transiciona por sí solo — `bot_state_machine` los dirige a partir de comandos del
panel. Un contenedor recién recreado se queda en `unconfigured` hasta que alguien lo
active, y un nodo trabado bloquea todo lo que depende de él.

```bash
ros2 lifecycle get /<nombre_del_nodo>            # ver el estado actual
ros2 lifecycle set /<nombre_del_nodo> configure  # transicionar a mano
```

La página Health del panel muestra y controla la cadena completa.

### Mi Cambio en un Paquete ROS No Tiene Efecto
El install space de colcon es una **copia**, no un symlink: editar cualquier cosa
en `botbrain_ws/src/` no cambia nada hasta que recompilas. Consulta
[Recompilar tras un cambio de código](#recompilar-tras-un-cambio-de-código).

### Frontend No Carga
- Verifica la URL y la clave anon de Supabase. En el panel containerizado están
  en el `.env` de la **raíz del repositorio**; para `npm run dev`, en
  `frontend/.env.local`
- Revisa la consola del navegador en busca de errores
- Si usas `npm run dev`, confirma que Node.js es v20 o más reciente: `node --version`

### Robot No Se Mueve
- Verifica que twist_mux esté publicando: `docker compose exec bringup bash -lc "ros2 topic echo /cmd_vel_out"`
- Verifica que la interfaz de hardware del robot esté activa: `docker compose exec bringup bash -lc "ros2 lifecycle get /robot_node"`
- Verifica si la parada de emergencia está activada en la interfaz

### ¿Necesitas Más Ayuda?
Únete a nuestra [comunidad de Discord](https://discord.gg/CrTbJzxXes) para soporte en tiempo real y discusiones con la comunidad BotBrain.

---

## Contribuir

¡Aceptamos contribuciones! Ya sea corrigiendo bugs, agregando características, mejorando la documentación o agregando soporte para nuevos robots, tu ayuda es apreciada. Si puedes hacer BotBrain mejor o más rápido, trae tu contribución.

Únete a nuestro [servidor de Discord](https://discord.gg/CrTbJzxXes) para discutir ideas, obtener ayuda o coordinarte con otros contribuidores.

### Flujo de Desarrollo

1. **Haz Fork del Repositorio**
   ```bash
   # Haz el fork desde la interfaz de GitHub y clona tu fork
   git clone https://github.com/<tu-usuario>/BotBrain.git
   cd BotBrain
   ```

2. **Crea una Rama de Característica**
   ```bash
   git checkout -b feature/your-amazing-feature
   ```

3. **Realiza Tus Cambios**
   - Agrega tests para nuevas funcionalidades
   - Actualiza los archivos README relevantes
   - Asegúrate de que todos los paquetes compilen exitosamente
   - Sigue los estándares de codificación de ROS 2

4. **Prueba a Fondo**

5. **Haz Commit de Tus Cambios**
   ```bash
   git add .
   git commit -m "Add feature: brief description of changes"
   ```

6. **Empuja a Tu Fork**
   ```bash
   git push origin feature/your-amazing-feature
   ```

7. **Envía un Pull Request**
   - Proporciona una descripción clara de tus cambios
   - Referencia cualquier issue relacionado
   - Incluye capturas de pantalla o videos para cambios de UI/comportamiento

---

## Sobre BotBot

<p align="center">
  <a href="https://www.botbot.bot/aboutus/"><img src="../images/brand/botbot_logo.png" alt="BotBot" width="200"></a>
</p>

BotBot convierte robots en sistemas que trabajan: desarrollamos el hardware, el software y las integraciones que ayudan a las organizaciones a poner robots en operación. Somos un integrador independiente, sin vínculos con fabricantes, con oficinas y equipos de ingeniería en São Paulo (Brasil) y Lisboa (Portugal). Este repositorio es BotBrain Open Source, la versión gratuita y de código abierto. Para uso profesional, BotBot ofrece BotBrain Pro y accesorios como la CamCam, el Payload de Entrega y la BotNet.

<p align="center">
  <a href="https://www.botbot.bot/"><img src="https://img.shields.io/badge/Sitio%20web-botbot.bot-821DB7?style=for-the-badge" alt="Sitio web"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/LinkedIn-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/YouTube-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="YouTube"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Discord"></a>
</p>

---

## BotBrain Pro

<p align="center">
  <a href="https://www.youtube.com/watch?v=RvX8-R4WAJE">
    <img src="https://img.youtube.com/vi/RvX8-R4WAJE/maxresdefault.jpg" alt="Video de BotBrain Pro" width="600">
  </a>
  <br>
  <em>▶ Mira el video en YouTube</em>
</p>

El BotBrain más potente. El Pro hace todo lo que hace la versión Open Source y añade lo que los equipos y las empresas necesitan en despliegues profesionales: hasta 275 TOPS de IA en el borde (Jetson AGX Orin 64 GB), LiDAR L2, dos RealSense D455 y GPS RTK con precisión centimétrica, conectividad 4G/5G, Wi-Fi 6 y HaLow, apps nativas para iOS, Android, Windows y macOS y modelos de IA a medida. Funciona con payloads como la CamCam (RGB + térmica), el Payload de Entrega y la BotNet, con configuración, mantenimiento y soporte dedicado de BotBot.

<p align="center">
  <a href="https://www.botbot.bot/products/botbrain-pro/"><img src="https://img.shields.io/badge/M%C3%A1s%20informaci%C3%B3n-BotBrain%20Pro-2a1745?style=for-the-badge" alt="Más información"></a>
  <a href="https://www.botbot.bot/testdrive"><img src="https://img.shields.io/badge/Agenda%20tu-prueba%20de%20manejo-8A2BE2?style=for-the-badge" alt="Agenda tu prueba de manejo"></a>
</p>

---

## Seguridad

Los robots pueden lastimar a personas y a sí mismos cuando se operan incorrectamente o durante el desarrollo. Por favor, observa estas prácticas de seguridad:

- **Usa un E-stop físico** - Nunca confíes únicamente en paradas por software
- **Rota las claves de API** si se filtran
- **Prueba los cambios primero con el robot suspendido o en un área aislada**, antes de operarlo cerca de personas
- **Mantén distancia del robot** durante las pruebas iniciales

> ⚠️ **Aviso**
>
> BotBot no es responsable de ninguna falla, accidente o daño resultante del uso de este software o hardware. El usuario asume toda la responsabilidad por la operación segura, las pruebas y el despliegue de robots usando BotBrain.

---

## Bibliotecas de Terceros

Consulta [docs/DEPENDENCIES.md](../DEPENDENCIES.md) para una lista completa de los paquetes frontend y ROS utilizados.

---

## Licencia

Este proyecto usa **dos licencias**:

- **Software y documentación** — [GNU AGPL-3.0](../../LICENSE)
- **Hardware** — [CERN-OHL-S-2.0](../../hardware/LICENSE)

Consulta [LICENSING.md](../LICENSING.md) para el detalle de qué licencia se aplica a cada parte.

---

<p align="center">Hecho con 💜 en Brasil</p>

<p align="right">
  <img src="../images/brand/icon.png" width="110">
</p>
