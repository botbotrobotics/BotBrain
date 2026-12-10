<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  Un cerebro, cualquier robot.
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Sitio_Web-000?logo=vercel&logoColor=white" alt="Sitio Web"></a>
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
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-green" alt="Español"></a>
</p>

## Descripción general

El **BotBrain Workspace** es un framework ROS2 modular y de código abierto para control autónomo, navegación y localización de robots. Diseñado con una arquitectura agnóstica al robot, permite el desarrollo y despliegue rápidos de aplicaciones robóticas avanzadas en múltiples plataformas.

**Características principales:**
- 🤖 **Soporte multi-robot**: base de código única para Go2, Go2-W, G1, Tita y robots personalizados
- 🗺️ **SLAM visual y por LiDAR**: localización basada en RTABMap con soporte de dos cámaras, o por LiDAR en el G1
- 🎮 **Múltiples modos de control**: interfaz web y navegación autónoma
- 👁️ **Visión con IA**: detección de objetos YOLO26
- 🐳 **Listo para Docker**: despliegue en contenedores con aceleración por GPU
- 🔄 **Gestión del ciclo de vida**: orquestación robusta de nodos y recuperación de fallos


## Tabla de contenidos

- [Requisitos de hardware](#requisitos-de-hardware)
- [Inicio rápido](#inicio-rápido)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Creación de un paquete de robot personalizado](#creación-de-un-paquete-de-robot-personalizado)
- [Descripción general de los paquetes](#descripción-general-de-los-paquetes)
- [Servicios Docker](#servicios-docker)
- [Configuración](#configuración)

## Requisitos de hardware

### Plataformas de robot soportadas
- **Unitree Go2**
- **Unitree Go2-W**
- **Unitree G1**
- **Tita**
- **Robots personalizados** - Sigue la [Guía de paquete de robot personalizado](#creación-de-un-paquete-de-robot-personalizado)

### Hardware requerido
- **Plataforma de robot**: uno de los robots soportados arriba
- **Computador de abordo**:
  - Nvidia Jetson Orin Series o más reciente
- **Sensores**:
  - Cámaras Intel RealSense (para SLAM visual)
  - LiDAR (para SLAM basado en LiDAR)
- **Red**:
  - Conexión Ethernet con el robot
  - Adaptador Wi-Fi (para control remoto)

## Inicio rápido

### Iniciar con Docker Compose

Para el despliegue en contenedores, ejecuta estos comandos desde la **raíz del repositorio** (allí está el
`docker-compose.yaml`):

```bash
# Inicia la stack del robot como lo hace el sistema al arrancar
sudo systemctl start botbrain.service

# O los mismos servicios a mano
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# Un subconjunto, mientras depuras
docker compose up -d state_machine bringup

# Ver logs
docker compose logs -f bringup

# Detener
sudo systemctl stop botbrain.service
```

> ⚠️ **Aviso**
>
> **Pasa siempre la lista de servicios.** El compose no declara `profiles`, así
> que un `docker compose up -d` pelado inicia los 17 servicios — incluidas las
> plantillas `base` y `yolo_base`, los tres builders, los contenedores de desarrollo y los
> servidores web de desarrollo y de producción compitiendo por el mismo puerto.

### Verificar que el sistema está corriendo

ROS corre dentro de los contenedores, no en el host:

```bash
# Verificar nodos activos
docker compose exec bringup bash -lc "ros2 node list"

# Verificar topics
docker compose exec bringup bash -lc "ros2 topic list"
```

### Contenedor de desarrollo

Si quieres usar la misma imagen Docker para desarrollo, sin crear un nuevo servicio, es posible ejecutar un contenedor de desarrollo interactivo:

```bash
# Iniciar el contenedor de desarrollo
docker compose up dev -d

# Abrir un terminal interactivo
docker compose exec dev bash
```

Una vez que se abra el terminal interactivo, puedes usarlo para crear, compilar y ejecutar nuevas funcionalidades que aún no están integradas en los servicios Docker.

## Estructura del repositorio

```
botbrain_ws/
├── README.md                          # Este archivo
├── robot_config.yaml                  # Archivo de configuración principal
├── robot_select.sh                    # Lee robot_model y hace source del setup del robot al arrancar
├── cyclonedds_config.xml              # Configuración de DDS (generada por install.sh)
│
└── src/                               # Paquetes ROS 2
    │
    ├── Core System Packages
    │   ├── bot_bringup/               # Coordinación principal de launch y twist mux
    │   ├── bot_custom_interfaces/     # Mensajes, servicios y acciones personalizados
    │   └── bot_state_machine/         # Gestión de ciclo de vida y estados
    │
    ├── Navigation & Localization
    │   ├── bot_localization/          # SLAM RTABMap (visual y LiDAR)
    │   └── bot_navigation/            # Stack de navegación Nav2
    │
    ├── Perception
    │   └── bot_yolo/                  # Detección de objetos YOLO
    │
    ├── Monitoring
    │   └── bot_jetson_stats/          # Monitoreo de hardware Jetson
    │
    └── Robot-Specific Packages
        ├── go2_pkg/                   # Interfaz de hardware Unitree Go2
        ├── go2w_pkg/                  # Interfaz de hardware Unitree Go2W
        ├── g1_pkg/                    # Interfaz de hardware Unitree G1
        ├── tita_pkg/                  # Interfaz de hardware Tita
        └── your_robot_pkg/            # Tu robot personalizado (ver guía abajo)
```

## Creación de un paquete de robot personalizado

Para agregar soporte a una nueva plataforma de robot, sigue esta guía usando [go2_pkg](../../../botbrain_ws/src/go2_pkg) como referencia.

> ℹ️ **Nota**
>
> El paquete go2_pkg se comunica con el robot Unitree Go2 vía topics ROS 2 (suscribiéndose a los topics ROS 2 nativos de Unitree y republicando en formato BotBrain). Tu paquete de robot personalizado puede usar comunicación por topics, APIs directas de hardware o interfaces SDK, dependiendo de la arquitectura de tu robot. La idea es crear una interfaz estándar entre los paquetes de botbrain_ws y el robot.

### Estructura de paquete requerida

Tu paquete de robot personalizado debe seguir esta convención de nombres para funcionar con todos los paquetes: `{robot_model}_pkg`

```
{robot_model}_pkg/
├── package.xml                        # Manifiesto del paquete ROS 2
├── CMakeLists.txt                     # Configuración de build
├── README.md                          # Documentación del paquete
├── launch/
│   └── robot_interface.launch.py     # REQUERIDO: launch principal de la interfaz
├── config/
│   └── nav2_params.yaml               # REQUERIDO: parámetros de navegación
├── scripts/
│   └── robot_node.py                  # REQUERIDO (Python): el nodo de interfaz de hardware
│                                      #   -- o src/ + include/ si lo escribes en C++
├── xacro/
│   └── robot.xacro                    # REQUERIDO: modelo del robot (o urdf/robot.urdf)
├── maps/                              # REQUERIDO: donde se escriben las bases RTAB-Map y
│                                      #   sus pares .pgm/.yaml
├── meshes/
│   └── *.dae, *.stl                   # Mallas visuales y de colisión
└── {robot_model}_setup.bash           # REQUERIDO: se hace source en cada arranque
```

### Guía paso a paso

#### 1. Crear un nuevo paquete ROS 2

Crea la estructura del paquete usando las herramientas de ROS 2 (si no tienes ROS 2 instalado en el host, esto puede hacerse desde el contenedor de desarrollo):

```bash
cd src/
ros2 pkg create {robot_model}_pkg --build-type ament_cmake --dependencies rclcpp rclpy 
cd {robot_model}_pkg
```

Crea los directorios requeridos:
```bash
mkdir -p launch config scripts xacro meshes maps
```

#### 2. Configurar package.xml

Edita `package.xml` y agrega las dependencias requeridas:
- Agrega `bot_custom_interfaces` como dependencia
- Actualiza nombre del paquete, versión, descripción e información del mantenedor
- Asegúrate de que todas las dependencias de mensajes de sensores estén incluidas

#### 3. Configurar CMakeLists.txt

Actualiza la configuración de build para instalar todos los recursos del paquete:
- Instalar el directorio de archivos launch
- Instalar el directorio de config
- Instalar los scripts como ejecutables
- Instalar los directorios xacro, urdf y meshes

#### 4. Crear el archivo launch de la interfaz de hardware

**CRÍTICO**: Crea `launch/robot_interface.launch.py` (nombre exacto requerido)

Este archivo launch debe:
- Lanzar tu interfaz de hardware como un `LifecycleNode` llamado `robot_node`, en el namespace raíz
- Lanzar `robot_state_publisher` con la descripción de tu robot
- Usar `LifecycleNode` de `launch_ros.actions`

Referencia: ver [go2_pkg/launch/robot_interface.launch.py](../../../botbrain_ws/src/go2_pkg/launch/robot_interface.launch.py).

#### 5. Implementar el nodo de interfaz de hardware

**Crea un único nodo de ciclo de vida llamado `robot_node`** que lea los datos
de los sensores y acepte comandos. Los cuatro robots soportados siguen esta
forma — versiones anteriores de BotBrain dividían lectura y escritura en dos nodos,
y esa división desapareció.

Este nodo de ciclo de vida debe:
- Inicializarse como `LifecycleNode` con el nombre `robot_node`
- Implementar los callbacks de ciclo de vida: `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`
- En `on_configure`: crear publishers para odometría, IMU, joint states y batería, y un subscriber para `cmd_vel_out`
- En `on_activate`: iniciar el loop de lectura de datos y empezar a reenviar comandos de velocidad
- En `on_deactivate`: enviar un comando de parada (velocidad cero) y dejar de publicar, manteniendo las conexiones abiertas
- En `on_cleanup`: cerrar las conexiones de hardware y liberar recursos
- Opcional: implementar servicios específicos del robot (cambio de modo, parada de emergencia, luces)

Publica en el **namespace raíz** — `odom`, `imu/data`, `joint_states`, `battery` —
y deja que `prefix`, si lo soportas, se aplique solo a los frame ids de TF. Tanto
`bot_navigation` como el dashboard esperan los nombres sin prefijo.

Vale la pena añadir un watchdog de `cmd_vel`: si `cmd_vel_out` se queda en silencio
mientras el robot se mueve, frena la base en lugar de dejar el último comando vigente.
Los cuatro paquetes in-tree lo hacen.

Referencia: [tita_pkg/scripts/robot_node.py](../../../botbrain_ws/src/tita_pkg/scripts/robot_node.py)
para una implementación completa en Python, o `go2_pkg`, `go2w_pkg` y `g1_pkg`
para el equivalente en C++
([src/robot.cpp](../../../botbrain_ws/src/go2_pkg/src/robot.cpp) + [src/robot_node.cpp](../../../botbrain_ws/src/go2_pkg/src/robot_node.cpp)
+ [include/robot.hpp](../../../botbrain_ws/src/go2_pkg/include/robot.hpp)). Ambos lenguajes funcionan.

#### 6. Crear los parámetros de navegación

Crea `config/nav2_params.yaml` con las especificaciones de tu robot. Ver la [Documentación de Nav2](https://docs.nav2.org/) como referencia.

Necesitarás agregar un comodín en las secciones de configuración de nodos. Ver [go2_pkg/config/nav2_params.yaml](../../../botbrain_ws/src/go2_pkg/config/nav2_params.yaml).

#### 7. Crear la descripción del robot (XACRO)

Crea `xacro/robot.xacro` (o `urdf/robot.urdf`) con el modelo de tu robot:

Tu archivo XACRO debe definir:
- `base_link` como el link principal del cuerpo del robot
- `interface_link` como la parte de interfaz entre robot y BotBrain
- Todas las articulaciones y links del robot (piernas, brazos, etc.)
- Links de sensores (cámaras, LiDAR, IMU)
- Mallas visuales para visualización en RViz
- Mallas de colisión para navegación
- Límites y dinámica de articulaciones
- Propiedades inerciales

Referencia: ver [go2_pkg/xacro/robot.xacro](../../../botbrain_ws/src/go2_pkg/xacro/robot.xacro).

#### 8. Crear el script de setup

**CRÍTICO**: Crea `{robot_model}_setup.bash` en la raíz de tu paquete (nombre exacto
requerido).

En cada arranque, `botbrain_ws/robot_select.sh` lee `robot_model` de
`robot_config.yaml`, construye la ruta
`src/{robot_model}_pkg/{robot_model}_setup.bash` y le hace `source`. Este es el
único gancho que tienes para preparar el host antes de que arranque cualquier
contenedor, y es donde los paquetes in-tree configuran la interfaz conectada al robot: leen
`network_interface` de `robot_config.yaml` y, en los paquetes Unitree, le dan una
IP estática en la subred del robot vía `nmcli`. El DDS de los contenedores ya lo
configura `docker-compose.yaml`.

**Si este archivo falta, la stack igual arranca, pero la interfaz no se
configura** y el robot queda inalcanzable. No hay más error que una línea de advertencia
en el log de arranque, lo que hace que este problema sea lento de diagnosticar. Si tu robot
no necesita ningún setup en el host, entrega el archivo igualmente, vacío.

Referencia: ver [go2_pkg/go2_setup.bash](../../../botbrain_ws/src/go2_pkg/go2_setup.bash).

#### 9. Configurar el workspace

Actualiza el `robot_config.yaml` del workspace (puede hacerse desde install.sh):

```yaml
robot_configuration:
  robot_model: ""                      # Debe coincidir con el nombre del paquete sin "_pkg"
  serial_number: ""                    # Número de serie del robot (opcional)
  network_interface: ""                # Interfaz conectada al robot
  default_map: "dummy.db"              # Base de mapa en {robot_model}_pkg/maps/ (puede cambiarse después)
  camera_serial_number:                # '' en un lado = sin cámara ahí
    front: ''
    back: ''
```

Los seriales de las cámaras se leen de aquí para **todos** los modelos de robot:
`realsense.launch.py` lanza un driver por cada lado cuyo serial esté
completado.

**IMPORTANTE**: El campo `robot_model` debe coincidir con el nombre del paquete **sin** el sufijo `_pkg`:
- Nombre del paquete: `your_robot_pkg`
- robot_model: `your_robot`

#### 10. Compilar y probar

El install space de colcon es una **copia**, no un symlink: nada de lo que edites
en `src/` llega a un nodo en ejecución hasta que el paquete se recompile.

Desde dentro del contenedor de desarrollo (`docker compose up dev -d && docker compose exec dev bash`):

```bash
# Compilar tu paquete
cd /botbrain_ws
colcon build --packages-select your_robot_pkg

# Source del workspace
source install/setup.bash

# Probar la interfaz de hardware sola
ros2 launch your_robot_pkg robot_interface.launch.py

# Añadir twist_mux encima (esto es todo lo que hace bringup.launch.py)
ros2 launch bot_bringup bringup.launch.py
```

`bringup.launch.py` no es la stack completa — arranca tu interfaz de robot y
`twist_mux`, nada más. Localización, navegación, YOLO y el rosbridge al que se
conecta el dashboard son servicios compose separados; levanta el sistema real
con `sudo systemctl start botbrain.service`, o a mano con la lista de servicios
de [Inicio rápido](#inicio-rápido).

O de una vez, desde la raíz del repositorio, sin abrir una shell:

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select your_robot_pkg"
sudo systemctl restart botbrain.service
```

Editar `bot_custom_interfaces` invalida todo paquete que dependa de él —
recompílalos todos con `docker compose up builder_base`, después de añadir tu
paquete a la lista de `builder_base` en `docker-compose.yaml`.

### Puntos de integración del paquete

El sistema BotBrain encontrará y usará tu paquete automáticamente basándose en estas convenciones:

1. **Nombre del paquete**: formato `{robot_model}_pkg`
2. **Archivo launch**: `launch/robot_interface.launch.py` (nombre exacto requerido)
3. **Configuración de navegación**: `config/nav2_params.yaml` (usado por bot_navigation)
4. **Archivos de descripción**: `xacro/robot.xacro` o `urdf/robot.urdf` — cada paquete de robot lleva su propio modelo y lanza `robot_state_publisher` desde su `robot_interface.launch.py`
5. **Mapas**: `maps/` — `bot_localization` resuelve `src/{robot_model}_pkg/maps/` para la base RTAB-Map nombrada por `default_map`, y escribe el par `.pgm`/`.yaml` correspondiente al lado
6. **Script de setup**: `{robot_model}_setup.bash` en la raíz del paquete, al que `robot_select.sh` hace source en cada arranque

### Topics requeridos que tu paquete debe proporcionar

Para una integración completa, tu interfaz de hardware debe publicar:

| Topic | Tipo de mensaje | Descripción |
|-------|--------------|-------------|
| `odom` | nav_msgs/Odometry | Odometría del robot |
| `imu/data` | sensor_msgs/Imu | Datos de IMU |
| `joint_states` | sensor_msgs/JointState | Posiciones/velocidades de las articulaciones |
| `battery` | sensor_msgs/BatteryState | Estado de la batería, mostrado en el dashboard |

No se exige ninguna frecuencia. Como referencia, `go2_pkg`, `go2w_pkg` y
`g1_pkg` publican todo esto desde un único timer de 20 Hz, mientras que
`tita_pkg` republica cada mensaje conforme llega del robot. Usa lo que tu
hardware sostenga — a Nav2 le importa que `odom` y TF sean continuos, no
una frecuencia concreta.

Y suscribirse a:

| Topic | Tipo de mensaje | Descripción |
|-------|--------------|-------------|
| `cmd_vel_out` | geometry_msgs/Twist | Comandos de velocidad desde twist_mux |

### Transformada requerida

Tu nodo debe emitir **`odom` → `base_link`**. Nav2 no planifica sin ella, y
`bot_localization` completa la cadena publicando `map` → `odom` encima. El
resto del árbol cinemático viene de `robot_state_publisher`, que tu
`robot_interface.launch.py` arranca a partir de tu descripción.

Si tu robot no tiene fuente de posición absoluta, emite la transformada igualmente
con lo que tengas, aunque sea posición cero y la orientación de la IMU,
para que `base_link` tenga un padre del que colgar.


## Descripción general de los paquetes

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">Paquetes del sistema central</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_bringup"><b>bot_bringup</b></a> - Coordinación principal de launch, multiplexor twist y orquestación del sistema · <a href="../../../botbrain_ws/src/bot_bringup/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_state_machine"><b>bot_state_machine</b></a> - Gestión del ciclo de vida, coordinación de nodos y control de estado del sistema · <a href="../../../botbrain_ws/src/bot_state_machine/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_custom_interfaces"><b>bot_custom_interfaces</b></a> - Mensajes, servicios y acciones ROS 2 personalizados · <a href="../../../botbrain_ws/src/bot_custom_interfaces/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Navegación y localización</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_localization"><b>bot_localization</b></a> - SLAM RTABMap con soporte para mapeo visual y por LiDAR · <a href="../../../botbrain_ws/src/bot_localization/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_navigation"><b>bot_navigation</b></a> - Stack de navegación Nav2 con configuración agnóstica · <a href="../../../botbrain_ws/src/bot_navigation/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">Percepción</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_yolo"><b>bot_yolo</b></a> - Detección de objetos YOLO con aceleración TensorRT · <a href="../../../botbrain_ws/src/bot_yolo/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">Monitoreo</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_jetson_stats"><b>bot_jetson_stats</b></a> - Monitoreo de hardware Jetson (CPU, GPU, memoria, temperaturas) y control de Wi-Fi · <a href="../../../botbrain_ws/src/bot_jetson_stats/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td colspan="2" valign="top">
      <p align="center"><img src="../../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Paquetes específicos de robot</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/go2_pkg"><b>go2_pkg</b></a> - Interfaz y descripción del hardware Unitree Go2 · <a href="../../../botbrain_ws/src/go2_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/go2w_pkg"><b>go2w_pkg</b></a> - Interfaz y descripción del hardware Unitree Go2W · <a href="../../../botbrain_ws/src/go2w_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/g1_pkg"><b>g1_pkg</b></a> - Interfaz y descripción del hardware Unitree G1 · <a href="../../../botbrain_ws/src/g1_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/tita_pkg"><b>tita_pkg</b></a> - Interfaz y descripción del hardware Tita · <a href="../../../botbrain_ws/src/tita_pkg/README.md">README</a></li>
      </ul>
    </td>
  </tr>
</table>

## Servicios Docker

El workspace incluye múltiples servicios Docker para el despliegue en contenedores:

La columna "Arranca después de" es el orden en que estos servicios esperan subir, no algo
que Docker imponga — el compose no declara ningún `depends_on`, así que iniciar
un servicio nunca inicia otro.

| Servicio | Descripción | Auto-arranque | Arranca después de |
|---------|-------------|------------|--------------|
| `dev` | Contenedor de desarrollo (interactivo) | No | - |
| `builder_base` | Compila los paquetes listados en `docker-compose.yaml` | No | - |
| `state_machine` | Servicio de gestión del ciclo de vida | Sí | - |
| `bringup` | Bringup principal del robot | Sí | state_machine |
| `rosbridge` | Puente WebSocket al que se conecta el dashboard | Sí | bringup |
| `localization` | Localización RTABMap | Sí | bringup |
| `navigation` | Servidores de navegación Nav2 | Sí | localization |
| `yolo` | Servicio de detección de objetos | Sí | bringup |
| `jetson_stats` | Monitoreo de hardware Jetson | Sí | - |
| `builder_yolo` | Compila el paquete bot_yolo | No | - |

### Uso de Docker

Todos estos se ejecutan desde la **raíz del repositorio**:

```bash
# Inicia la stack del robot
sudo systemctl start botbrain.service

# O los mismos servicios a mano — siempre con lista de servicios
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# Un solo servicio. El compose no declara depends_on, así que no se
# inicia nada más junto con él
docker compose up -d navigation

# Ver logs
docker compose logs -f bringup

# Detener
sudo systemctl stop botbrain.service
```

Después de cambiar código en `src/`, no hay nada que `docker compose build`
pueda hacer — las imágenes vienen de Docker Hub. Recompila el workspace:

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"
sudo systemctl restart botbrain.service
```

## Configuración

### Archivo de configuración principal

El archivo [robot_config.yaml](../../../botbrain_ws/robot_config.yaml) es el punto central de configuración:

```yaml
robot_configuration:

  # Tipo de robot - determina qué paquete de hardware iniciar
  robot_model: ""                   # Opciones: "go2", "go2w", "g1", "tita", "your_robot"

  # Número de serie del robot (opcional)
  serial_number: ""

  # Interfaz de red conectada al robot
  network_interface: ""             # Ejemplo: "eth0", "eno1"

  # Tita: namespace interno del robot Tita
  tita_namespace: ""                # Solo se usa cuando robot_model: "tita"

  # Configuración de Wi-Fi
  wifi_interface: ""                # Nombre de la interfaz Wi-Fi (ej.: "wlan0")
  wifi_ssid: ""                     # SSID de la red Wi-Fi
  wifi_password: ""                 # Contraseña de la red Wi-Fi

  # Base de datos de mapa por defecto (en {robot_model}_pkg/maps/); puede cambiarse después
  default_map: "dummy.db"
```

### Configuración de red

El workspace usa CycloneDDS para la comunicación ROS 2. Configuración en [cyclonedds_config.xml](../../../botbrain_ws/cyclonedds_config.xml).

El instalador genera este archivo a partir de `network_interface` de [robot_config.yaml](../../../botbrain_ws/robot_config.yaml); si cambias la interfaz después, ajusta ambos.

### Servicio de autoarranque systemd

El archivo [botbrain.service](../../../utils/systemd/botbrain.service) habilita el arranque automático al iniciar el sistema:

```bash
# Instalar servicio (lo hace utils/install.sh)
sed "s|BOTBRAIN_WORKSPACE_PATH|$PWD|g" utils/systemd/botbrain.service | sudo tee /etc/systemd/system/botbrain.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable botbrain.service

# Control manual
sudo systemctl start botbrain.service   # Iniciar ahora
sudo systemctl stop botbrain.service    # Detener
sudo systemctl status botbrain.service  # Ver estado

# Ver logs
journalctl -u botbrain.service -f
```

### Agregar soporte para nuevos robots

Ver la guía [Creación de un paquete de robot personalizado](#creación-de-un-paquete-de-robot-personalizado). ¡Las contribuciones que agregan soporte para nuevas plataformas son muy bienvenidas!

---

<p align="center">Hecho con 💜 en Brasil</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
