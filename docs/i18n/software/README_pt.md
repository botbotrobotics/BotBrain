<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  Um cérebro, qualquer robô.
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Website-000?logo=vercel&logoColor=white" alt="Website"></a>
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
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-green" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

## Visão geral

O **BotBrain Workspace** é um framework ROS2 modular e open-source para controle autônomo, navegação e localização de robôs. Projetado com uma arquitetura agnóstica de robôs, permite desenvolvimento e implantação rápidos de aplicações avançadas de robótica em múltiplas plataformas.

**Principais recursos:**
- 🤖 **Suporte multi-robô**: base de código única para Go2, Go2-W, G1, Tita e robôs customizados
- 🗺️ **SLAM visual e por LiDAR**: localização baseada em RTABMap com suporte a duas câmeras, ou por LiDAR no G1
- 🎮 **Múltiplos modos de controle**: interface web e navegação autônoma
- 👁️ **Visão com IA**: detecção de objetos YOLO26
- 🐳 **Pronto para Docker**: implantação em containers com aceleração por GPU
- 🔄 **Gerenciamento de ciclo de vida**: orquestração robusta de nós e recuperação de falhas


## Sumário

- [Requisitos de hardware](#requisitos-de-hardware)
- [Início rápido](#início-rápido)
- [Estrutura do repositório](#estrutura-do-repositório)
- [Criando um pacote de robô customizado](#criando-um-pacote-de-robô-customizado)
- [Visão geral dos pacotes](#visão-geral-dos-pacotes)
- [Serviços Docker](#serviços-docker)
- [Configuração](#configuração)

## Requisitos de hardware

### Plataformas de robô suportadas
- **Unitree Go2**
- **Unitree Go2-W**
- **Unitree G1**
- **Tita**
- **Robôs customizados** - Siga o [Guia de Pacote de Robô Customizado](#criando-um-pacote-de-robô-customizado)

### Hardware necessário
- **Plataforma de robô**: um dos robôs suportados acima
- **Computador onboard**:
  - Nvidia Jetson Orin Series ou mais recente
- **Sensores**:
  - Câmeras Intel RealSense (para SLAM visual)
  - LiDAR (para SLAM baseado em LiDAR)
- **Rede**:
  - Conexão Ethernet com o robô
  - Adaptador Wi-Fi (para controle remoto)

## Início rápido

### Iniciar com Docker Compose

Para implantação em containers, rode estes comandos a partir da **raiz do repositório** (é lá que fica o
`docker-compose.yaml`):

```bash
# Sobe a stack do robô como o sistema faz no boot
sudo systemctl start botbrain.service

# Ou os mesmos serviços na mão
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# Um subconjunto, enquanto depura
docker compose up -d state_machine bringup

# Ver logs
docker compose logs -f bringup

# Parar
sudo systemctl stop botbrain.service
```

> ⚠️ **Aviso**
>
> **Sempre passe a lista de serviços.** O compose não declara `profiles`, então
> um `docker compose up -d` pelado sobe todos os 17 serviços — incluindo os
> templates `base` e `yolo_base`, os três builders, os containers de dev e os
> servidores web de desenvolvimento e de produção competindo pela mesma porta.

### Verificar se o sistema está rodando

O ROS roda dentro dos containers, não no host:

```bash
# Checar nós ativos
docker compose exec bringup bash -lc "ros2 node list"

# Checar tópicos
docker compose exec bringup bash -lc "ros2 topic list"
```

### Container de desenvolvimento

Se você quiser usar a mesma imagem Docker para desenvolvimento, sem criar um novo serviço, é possível rodar um container de dev interativo:

```bash
# Iniciar o container de dev
docker compose up dev -d

# Abrir um terminal interativo
docker compose exec dev bash
```

Quando o terminal interativo abrir, você pode usá-lo para criar, compilar e executar novas funcionalidades que ainda não estão integradas aos serviços Docker.

## Estrutura do repositório

```
botbrain_ws/
├── README.md                          # Este arquivo
├── robot_config.yaml                  # Arquivo principal de configuração
├── robot_select.sh                    # Lê o robot_model e faz source do setup do robô no boot
├── cyclonedds_config.xml              # Configuração do DDS (gerada pelo install.sh)
│
└── src/                               # Pacotes ROS 2
    │
    ├── Core System Packages
    │   ├── bot_bringup/               # Coordenação principal de launch e twist mux
    │   ├── bot_custom_interfaces/     # Mensagens, serviços e ações customizados
    │   └── bot_state_machine/         # Gerenciamento de ciclo de vida e estado
    │
    ├── Navigation & Localization
    │   ├── bot_localization/          # SLAM RTABMap (visual e LiDAR)
    │   └── bot_navigation/            # Stack de navegação Nav2
    │
    ├── Perception
    │   └── bot_yolo/                  # Detecção de objetos YOLO
    │
    ├── Monitoring
    │   └── bot_jetson_stats/          # Monitoramento de hardware Jetson
    │
    └── Robot-Specific Packages
        ├── go2_pkg/                   # Interface de hardware Unitree Go2
        ├── go2w_pkg/                  # Interface de hardware Unitree Go2W
        ├── g1_pkg/                    # Interface de hardware Unitree G1
        ├── tita_pkg/                  # Interface de hardware Tita
        └── your_robot_pkg/            # Seu robô customizado (veja o guia abaixo)
```

## Criando um pacote de robô customizado

Para adicionar suporte a uma nova plataforma de robô, siga este guia usando [go2_pkg](../../../botbrain_ws/src/go2_pkg) como referência.

> ℹ️ **Observação**
>
> O pacote go2_pkg se comunica com o robô Unitree Go2 via tópicos ROS 2 (assinando tópicos ROS 2 nativos da Unitree e republicando em formato BotBrain). Seu pacote de robô customizado pode usar comunicação por tópicos, APIs diretas de hardware ou interfaces SDK, dependendo da arquitetura do seu robô. A ideia é criar uma interface padrão entre os pacotes do botbrain_ws e o robô.

### Estrutura de pacote obrigatória

Seu pacote de robô customizado deve seguir esta convenção de nomes para funcionar com todos os pacotes: `{robot_model}_pkg`

```
{robot_model}_pkg/
├── package.xml                        # Manifesto do pacote ROS 2
├── CMakeLists.txt                     # Configuração de build
├── README.md                          # Documentação do pacote
├── launch/
│   └── robot_interface.launch.py     # OBRIGATÓRIO: launch principal da interface
├── config/
│   └── nav2_params.yaml               # OBRIGATÓRIO: parâmetros de navegação
├── scripts/
│   └── robot_node.py                  # OBRIGATÓRIO (Python): o nó de interface de hardware
│                                      #   -- ou src/ + include/ se você escrever em C++
├── xacro/
│   └── robot.xacro                    # OBRIGATÓRIO: modelo do robô (ou urdf/robot.urdf)
├── maps/                              # OBRIGATÓRIO: onde os bancos RTAB-Map e
│                                      #   seus pares .pgm/.yaml são gravados
├── meshes/
│   └── *.dae, *.stl                   # Malhas visuais e de colisão
└── {robot_model}_setup.bash           # OBRIGATÓRIO: sourced a cada boot
```

### Guia passo a passo

#### 1. Criar um novo pacote ROS 2

Crie a estrutura do pacote usando as ferramentas ROS 2 (se você não tiver ROS 2 instalado no host, isso pode ser feito via dev container):

```bash
cd src/
ros2 pkg create {robot_model}_pkg --build-type ament_cmake --dependencies rclcpp rclpy 
cd {robot_model}_pkg
```

Crie os diretórios necessários:
```bash
mkdir -p launch config scripts xacro meshes maps
```

#### 2. Configurar package.xml

Edite `package.xml` e adicione as dependências necessárias:
- Adicione `bot_custom_interfaces` como dependência
- Atualize nome do pacote, versão, descrição e informações de mantenedor
- Garanta que todas as dependências de mensagens de sensores estejam incluídas

#### 3. Configurar CMakeLists.txt

Atualize a configuração de build para instalar todos os recursos do pacote:
- Instalar diretório de launch files
- Instalar diretório de config
- Instalar scripts como executáveis
- Instalar diretórios xacro, urdf e meshes

#### 4. Criar o launch file da interface de hardware

**CRÍTICO**: Crie `launch/robot_interface.launch.py` (nome exato obrigatório)

Este launch file deve:
- Iniciar sua interface de hardware como um `LifecycleNode` chamado `robot_node`, no namespace raiz
- Iniciar o `robot_state_publisher` com a descrição do seu robô
- Usar `LifecycleNode` de `launch_ros.actions`

Referência: veja [go2_pkg/launch/robot_interface.launch.py](../../../botbrain_ws/src/go2_pkg/launch/robot_interface.launch.py).

#### 5. Implementar o nó de interface de hardware

**Crie um único nó de ciclo de vida chamado `robot_node`** que tanto lê os dados
de sensores quanto aceita comandos. Os quatro robôs suportados seguem esse
formato — versões anteriores do BotBrain dividiam leitura e escrita em dois nós,
e essa divisão acabou.

Este nó de ciclo de vida deve:
- Inicializar como `LifecycleNode` com o nome `robot_node`
- Implementar os callbacks de ciclo de vida: `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`
- Em `on_configure`: criar publishers para odometria, IMU, joint states e bateria, e um subscriber para `cmd_vel_out`
- Em `on_activate`: iniciar o loop de leitura de dados e começar a encaminhar comandos de velocidade
- Em `on_deactivate`: enviar comando de parada (velocidade zero) e parar de publicar, mantendo as conexões abertas
- Em `on_cleanup`: fechar conexões de hardware e liberar recursos
- Opcional: implementar serviços específicos do robô (troca de modo, parada de emergência, luzes)

Publique no **namespace raiz** — `odom`, `imu/data`, `joint_states`, `battery` —
e deixe o `prefix`, se você suportá-lo, valer apenas para frame ids de TF. Tanto
o `bot_navigation` quanto o dashboard esperam os nomes sem prefixo.

Vale adicionar um watchdog de `cmd_vel`: se o `cmd_vel_out` ficar em silêncio
enquanto o robô se move, freie a base em vez de deixar o último comando valendo.
Os quatro pacotes in-tree fazem isso.

Referência: [tita_pkg/scripts/robot_node.py](../../../botbrain_ws/src/tita_pkg/scripts/robot_node.py)
para uma implementação completa em Python, ou `go2_pkg`, `go2w_pkg` e `g1_pkg`
para o equivalente em C++
([src/robot.cpp](../../../botbrain_ws/src/go2_pkg/src/robot.cpp) + [src/robot_node.cpp](../../../botbrain_ws/src/go2_pkg/src/robot_node.cpp)
+ [include/robot.hpp](../../../botbrain_ws/src/go2_pkg/include/robot.hpp)). As duas linguagens funcionam.

#### 6. Criar parâmetros de navegação

Crie `config/nav2_params.yaml` com as especificações do seu robô. Veja a [Documentação Nav2](https://docs.nav2.org/) como referência.

Você precisará adicionar um curinga nas seções de configuração de nós. Veja [go2_pkg/config/nav2_params.yaml](../../../botbrain_ws/src/go2_pkg/config/nav2_params.yaml).

#### 7. Criar descrição do robô (XACRO)

Crie `xacro/robot.xacro` (ou `urdf/robot.urdf`) com o modelo do seu robô:

Seu arquivo XACRO deve definir:
- `base_link` como o link principal do corpo do robô
- `interface_link` como a parte de interface entre robô e BotBrain
- Todas as juntas e links do robô (pernas, braços, etc.)
- Links de sensores (câmeras, LiDAR, IMU)
- Malhas visuais para visualização no RViz
- Malhas de colisão para navegação
- Limites e dinâmica de juntas
- Propriedades inerciais

Referência: veja [go2_pkg/xacro/robot.xacro](../../../botbrain_ws/src/go2_pkg/xacro/robot.xacro).

#### 8. Criar o script de setup

**CRÍTICO**: Crie o `{robot_model}_setup.bash` na raiz do seu pacote (nome exato
obrigatório).

A cada boot, o `botbrain_ws/robot_select.sh` lê o `robot_model` do
`robot_config.yaml`, monta o caminho
`src/{robot_model}_pkg/{robot_model}_setup.bash` e faz `source` nele. Esse é o
único gancho que você tem para preparar o host antes de qualquer container
subir, e é onde os pacotes in-tree configuram a interface ligada ao robô: leem o
`network_interface` do `robot_config.yaml` e, nos pacotes Unitree, dão a ela um
IP estático na sub-rede do robô via `nmcli`. O DDS dos containers já é
configurado pelo `docker-compose.yaml`.

**Se esse arquivo faltar, a stack ainda sobe, mas a interface não é
configurada** e o robô fica inalcançável. Não há erro além de uma linha de aviso
no log de boot, o que torna esse problema lento de diagnosticar. Se o seu robô
não precisa de nenhum setup no host, entregue o arquivo mesmo assim, vazio.

Referência: veja [go2_pkg/go2_setup.bash](../../../botbrain_ws/src/go2_pkg/go2_setup.bash).

#### 9. Configurar o workspace

Atualize o `robot_config.yaml` do workspace (pode ser feito a partir do install.sh):

```yaml
robot_configuration:
  robot_model: ""                      # Deve corresponder ao nome do pacote sem "_pkg"
  serial_number: ""                    # Número de série do robô (opcional)
  network_interface: ""                # Interface ligada ao robô
  default_map: "dummy.db"              # Banco de mapa em {robot_model}_pkg/maps/ (pode ser alterado depois)
  camera_serial_number:                # '' em um lado = sem câmera ali
    front: ''
    back: ''
```

Os seriais das câmeras são lidos daqui para **todos** os modelos de robô: o
`realsense.launch.py` sobe um driver para cada lado cujo serial estiver
preenchido.

**IMPORTANTE**: O campo `robot_model` deve corresponder ao nome do pacote **sem** o sufixo `_pkg`:
- Nome do pacote: `your_robot_pkg`
- robot_model: `your_robot`

#### 10. Compilar e testar

O install space do colcon é uma **cópia**, não um symlink: nada que você edita
em `src/` chega a um nó em execução enquanto o pacote não for recompilado.

De dentro do dev container (`docker compose up dev -d && docker compose exec dev bash`):

```bash
# Compilar seu pacote
cd /botbrain_ws
colcon build --packages-select your_robot_pkg

# Source do workspace
source install/setup.bash

# Testar a interface de hardware sozinha
ros2 launch your_robot_pkg robot_interface.launch.py

# Adicionar o twist_mux por cima (é só isso que o bringup.launch.py faz)
ros2 launch bot_bringup bringup.launch.py
```

O `bringup.launch.py` não é a stack inteira — ele sobe a sua interface de robô e
o `twist_mux`, nada mais. Localização, navegação, YOLO e o rosbridge ao qual o
dashboard se conecta são serviços compose separados; suba o sistema de verdade
com `sudo systemctl start botbrain.service`, ou na mão com a lista de serviços
do [Início Rápido](#início-rápido).

Ou de uma vez, a partir da raiz do repositório, sem abrir um shell:

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select your_robot_pkg"
sudo systemctl restart botbrain.service
```

Editar o `bot_custom_interfaces` invalida todo pacote que depende dele —
recompile todos com `docker compose up builder_base`, depois de acrescentar o
seu pacote à lista do `builder_base` no `docker-compose.yaml`.

### Pontos de integração do pacote

O sistema BotBrain encontrará e usará seu pacote automaticamente com base nestas convenções:

1. **Nome do pacote**: formato `{robot_model}_pkg`
2. **Launch file**: `launch/robot_interface.launch.py` (nome exato obrigatório)
3. **Configuração de navegação**: `config/nav2_params.yaml` (usado por bot_navigation)
4. **Arquivos de descrição**: `xacro/robot.xacro` ou `urdf/robot.urdf` — cada pacote de robô carrega o próprio modelo e sobe o `robot_state_publisher` a partir do seu `robot_interface.launch.py`
5. **Mapas**: `maps/` — o `bot_localization` resolve `src/{robot_model}_pkg/maps/` para o banco RTAB-Map nomeado pelo `default_map`, e grava o par `.pgm`/`.yaml` correspondente ao lado
6. **Script de setup**: `{robot_model}_setup.bash` na raiz do pacote, sourced pelo `robot_select.sh` a cada boot

### Tópicos obrigatórios que seu pacote deve fornecer

Para integração completa, sua interface de hardware deve publicar:

| Tópico | Tipo de mensagem | Descrição |
|-------|--------------|-------------|
| `odom` | nav_msgs/Odometry | Odometria do robô |
| `imu/data` | sensor_msgs/Imu | Dados de IMU |
| `joint_states` | sensor_msgs/JointState | Posições/velocidades das juntas |
| `battery` | sensor_msgs/BatteryState | Estado da bateria, exibido no dashboard |

Nenhuma taxa é obrigatória. Como referência, o `go2_pkg`, o `go2w_pkg` e o
`g1_pkg` publicam tudo isso a partir de um único timer de 20 Hz, enquanto o
`tita_pkg` republica cada mensagem conforme ela chega do robô. Use o que o seu
hardware sustentar — o Nav2 se importa com `odom` e TF serem contínuos, não com
uma frequência específica.

E assinar:

| Tópico | Tipo de mensagem | Descrição |
|-------|--------------|-------------|
| `cmd_vel_out` | geometry_msgs/Twist | Comandos de velocidade do twist_mux |

### Transformada obrigatória

Seu nó deve transmitir **`odom` → `base_link`**. O Nav2 não planeja sem ela, e o
`bot_localization` completa a cadeia publicando `map` → `odom` por cima. O
restante da árvore cinemática vem do `robot_state_publisher`, que o seu
`robot_interface.launch.py` sobe a partir da sua descrição.

Se o seu robô não tem fonte de posição absoluta, transmita a transformada mesmo
assim com o que você tiver, nem que seja posição zero e a orientação da IMU,
para o `base_link` ter um pai de onde pendurar.


## Visão geral dos pacotes

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">Pacotes core do sistema</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_bringup"><b>bot_bringup</b></a> - Coordenação principal de launch, multiplexador twist e orquestração do sistema · <a href="../../../botbrain_ws/src/bot_bringup/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_state_machine"><b>bot_state_machine</b></a> - Gerenciamento de ciclo de vida, coordenação de nós e controle de estado do sistema · <a href="../../../botbrain_ws/src/bot_state_machine/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_custom_interfaces"><b>bot_custom_interfaces</b></a> - Mensagens, serviços e ações ROS 2 customizadas · <a href="../../../botbrain_ws/src/bot_custom_interfaces/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Navegação e localização</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_localization"><b>bot_localization</b></a> - SLAM RTABMap com suporte a mapeamento visual e LiDAR · <a href="../../../botbrain_ws/src/bot_localization/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_navigation"><b>bot_navigation</b></a> - Stack de navegação Nav2 com configuração agnóstica · <a href="../../../botbrain_ws/src/bot_navigation/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">Percepção</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_yolo"><b>bot_yolo</b></a> - Detecção de objetos YOLO com aceleração TensorRT · <a href="../../../botbrain_ws/src/bot_yolo/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">Monitoramento</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_jetson_stats"><b>bot_jetson_stats</b></a> - Monitoramento de hardware Jetson (CPU, GPU, memória, temperaturas) e controle de Wi-Fi · <a href="../../../botbrain_ws/src/bot_jetson_stats/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td colspan="2" valign="top">
      <p align="center"><img src="../../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Pacotes específicos de robô</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/go2_pkg"><b>go2_pkg</b></a> - Interface e descrição do hardware Unitree Go2 · <a href="../../../botbrain_ws/src/go2_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/go2w_pkg"><b>go2w_pkg</b></a> - Interface e descrição do hardware Unitree Go2W · <a href="../../../botbrain_ws/src/go2w_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/g1_pkg"><b>g1_pkg</b></a> - Interface e descrição do hardware Unitree G1 · <a href="../../../botbrain_ws/src/g1_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/tita_pkg"><b>tita_pkg</b></a> - Interface e descrição do hardware Tita · <a href="../../../botbrain_ws/src/tita_pkg/README.md">README</a></li>
      </ul>
    </td>
  </tr>
</table>

## Serviços Docker

O workspace inclui múltiplos serviços Docker para implantação em containers:

A coluna "Sobe depois de" é a ordem em que esses serviços esperam subir, não algo
que o Docker imponha — o compose não declara nenhum `depends_on`, então iniciar
um serviço nunca inicia outro.

| Serviço | Descrição | Auto-start | Sobe depois de |
|---------|-------------|------------|--------------|
| `dev` | Container de desenvolvimento (interativo) | Não | - |
| `builder_base` | Compila os pacotes listados no `docker-compose.yaml` | Não | - |
| `state_machine` | Serviço de gerenciamento de ciclo de vida | Sim | - |
| `bringup` | Bringup principal do robô | Sim | state_machine |
| `rosbridge` | Ponte WebSocket à qual o dashboard se conecta | Sim | bringup |
| `localization` | Localização RTABMap | Sim | bringup |
| `navigation` | Servidores de navegação Nav2 | Sim | localization |
| `yolo` | Serviço de detecção de objetos | Sim | bringup |
| `jetson_stats` | Monitoramento de hardware Jetson | Sim | - |
| `builder_yolo` | Compila o pacote bot_yolo | Não | - |

### Uso do Docker

Todos estes rodam a partir da **raiz do repositório**:

```bash
# Sobe a stack do robô
sudo systemctl start botbrain.service

# Ou os mesmos serviços na mão — sempre com lista de serviços
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# Um serviço só. O compose não declara depends_on, então nada mais
# é iniciado junto
docker compose up -d navigation

# Ver logs
docker compose logs -f bringup

# Parar
sudo systemctl stop botbrain.service
```

Depois de mexer no código em `src/`, não há nada para o `docker compose build`
fazer — as imagens vêm do Docker Hub. Reconstrua o workspace:

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"
sudo systemctl restart botbrain.service
```

## Configuração

### Arquivo principal de configuração

O arquivo [robot_config.yaml](../../../botbrain_ws/robot_config.yaml) é o ponto central de configuração:

```yaml
robot_configuration:

  # Tipo de robô - determina qual pacote de hardware iniciar
  robot_model: ""                   # Opções: "go2", "go2w", "g1", "tita", "your_robot"

  # Número de série do robô (opcional)
  serial_number: ""

  # Interface de rede ligada ao robô
  network_interface: ""             # Exemplo: "eth0", "eno1"

  # Tita: namespace interno do robô Tita
  tita_namespace: ""                # Usado apenas quando robot_model: "tita"

  # Configuração de Wi-Fi
  wifi_interface: ""                # Nome da interface Wi-Fi (ex.: "wlan0")
  wifi_ssid: ""                     # SSID da rede Wi-Fi
  wifi_password: ""                 # Senha da rede Wi-Fi

  # Banco de dados de mapa padrão (em {robot_model}_pkg/maps/); pode ser alterado depois
  default_map: "dummy.db"
```

### Configuração de rede

O workspace usa CycloneDDS para comunicação ROS 2. Configuração em [cyclonedds_config.xml](../../../botbrain_ws/cyclonedds_config.xml).

O instalador gera esse arquivo a partir do `network_interface` do [robot_config.yaml](../../../botbrain_ws/robot_config.yaml); se mudar a interface depois, ajuste os dois.

### Serviço de autostart systemd

O arquivo [botbrain.service](../../../utils/systemd/botbrain.service) habilita inicialização automática no boot:

```bash
# Instalar serviço (feito pelo utils/install.sh)
sed "s|BOTBRAIN_WORKSPACE_PATH|$PWD|g" utils/systemd/botbrain.service | sudo tee /etc/systemd/system/botbrain.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable botbrain.service

# Controle manual
sudo systemctl start botbrain.service   # Iniciar agora
sudo systemctl stop botbrain.service    # Parar
sudo systemctl status botbrain.service  # Ver status

# Ver logs
journalctl -u botbrain.service -f
```

### Adicionando suporte para novos robôs

Veja o guia [Criando um pacote de robô customizado](#criando-um-pacote-de-robô-customizado). Contribuições que adicionam suporte a novas plataformas são muito bem-vindas!

---

<p align="center">Feito com 💜 no Brasil</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
