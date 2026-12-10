<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  Um Cérebro, qualquer Robô.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Next.js-15-black?logo=next.js" alt="Next.js 15">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Jetson-76B900?logo=nvidia" alt="Jetson">
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Website-000?logo=vercel&logoColor=white" alt="Website"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/-Discord-5865F2?logo=discord&logoColor=white" alt="Discord"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<p align="center">
  <a href="../../README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-green" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

# BotBrain Open Source (BBOSS) <img src="../images/brand/bot_eyes.png" alt="🤖" width="50" style="vertical-align: middle;">

BotBrain é um cérebro de código aberto para robôs: software e hardware modulares que, montados sobre um NVIDIA Jetson, permitem teleoperar, mapear, navegar de forma autônoma, detectar objetos com YOLO e monitorar robôs ROS 2 com pernas ou rodas, tudo a partir de um dashboard web. Tudo roda no próprio robô, sem depender de nuvem, e a carcaça e os suportes imprimíveis em 3D permitem instalar o BotBrain no seu robô sem complicações.

- **Robôs suportados:** Unitree Go2 e Go2-W, Unitree G1 e DirectDrive Tita, ou qualquer robô ROS 2 Humble com um [pacote próprio](../../botbrain_ws/README.md#creating-a-custom-robot-package)
- **Hardware de referência:** NVIDIA Jetson Orin Nano com JetPack 6.2 (também compatível com Orin AGX) e duas câmeras Intel RealSense D435i



<h2 align="center">✨ Recursos em Destaque</h2>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/dashboard_fleet.gif" alt="Dashboard e Controle de Frota" width="400"><br>
      <h3>Dashboard e Controle de Frota</h3>
      <p>Painel com o status da frota, estatísticas de uso e atalhos para as outras seções; na Frota, conecte, troque e cadastre robôs</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/cockpit.gif" alt="CockPit" width="400"><br>
      <h3>CockPit</h3>
      <p>Página de controle pronta com câmeras frontal e traseira (2D, profundidade e 3D), modelo 3D, mapa e navegação, além de controles rápidos</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/my_ui.gif" alt="Minha Interface" width="400"><br>
      <h3>Minha Interface</h3>
      <p>Monte seu próprio painel com widgets de câmera, mapa, modelo 3D, joystick, botões e dados do robô, arrastando e redimensionando à vontade</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/waypoints.gif" alt="Waypoints" width="400"><br>
      <h3>Waypoints</h3>
      <p>Crie rotas clicando no mapa para o robô percorrer de forma autônoma, além de locais e caminhos salvos</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/botbrain.gif" alt="Monitor do BotBrain" width="400"><br>
      <h3>Monitor do BotBrain</h3>
      <p>Acompanhe o Jetson: CPU/GPU/RAM, temperatura, energia e armazenamento, os nós da máquina de estados com diagnósticos e a conexão Wi-Fi</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/settings.gif" alt="Configurações" width="400"><br>
      <h3>Configurações</h3>
      <p>Escolha idioma, cor do tema e perfil de velocidade, e configure a IA e o mapeamento do gamepad</p>
    </td>
  </tr>
</table>

<p align="center">
  <img src="../../hardware/images/assembly.gif" alt="Montagem do BotBrain" width="600"><br>
  <h3 align="center">Hardware de Código Aberto</h3>
  <p>Rápido para imprimir em 3D, fácil de montar e projetado para encaixar em qualquer robô.
  Coloque seu robô funcionando com o BotBrain em menos de 30 minutos.</p>
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-Guia%20de%20montagem%20do%20hardware-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Guia de montagem do hardware do BotBrain"></a>
</p>


## Lista Completa de Recursos

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Suporte Multi-Robô</h3>
      <ul>
        <li><b>Unitree Go2 &amp; Go2-W</b> - Robôs quadrúpedes com interface de hardware e controle completos</li>
        <li><b>Unitree G1</b> - Humanoide com controle de locomoção e transições FSM</li>
        <li><b>DirectDrive Tita</b> - Bípede com rodas e controle completo</li>
        <li><b>Robôs personalizados</b> - Framework extensível para adicionar qualquer plataforma compatível com ROS2</li>
        <li><b>Com pernas e rodas</b> - Arquitetura suporta ambos os tipos de locomoção</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/hardware.png" alt="" width="56"></p>
      <h3 align="center">Hardware e Sensores</h3>
      <ul>
        <li><b>Carcaça imprimível em 3D</b> - Design de encaixe com adaptadores de montagem específicos para cada robô (Go2, G1 e Direct drive Tita)</li>
        <li><b>Intel RealSense D435i</b> - Suporte a duas câmeras para visualização e SLAM/Navegação</li>
        <li><b>IMU e odometria</b> - Estimativa de pose em tempo real de todas as plataformas suportadas</li>
        <li><b>Monitoramento de bateria</b> - Carga, tensão, corrente e alerta de bateria baixa</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">IA e Percepção</h3>
      <ul>
        <li><b>Detecção de objetos YOLO26</b> - Mais de 80 classes, otimizado com TensorRT, rastreamento em tempo real no BotBrain</li>
        <li><b>Histórico de detecções</b> - Página com as detecções do YOLO e as imagens de cada uma</li>
        <li><b>Agente de chat com IA</b> - Converse com o robô em linguagem natural; o agente consulta e comanda o robô usando a sua chave Anthropic, OpenAI ou Gemini</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Navegação Autônoma</h3>
      <ul>
        <li><b>RTABMap SLAM</b> - Mapeamento visual com uma ou duas câmeras RealSense D435i, ou por LiDAR Livox MID360 no G1</li>
        <li><b>Integração Nav2</b> - Planejamento de trajetória, desvio de obstáculos dinâmicos, comportamentos de recuperação</li>
        <li><b>Planejamento de missões</b> - Crie e execute patrulhas autônomas com múltiplos waypoints</li>
        <li><b>Navegação por clique</b> - Defina destinos diretamente na interface do mapa</li>
        <li><b>Gerenciamento de mapas</b> - Mapeie, retome um mapeamento, salve, carregue, defina o mapa padrão e a posição inicial e avalie a qualidade do mapa</li>
        <li><b>Edição de mapas</b> - Limpe um mapa no navegador e grave de volta no robô, com um backup de um nível para reverter</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">Orquestração do Sistema</h3>
      <ul>
        <li><b>Gerenciamento de ciclo de vida</b> - Inicialização/desligamento coordenado de nós com ordenação de dependências</li>
        <li><b>Máquina de estados</b> - Estados do sistema com liga/desliga automático</li>
        <li><b>Controle de velocidade por prioridade</b> - Arbitragem de comandos por prioridade (gamepad &gt; joystick virtual &gt; navegação)</li>
        <li><b>Interruptor de segurança</b> - Trava de segurança por software para todos os comandos de movimento</li>
        <li><b>Parada de emergência</b> - Sequência abrangente de e-stop</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/controls.png" alt="" width="56"></p>
      <h3 align="center">Interfaces de Controle</h3>
      <ul>
        <li><b>CockPit</b> - Página de controle pré-configurada com câmeras, modelo 3D, mapa e ações rápidas</li>
        <li><b>Minha Interface</b> - Dashboard personalizável com arrastar e soltar e widgets redimensionáveis</li>
        <li><b>Joysticks virtuais</b> - Controle de duplo stick por toque/mouse com ajuste de velocidade</li>
        <li><b>Suporte a gamepad</b> - Qualquer gamepad compatível com o navegador, com mapeamento de botões e ações personalizável</li>
        <li><b>Controle por teclado</b> - Controles WASD</li>
        <li><b>Perfis de velocidade</b> - Múltiplas predefinições de velocidade para diferentes modos operacionais (Iniciante, Normal e modo Insano)</li>
        <li><b>Ações do robô</b> - Levantar/deitar, sentar, gestos, travar/destravar, luzes, transições de modo</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/camera.png" alt="" width="56"></p>
      <h3 align="center">Câmera e Vídeo</h3>
      <ul>
        <li><b>Streaming multi-câmera</b> - Descoberta dinâmica para tópicos de câmera frontal, traseira e personalizados</li>
        <li><b>Gravação no navegador</b> - Grave vídeo das câmeras e salve na pasta de downloads</li>
        <li><b>Visualização 3D</b> - Modelo do robô baseado em URDF com sobreposição de varredura laser e caminho de navegação</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">Monitoramento do Sistema</h3>
      <ul>
        <li><b>Estatísticas Jetson</b> - Modelo da placa, versão do JetPack, modo de energia, tempo de atividade</li>
        <li><b>Monitoramento de CPU/GPU</b> - Uso por núcleo, frequência, memória, limitação térmica</li>
        <li><b>Rastreamento de energia</b> - Potência atual e média por trilho</li>
        <li><b>Temperaturas e ventiladores</b> - Temperaturas de CPU/GPU/SOC com status do ventilador</li>
        <li><b>Armazenamento e memória</b> - Alertas de uso de disco, monitoramento de RAM/swap</li>
        <li><b>Reinício do sistema</b> - Reinicie o BotBrain pela página de saúde</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/network.png" alt="" width="56"></p>
      <h3 align="center">Rede e Frota</h3>
      <ul>
        <li><b>Painel de controle Wi-Fi</b> - Varredura de redes, troca e monitoramento de sinal</li>
        <li><b>Modos de conexão</b> - Wi-Fi, 4G e hotspot, com medição de latência</li>
        <li><b>Frota</b> - Cadastre vários robôs, veja quais estão online e alterne entre eles</li>
        <li><b>Diagnósticos</b> - Saúde dos nós, logs de erro/aviso, visualização da máquina de estados</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/customization.png" alt="" width="56"></p>
      <h3 align="center">Personalização e UX</h3>
      <ul>
        <li><b>Temas claro/escuro</b> - Cores de destaque personalizadas, preferências persistentes</li>
        <li><b>Layouts responsivos</b> - Mobile, tablet e desktop com suporte a toque</li>
        <li><b>Perfil do usuário</b> - Cor do tema e perfil de velocidade, salvos no Supabase</li>
        <li><b>Multi-idioma</b> - Interface em inglês, português, espanhol, francês e chinês</li>
        <li><b>Registro de auditoria</b> - Histórico de eventos pesquisável em 10 categorias com exportação CSV</li>
        <li><b>Análise de atividade</b> - Mapas de calor de uso e rastreamento de utilização do robô</li>
      </ul>
    </td>
  </tr>
</table>

## Índice

- [Lista Completa de Recursos](#lista-completa-de-recursos)
- [Visão Geral](#visão-geral)
- [Estrutura do Projeto](#estrutura-do-projeto)
- [Requisitos](#requisitos)
- [Instalação](#instalação)
  - [Configuração do Hardware](#1-configuração-do-hardware)
  - [Configuração do Software](#2-configuração-do-software)
  - [Depois do Reboot](#3-depois-do-reboot)
- [Desenvolvimento Frontend](#desenvolvimento-frontend)
- [Configuração](#configuração)
- [Desenvolvimento](#desenvolvimento)
- [Desinstalando e resetando](#desinstalando-e-resetando)
- [Robôs Personalizados](#adicionar-suporte-para-outros-robôs--robôs-personalizados)
- [Solução de Problemas](#solução-de-problemas)
- [Contribuindo](#contribuindo)
- [Sobre a BotBot](#sobre-a-botbot)
- [BotBrain Pro](#botbrain-pro)
- [Segurança](#segurança)
- [Bibliotecas de Terceiros](#bibliotecas-de-terceiros)
- [Licença](#licença)

## Visão Geral

O BotBrain consiste em três componentes principais:

### Hardware
Uma carcaça imprimível em 3D com suportes internos projetados para abrigar uma placa NVIDIA Jetson e duas câmeras Intel RealSense D435i. O design modular permite que você conecte o BotBrain a várias plataformas de robôs sem fabricação personalizada.

### Frontend
Um dashboard web Next.js 15 construído com React 19 e TypeScript. Ele fornece controle do robô em tempo real, streaming de câmera, visualização de mapa, planejamento de missões, monitoramento do sistema e gerenciamento de frota—tudo acessível a partir de qualquer navegador na sua rede.

### Robô (Workspace ROS2)
Uma coleção de pacotes ROS2 Humble que gerenciam:
- **Bringup e Orquestração** (`bot_bringup`) - Lançamento e coordenação do sistema
- **Localização** (`bot_localization`) - SLAM baseado em RTABMap para mapeamento e posicionamento
- **Navegação** (`bot_navigation`) - Integração Nav2 para movimento autônomo
- **Percepção** (`bot_yolo`) - Detecção de objetos YOLO26
- **Drivers de Robô** - Pacotes específicos de plataforma para Unitree Go2, Go2-W e G1, DirectDrive Tita e robôs personalizados

<p align="center">
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-Junte--se%20%C3%A0%20comunidade-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Junte-se ao nosso servidor Discord para discussões sobre o BotBrain e Robótica"></a>
</p>

---

## Estrutura do Projeto

```
BotBrain/
├── docker-compose.yaml # Todos os grupos de nós ROS + o servidor web
├── frontend/          # Dashboard web Next.js 15 (React 19, TypeScript)
├── botbrain_ws/       # Workspace ROS 2 Humble
│   ├── robot_config.yaml         # Criado pelo instalador: modelo do robô, interfaces, câmeras, Wi-Fi
│   └── src/
│       ├── bot_bringup/          # Lançamento principal e orquestração do sistema
│       ├── bot_custom_interfaces/# Mensagens, serviços e ações ROS 2 personalizados
│       ├── bot_jetson_stats/     # Monitoramento de hardware Jetson
│       ├── bot_localization/     # SLAM RTABMap
│       ├── bot_navigation/       # Navegação autônoma Nav2
│       ├── bot_state_machine/    # Gerenciamento de ciclo de vida e estados
│       ├── bot_yolo/             # Detecção de objetos YOLO26
│       ├── g1_pkg/               # Suporte Unitree G1
│       ├── go2_pkg/              # Suporte Unitree Go2
│       ├── go2w_pkg/             # Suporte Unitree Go2W
│       └── tita_pkg/             # Suporte ao robô DirectDrive Tita
├── supabase/          # Stack Supabase self-hosted (banco, storage e API)
├── utils/             # get-botbrain.sh, install.sh, link_robot.sh; systemd/ (units) e templates/ (configs)
├── hardware/          # Carcaça imprimível em 3D (STL/STEP/3MF)
└── docs/              # Documentação
```

Os modelos URDF/XACRO ficam dentro de cada pacote de robô (`{robot_model}_pkg`),
não em um pacote de descrição compartilhado.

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
| **Computação** | NVIDIA Jetson Orin Nano (também compatível com Orin AGX) |
| **Câmeras** | 2x Intel RealSense D435i |
| **Robô** | Robô ROS2 Humble ou Unitree Go2 e Go2-W, Unitree G1, Direct Drive Tita, ou [robô personalizado](../../botbrain_ws/README.md#creating-a-custom-robot-package) |
| **Rede** | Conexão Ethernet ou WiFi |

</td>
    <td valign="top">

| Componente | Requisito |
|-----------|-------------|
| **SO** | JetPack 6.2 (Ubuntu 22.04) recomendado |
| **Container** | Docker & Docker Compose, com o runtime NVIDIA (NVIDIA Container Toolkit do JetPack) |
| **Node.js** | v20+ (apenas para desenvolvimento frontend local) |

</td>
  </tr>
</table>

---

## Instalação

O BotBrain tem dois componentes principais: **hardware** (carcaça impressa em 3D e componentes internos) e **software** (aplicação web frontend e workspace ROS2).

### 1. Configuração do Hardware

Imprima a carcaça em 3D e monte os componentes eletrônicos.

**Peças Principais:** Impressora 3D, filamento PLA, NVIDIA Jetson, 2x RealSense D435i, conversor de tensão.

> **[Guia de Montagem do Hardware](hardware/README_pt.md)** - Instruções detalhadas sobre como construir seu BotBrain
>
> **[Vídeo Completo de Montagem](https://youtu.be/K1lyTW0uXOc)** - Passo a passo completo em vídeo do processo de montagem do BotBrain

### 2. Configuração do Software

> **[Guia de Instalação](../installation-guide.md)** - Primeira vez com o BotBrain? Este guia percorre cada tela do instalador, explica o que cada campo está pedindo e onde encontrar a resposta, além de listar os erros mais comuns e como resolvê-los. Os dois caminhos de instalação abaixo abrem o mesmo assistente.

**Sistema Operacional:**
- **NVIDIA JetPack 6.2** (recomendado)
- Outras distribuições Linux podem funcionar, mas não são oficialmente suportadas

#### Instalação Rápida (recomendada)

Rode este único comando no computador do robô:

```bash
curl -fsSL https://raw.githubusercontent.com/botbotrobotics/BotBrain/main/utils/get-botbrain.sh | bash
```

Ele primeiro instala as dependências básicas e o Docker (com o runtime da NVIDIA), depois clona o
repositório do BotBrain (em `~/BotBrain`) e abre o assistente interativo de
configuração, onde você escolhe o modelo do robô, a rede Wi-Fi, o backend e as
câmeras (as interfaces de rede são detectadas automaticamente). Depois que você confirma, ele baixa as imagens dos containers, instala os
serviços systemd, sobe um backend [Supabase](https://supabase.com/docs/guides/self-hosting)
local para o dashboard web (todas as chaves e senhas geradas automaticamente) e
compila o workspace ROS e o frontend.

Opções: `--dir <caminho>` para instalar em outro lugar, `--branch <nome>` para
outro branch, `--no-run` para baixar sem abrir o assistente.

Quando o assistente terminar, reinicie o sistema:

```bash
sudo reboot
```

#### Instalação Manual (alternativa)

Se você preferir inspecionar cada passo:

1. Instale o Docker Engine + o plugin compose — veja o
   [guia oficial de instalação do Docker](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository)
   e os [passos pós-instalação](https://docs.docker.com/engine/install/linux-postinstall/)
   para rodar o Docker sem sudo. Depois registre nele o runtime NVIDIA, que os
   containers usam:

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

2. Clone o repositório e rode o instalador:

```bash
git clone https://github.com/botbotrobotics/BotBrain.git
cd BotBrain
sudo ./utils/install.sh
```

   Isso abre o mesmo assistente de configuração da instalação rápida — veja o
   [Guia de Instalação](../installation-guide.md) para um passo a passo de
   cada tela.

3. Reinicie o sistema:

```bash
sudo reboot
```

> ⚠️ **Aviso**
>
> **Uma instalação por máquina.** Os dois caminhos escrevem os mesmos units
> systemd e os nomes dos containers são fixos, então um segundo checkout
> na mesma placa assume o lugar do primeiro em vez de rodar ao lado dele.
> Instalar de novo em outro diretório reaponta `botbrain.service`,
> `web_server.service`, `supabase.service`, `clock_guard.service` e
> `clock_save.service` para o novo local, e o banco de
> dados (um bind mount dentro do checkout) é substituído por um vazio. Para
> mover uma instalação, desinstale primeiro — veja
> [Desinstalando e resetando](#desinstalando-e-resetando).

#### Sobre o backend Supabase

O dashboard web usa Supabase como banco de dados e armazenamento de arquivos. O
instalador sobe uma instância **local, self-hosted**, automaticamente — nenhuma
conta na nuvem é necessária. Ela roda como `supabase.service`, ao lado dos
outros serviços do BotBrain:

```bash
sudo systemctl start|stop supabase.service   # gerenciar o backend
sh supabase/run.sh secrets                   # ver as chaves/senhas geradas
```

> **[supabase/README.md](../../supabase/README.md)** - Detalhes, manutenção e instruções de reset

> 🛑 **Cuidado**
>
> **Sem login.** O dashboard roda como um usuário local único, sem senha, e por
> isso a chave anon dá acesso total ao banco. Mantenha o robô numa rede confiável
> e nunca exponha as portas do Supabase para a internet — veja o
> [modelo de segurança](../../supabase/README.md#security-model-one-local-user-no-rls).

### 3. Depois do Reboot

Qualquer que tenha sido o caminho, o sistema agora sobe automaticamente, em cada
boot, os containers Docker de todos os nós ROS2, do servidor web e do Supabase.

#### Acesse a Interface Web

| Método de Acesso | URL |
|---------------|-----|
| Mesmo computador | `http://localhost` |
| Acesso pela rede | `http://<JETSON_IP>` |

Encontre o endereço IP do seu Jetson:
```bash
hostname -I
```

> ℹ️ **Observação**
>
> Certifique-se de que ambos os dispositivos estão na mesma rede e que a porta 80 não está bloqueada por um firewall.


#### Vinculação do robô

Não há conta para criar: o dashboard roda como um usuário local único. No
primeiro boot depois da instalação, o robô aparece sozinho na página **Frota** do
dashboard, com o nome do modelo, pronto para conectar de qualquer aparelho da rede.
Nesse mesmo boot, ele emite sozinho a chave que o bot_yolo
usa para enviar suas detecções e a escreve num bloco gerenciado no `.env` (que é
gitignored e nunca commitado — seus próprios valores nesse arquivo são
preservados). É autocurável: resete o banco e o próximo boot emite uma chave
nova.

Para vincular na hora, sem esperar um reboot:

```bash
sudo ./utils/link_robot.sh
```

Até a vinculação, o YOLO funciona normalmente e apenas não envia nada. Verifique
com:

```bash
docker logs yolo 2>&1 | grep "Supabase configured"
```

---

## Desenvolvimento Frontend

O dashboard fica em `frontend/` (Next.js 15). O servidor de desenvolvimento precisa de um backend Supabase do BotBrain respondendo **na mesma máquina**: no navegador, o host da URL do Supabase é sempre trocado pelo da barra de endereço, e só a porta vem da configuração.

### No robô

O serviço `web_server_dev` roda `npm run dev` com o mesmo `.env` da raiz do dashboard de produção, na mesma porta:

```bash
sudo systemctl stop web_server.service   # libera a porta do dashboard
docker compose up web_server_dev
```

Ele grava no mesmo `frontend/.next` do build de produção. Para voltar ao dashboard normal, reconstrua antes de subir o serviço de novo:

```bash
docker compose up web_server_builder
sudo systemctl start web_server.service
```

### Na sua máquina

Suba o backend localmente ([supabase/README.md](../../supabase/README.md#setup)) e então:

```bash
cd frontend
cp .env.example .env.local   # URL e chave anon: `sh supabase/run.sh secrets`, a partir da raiz
npm install
npm run dev
```

As variáveis estão documentadas no próprio `frontend/.env.example`. O `.env.local` vale só para esse caso: o dashboard containerizado o ignora e lê o `.env` da raiz, gerado pelo `utils/install.sh`.

Antes de abrir um PR, rode `npm run lint` e `npm run build`.

---

## Configuração

### Configuração do Robô

O instalador cria o `botbrain_ws/robot_config.yaml` a partir do modelo [`utils/templates/robot_config.yaml`](../../utils/templates/robot_config.yaml) e o preenche; edite-o para mudar algo depois:

```yaml
robot_configuration:
  robot_model: ""                  # go2, go2w, g1, tita ou o nome do seu pacote personalizado
  serial_number: ""                # Identificador deste BotBrain (opcional)
  network_interface: ""            # Interface ligada ao robô: recebe IP estático e é usada pelo DDS
  tita_namespace: ""               # Só para o Tita
  wifi_interface: ""               # Interface Wi-Fi controlada pelo painel de Wi-Fi do dashboard
  wifi_ssid: ""
  wifi_password: ""
  default_map: "dummy.db"          # Mapa carregado no boot, em {robot_model}_pkg/maps/
  camera_serial_number:
    front: ''                      # Serial da câmera frontal (vazio = câmera desligada)
    back: ''                       # Serial da câmera traseira
```

Depois de editar, reinicie a stack: `sudo systemctl restart botbrain.service`. Se
mudar a `network_interface`, ajuste também `botbrain_ws/cyclonedds_config.xml`,
que o instalador gera a partir dela.

### Configuração de Câmeras

**go2 / go2w** — os números de série das câmeras ficam no `robot_config.yaml` do workspace, sob `camera_serial_number` (`front`/`back`); uma câmera só é iniciada se o serial estiver presente. As transformações de montagem (TFs) são juntas fixas na descrição do robô (`{robot_model}_pkg` xacro/urdf).

**tita** — igual ao caso acima: os seriais vão no `robot_config.yaml`. Os
costmaps do Tita são construídos a partir de `front_camera/scan` e
`back_camera/scan`, então as câmeras dele são o sensor primário de obstáculo, não
um acessório.

**g1** — as câmeras são **opcionais e não vêm habilitadas**. O G1 mapeia e navega
com o lidar MID360, então nenhuma câmera participa do mapeamento ou da navegação;
elas servem só para visualização no dashboard. Recomendamos usar a câmera da cabeça
do robô: desconecte-a do Jetson do G1, conecte-a à porta USB-C do Jetson do BotBrain
e coloque o serial dela em `front`. O BotBrain ativa no máximo duas câmeras (`front`
e `back`), então a da cabeça ocupa uma dessas vagas.

A junta `d435_joint` comentada em `botbrain_ws/src/g1_pkg/xacro/robot.xacro` é a
transformada da câmera da cabeça, medida no torso.

Encontre os números de série das suas câmeras:
```bash
rs-enumerate-devices | grep "Serial Number"
```

---

## Desenvolvimento

### Gerenciando os serviços

O BotBrain roda como três units systemd, e eles são a forma suportada de subir e
derrubar a stack:

```bash
sudo systemctl restart botbrain.service     # todos os containers de nós ROS
sudo systemctl restart supabase.service     # banco, auth, storage
sudo systemctl status botbrain.service      # está no ar?
journalctl -u botbrain.service -b           # logs do boot
```

### Reconstruindo após uma alteração de código

O install space do colcon é uma **cópia**, não um symlink. Nada que você editar
em `botbrain_ws/src/` chega aos nós em execução até reconstruir e reiniciar o
container que os hospeda:

```bash
# Um pacote (use yolo_base em vez de base para o bot_yolo)
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"

# Tudo, do jeito que o instalador faz
docker compose up builder_base builder_yolo

# Depois reinicie a stack do robô para os nós pegarem o novo build
sudo systemctl restart botbrain.service
```

Alterar o `bot_custom_interfaces` gera efeito cascata: todo pacote que depende
dele precisa ser reconstruído, então rode o `builder_base` completo nesse caso.
Se você **removeu** uma mensagem ou um serviço, apague antes o build desse pacote.
O build incremental mantém o código gerado do tipo removido e quebra o type
support Python de todos os nós em Python:

```bash
docker compose run --rm --no-deps base bash -lc "rm -rf /botbrain_ws/build/bot_custom_interfaces /botbrain_ws/install/bot_custom_interfaces"
```

O frontend segue a mesma regra — o container de produção serve um build, então
reconstrua e recrie o servidor depois de mexer em `frontend/`:

```bash
docker compose up web_server_builder
docker compose up -d --force-recreate web_server_prod
```

### Containers de desenvolvimento

O `docker-compose.yaml` traz dois shells descartáveis que montam o workspace e
entram na mesma rede DDS, úteis para rodar nós na mão:

```bash
# Imagem base ROS
docker compose up dev -d
docker compose exec dev bash

# A imagem do YOLO (TensorRT, ultralytics)
docker compose up dev_yolo -d
docker compose exec dev_yolo bash
```

Esses containers só abrem um shell e podem rodar junto com a stack. Se você for
lançar à mão um nó que a stack já roda (o mesmo nome de nó, ou a mesma câmera),
pare a stack antes (`sudo systemctl stop botbrain.service`) para os dois não
disputarem o nó.

---

## Desinstalando e resetando

Para remover o BotBrain, ou mover uma instalação para outro diretório:

```bash
# 1. Pare e desabilite os serviços
sudo systemctl disable --now botbrain.service web_server.service supabase.service \
    clock_guard.service clock_save.timer
sudo rm /etc/systemd/system/{botbrain,web_server,supabase,clock_guard,clock_save}.service \
    /etc/systemd/system/clock_save.timer
sudo systemctl daemon-reload
sudo systemctl start systemd-timesyncd        # o clock guard o para a cada boot
sudo rm -rf /var/lib/botbrain                 # a última hora salva pelo clock guard

# 2. Remova os containers (a partir do diretório de instalação)
docker compose down --remove-orphans
(cd supabase && docker compose down)

# 3. Opcional: apague o banco e os ~55 GB de imagens
sudo rm -rf supabase/volumes/db/data          # apaga todos os dados
docker image rm botbotrobotics/botbrain:base botbotrobotics/botbrain:yolo
```

Para resetar só o backend, mantendo a instalação, veja
[supabase/README.md](../../supabase/README.md#resetting). Depois de apagar o banco, o
próximo boot emite uma nova chave do robô automaticamente.

---

## Adicionar Suporte para Outros Robôs / Robôs Personalizados

Para adicionar suporte para uma nova plataforma de robô ao BotBrain:

1. **Backend/Stack ROS2**: Siga o guia completo [Criando um Pacote de Robô Personalizado](../../botbrain_ws/README.md#creating-a-custom-robot-package)
2. **Frontend**: os perfis de robô são código. Crie `frontend/src/config/robot-profiles/profiles/<id>.ts`, registre-o em `index.ts` e em `model-slug-map.ts` (na mesma pasta), coloque o URDF e as malhas em `frontend/public/robot-models/<nome>/` e inclua o modelo em `frontend/src/components/robot-3d-viewer.tsx`

---

## Solução de Problemas

### Conexão WebSocket Falhou
O rosbridge roda no próprio container, não dentro do `bringup`.
- Verifique se o container está de pé: `docker compose ps rosbridge`
- Veja os logs dele: `docker compose logs -f rosbridge`
- Verifique se o nó está em execução: `docker compose exec rosbridge bash -lc "ros2 node list | grep rosbridge"`
- Verifique se o firewall permite a porta 9090: `sudo ufw allow 9090`
- Certifique-se de que o IP está correto nas configurações de conexão do robô na interface

### Câmera Não Detectada
- Liste as câmeras conectadas: `rs-enumerate-devices`
- Verifique as conexões USB e certifique-se de que as câmeras têm energia
- Verifique os seriais das câmeras em `camera_serial_number`, no `robot_config.yaml` (vale para todos os modelos)
- Verifique as permissões USB: `sudo usermod -a -G video $USER`

### Problemas com Docker
- Certifique-se de que o Docker roda sem sudo (veja instruções de instalação)
- Verifique se o runtime NVIDIA está registrado — todo serviço do
  `docker-compose.yaml` exige `runtime: nvidia`:
  ```bash
  docker info --format '{{json .Runtimes}}' | grep -o nvidia
  ```
  No Jetson não existe `nvidia-smi`; use `jtop` ou `tegrastats` no host para
  acompanhar a GPU.
- Veja os logs do container: `docker compose logs -f bringup`

### Um Nó Não Sobe Depois de Recriar o Container
A maioria dos nós do BotBrain são **LifecycleNodes** do ROS 2 e nada os
transiciona sozinho — o `bot_state_machine` os dirige a partir de comandos do
dashboard. Um container recém-recriado fica em `unconfigured` até alguém o
ativar, e um nó travado bloqueia tudo que depende dele.

```bash
ros2 lifecycle get /<nome_do_no>            # ver o estado atual
ros2 lifecycle set /<nome_do_no> configure  # transicionar na mão
```

A página Health do dashboard mostra e controla a cadeia inteira.

### Minha Alteração num Pacote ROS Não Faz Efeito
O install space do colcon é uma **cópia**, não um symlink: editar qualquer coisa
em `botbrain_ws/src/` não muda nada até você reconstruir. Veja
[Reconstruindo após uma alteração de código](#reconstruindo-após-uma-alteração-de-código).

### Frontend Não Carrega
- Verifique a URL e a chave anon do Supabase. No dashboard containerizado elas
  ficam no `.env` da **raiz do repositório**; para `npm run dev`, no
  `frontend/.env.local`
- Verifique o console do navegador para erros
- Se estiver usando `npm run dev`, confirme que o Node.js é v20 ou mais recente: `node --version`

### Robô Não Se Move
- Verifique se o twist_mux está publicando: `docker compose exec bringup bash -lc "ros2 topic echo /cmd_vel_out"`
- Verifique se a interface de hardware do robô está ativa: `docker compose exec bringup bash -lc "ros2 lifecycle get /robot_node"`
- Verifique se a parada de emergência está acionada na interface

### Precisa de Mais Ajuda?
Junte-se à nossa [comunidade no Discord](https://discord.gg/CrTbJzxXes) para suporte em tempo real e discussões com a comunidade BotBrain.

---

## Contribuindo

Aceitamos contribuições! Seja corrigindo bugs, adicionando recursos, melhorando documentação ou adicionando suporte para novos robôs, sua ajuda é apreciada. Se você pode tornar o BotBrain melhor ou mais rápido, traga sua contribuição.

Junte-se ao nosso [servidor Discord](https://discord.gg/CrTbJzxXes) para discutir ideias, obter ajuda ou coordenar com outros contribuidores.

### Fluxo de Desenvolvimento

1. **Faça um Fork do Repositório**
   ```bash
   # Faça o fork pela interface do GitHub e clone o seu fork
   git clone https://github.com/<seu-usuario>/BotBrain.git
   cd BotBrain
   ```

2. **Crie uma Branch de Feature**
   ```bash
   git checkout -b feature/your-amazing-feature
   ```

3. **Faça Suas Alterações**
   - Adicione testes para novas funcionalidades
   - Atualize os arquivos README relevantes
   - Certifique-se de que todos os pacotes compilam com sucesso
   - Siga os padrões de codificação ROS 2

4. **Teste Completamente**

5. **Faça Commit das Suas Alterações**
   ```bash
   git add .
   git commit -m "Add feature: brief description of changes"
   ```

6. **Envie para Seu Fork**
   ```bash
   git push origin feature/your-amazing-feature
   ```

7. **Envie um Pull Request**
   - Forneça uma descrição clara das suas alterações
   - Referencie quaisquer issues relacionadas
   - Inclua screenshots ou vídeos para alterações de UI/comportamento

---

## Sobre a BotBot

<p align="center">
  <a href="https://www.botbot.bot/pt/aboutus/"><img src="../images/brand/botbot_logo.png" alt="BotBot" width="200"></a>
</p>

A BotBot transforma robôs em sistemas que trabalham: desenvolvemos o hardware, o software e as integrações que ajudam organizações a colocar robôs em operação. Somos uma integradora independente, sem vínculo com fabricantes, com escritórios e equipes de engenharia em São Paulo (Brasil) e Lisboa (Portugal). Este repositório é o BotBrain Open Source, a versão gratuita e de código aberto. Para uso profissional, a BotBot oferece o BotBrain Pro e acessórios como a CamCam, o Payload de Entrega e a BotNet.

<p align="center">
  <a href="https://www.botbot.bot/pt/"><img src="https://img.shields.io/badge/Site-botbot.bot-821DB7?style=for-the-badge" alt="Site"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/LinkedIn-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/YouTube-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="YouTube"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Discord"></a>
</p>

---

## BotBrain Pro

<p align="center">
  <a href="https://www.youtube.com/watch?v=RvX8-R4WAJE">
    <img src="https://img.youtube.com/vi/RvX8-R4WAJE/maxresdefault.jpg" alt="Vídeo do BotBrain Pro" width="600">
  </a>
  <br>
  <em>▶ Assista ao vídeo no YouTube</em>
</p>

O BotBrain mais poderoso. O Pro faz tudo o que a versão Open Source faz e acrescenta o que equipes e empresas precisam em implantações profissionais: até 275 TOPS de IA na borda (Jetson AGX Orin 64 GB), LiDAR L2, duas RealSense D455 e GPS RTK com precisão de centímetros, conectividade 4G/5G, Wi-Fi 6 e HaLow, apps nativos para iOS, Android, Windows e macOS e modelos de IA sob medida. Funciona com payloads como a CamCam (RGB + térmica), o Payload de Entrega e a BotNet, com configuração, manutenção e suporte dedicado da BotBot.

<p align="center">
  <a href="https://www.botbot.bot/pt/products/botbrain-pro/"><img src="https://img.shields.io/badge/Saiba%20mais-BotBrain%20Pro-2a1745?style=for-the-badge" alt="Saiba mais"></a>
  <a href="https://www.botbot.bot/testdrive"><img src="https://img.shields.io/badge/Agende%20seu-test%20drive-8A2BE2?style=for-the-badge" alt="Agende seu test drive"></a>
</p>

---

## Segurança

Robôs podem machucar pessoas e a si mesmos quando operados incorretamente ou durante o desenvolvimento. Por favor, observe estas práticas de segurança:

- **Use um E-stop físico** - Nunca confie apenas em paradas por software
- **Rotacione chaves de API** se vazarem
- **Teste alterações primeiro com o robô suspenso ou em área isolada**, antes de operá-lo perto de pessoas
- **Mantenha distância do robô** durante os testes iniciais

> ⚠️ **Aviso**
>
> A BotBot não é responsável por quaisquer falhas, acidentes ou danos resultantes do uso deste software ou hardware. O usuário assume total responsabilidade pela operação segura, teste e implantação de robôs usando o BotBrain.

---

## Bibliotecas de Terceiros

Veja [docs/DEPENDENCIES.md](../DEPENDENCIES.md) para uma lista completa dos pacotes frontend e ROS utilizados.

---

## Licença

Este projeto usa **duas licenças**:

- **Software e documentação** — [GNU AGPL-3.0](../../LICENSE)
- **Hardware** — [CERN-OHL-S-2.0](../../hardware/LICENSE)

Veja o [LICENSING.md](../LICENSING.md) para o detalhamento de qual licença se aplica a cada parte.

---

<p align="center">Feito com 💜 no Brasil</p>

<p align="right">
  <img src="../images/brand/icon.png" width="110">
</p>
