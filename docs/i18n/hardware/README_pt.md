<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">Manual de Montagem do Hardware BotBrain</h1>

<p align="center">
  Carcaças imprimíveis em 3D e peças de interface para robôs do BotBrain.<br>
  Impressão, lista de materiais e montagem passo a passo.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/licen%C3%A7a-CERN--OHL--S--2.0-blue" alt="Licença CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/impressora-Bambu%20Lab%20H2D-00AE42" alt="Bambu Lab H2D">
  <img src="https://img.shields.io/badge/material-PLA%2B-8A2BE2" alt="PLA+">
  <img src="https://img.shields.io/badge/rob%C3%B4s-Go2%20%C2%B7%20Go2--W%20%C2%B7%20G1%20%C2%B7%20Tita-555555" alt="Robôs suportados">
</p>

<p align="center">
  <a href="../../../hardware/README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-green" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

<p align="center">
  <img src="../../../hardware/images/assembly.gif" alt="Montagem do BotBrain" width="600">
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-V%C3%ADdeo%20completo%20de%20montagem-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Vídeo completo de montagem"></a>
</p>

---

## Escolha o seu caminho

<table align="center">
  <tr>
    <td align="center" width="25%">
      <a href="#montagem-do-botbrain"><b>🧠 BotBrain</b></a><br>
      <sub>Carcaça e eletrônica.<br>Comece por aqui.</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interface-unitree-go2--go2-w"><b>🐕 Go2 / Go2-W</b></a><br>
      <sub>Interface para os quadrúpedes Unitree</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interface-unitree-g1"><b>🤖 G1</b></a><br>
      <sub>Interface para o humanoide Unitree</sub>
    </td>
    <td align="center" width="25%">
      <a href="#interface-tita"><b>🛞 Tita</b></a><br>
      <sub>Interface para o Direct Drive Tita</sub>
    </td>
  </tr>
</table>

### Índice

- [Visão Geral](#visão-geral)
- [Requisitos Gerais](#requisitos-gerais)
- [Configurações de Impressão](#configurações-de-impressão)
- [Montagem do BotBrain](#montagem-do-botbrain)
- [Montagens de Interface do Robô](#montagens-de-interface-do-robô)
  - [Interface Unitree Go2 / Go2-W](#interface-unitree-go2--go2-w)
  - [Interface Unitree G1](#interface-unitree-g1)
  - [Interface Tita](#interface-tita)
- [Licença](#licença)

---

## Visão Geral

O hardware do BotBrain consiste em dois componentes principais:

| | Componente | Função |
|:---:|---|---|
| 🧠 | **BotBrain** | A carcaça principal que abriga toda a eletrônica |
| 🔩 | **Interface do Robô** | Um adaptador de montagem específico para sua plataforma de robô |

Você precisará montar o BotBrain primeiro e depois conectá-lo à interface de robô apropriada para sua plataforma.

### Estrutura de Diretórios

```
hardware/
├── BotBrain/          # Arquivos da carcaça principal
├── G1/                # Interface Unitree G1
├── Go2/               # Interface Unitree Go2/Go2-W
└── Tita/              # Interface Direct Drive Tita
```

### Formatos de Arquivo

| Formato | Caso de Uso |
|---------|----------|
| **.3mf** | Projeto do Bambu Studio, já com as configurações recomendadas. Em outros fatiadores abre só a geometria: use as [configurações de impressão](#configurações-de-impressão) recomendadas |
| **.stl** | Formato universal, funciona com qualquer fatiador |
| **.step** | Formato CAD para modificações |

---

## Requisitos Gerais

### Ferramentas Necessárias

| Ferramenta | Finalidade |
|------|---------|
| 🖨️ Impressora 3D | Impressão da carcaça e peças de interface |
| 🪛 Chaves Phillips e Allen | Fixação de componentes |
| ✂️ Descascador de fios | Preparação de cabos |
| 🤏 Pinça | Manuseio de pequenos componentes |
| 🔧 Alicate de corte | Remoção de suportes |
| 🧽 Lixa | Acabamento das peças |
| 🧴 Cola instantânea (opcional) | Colagem dos fixadores roscados |
| 🔥 Ferro de solda e estanho (se for fazer os cabos) | Soldagem dos rabichos e do cabo DB25 da Tita |

### Precauções de Segurança

> 🛑 **Cuidado**
>
> Sempre desconecte a energia antes da montagem ou desmontagem.
> Confira a polaridade antes de ligar a energia.

- Manuseie os componentes eletrônicos com cuidado para evitar descarga estática (use pulseira ESD se disponível)
- Use óculos de segurança ao remover suportes das impressões

---

## Configurações de Impressão

Configurações recomendadas no Bambu Studio para todas as peças de hardware do BotBrain.

> 💡 **Dica**
>
> **Bico recomendado: 0,2 mm**, para mais detalhe e precisão.

<table>
  <tr>
    <th>Camadas e paredes</th>
    <th>Suportes</th>
  </tr>
  <tr>
    <td valign="top">

| Parâmetro | Valor |
|---|---|
| Layer Height | 0,2 mm |
| Initial Layer Height | 0,2 mm |
| Wall Loops | 4 |
| Sparse Infill Density | 30% |

</td>
    <td valign="top">

| Parâmetro | Valor |
|---|---|
| Enable Support | Sim |
| Support Critical Regions Only | Sim |
| Top Z Distance | 0,24 mm |
| Top Interface Layers | 4 |
| Interface Pattern | Grid |
| Support/Object XY Distance | 0,5 mm |
| Z Overrides X/Y | Sim |

</td>
  </tr>
</table>

> ℹ️ **Observação**
>
> **Configuração validada:** estes valores foram ajustados numa Bambu Lab H2D com filamento PLA+ da eSUN.

> ⚠️ **Aviso**
>
> **Usando outra impressora ou outro material?** As configurações ideais podem variar conforme a impressora, o tamanho do bico e o filamento usados. Outros materiais e configurações podem funcionar, mas apenas esta combinação foi validada. Se for usar outra, verifique a resistência térmica e mecânica das peças e as tolerâncias dimensionais, para garantir o encaixe com o robô e com os componentes.

---

## Montagem do BotBrain

O BotBrain é a carcaça principal que abriga toda a eletrônica. Complete esta montagem antes de conectar qualquer interface de robô.

### Lista de Materiais - BotBrain

<details open>
<summary><b>🖨️ Peças impressas em 3D</b></summary>

| Peça | Quantidade | Arquivos | Notas |
|------|:---:|------|-------|
| Tampa Superior | 1 | [3MF](../../../hardware/BotBrain/top_lid.3mf) · [STL](../../../hardware/BotBrain/top_lid.stl) · [STEP](../../../hardware/BotBrain/top_lid.step) | Tampa principal |
| Carcaça Inferior | 1 | [3MF](../../../hardware/BotBrain/bottom_case.3mf) · [STL](../../../hardware/BotBrain/bottom_case.stl) · [STEP](../../../hardware/BotBrain/bottom_case.step) | Alojamento dos componentes |
| Parafuso Traseiro | 1 | [3MF](../../../hardware/BotBrain/rear_screw.3mf) · [STL](../../../hardware/BotBrain/rear_screw.stl) · [STEP](../../../hardware/BotBrain/rear_screw.step) | |
| Fixador roscado do parafuso traseiro | 1 | [3MF](../../../hardware/BotBrain/rear_screw_insert.3mf) · [STL](../../../hardware/BotBrain/rear_screw_insert.stl) · [STEP](../../../hardware/BotBrain/rear_screw_insert.step) | |

</details>

<details open>
<summary><b>⚡ Eletrônica</b></summary>

| Componente | Quantidade | Notas |
|-----------|:---:|-------|
| Jetson Orin Nano Developer Kit | 1 | Kit completo, com a estrutura de plástico que segura as antenas Wi-Fi |
| Cabo USB-A/USB-C | 2 | Um de 20 cm e um de 30 cm para melhor encaixe |
| Câmera RealSense | 2 | D435i. Opcionais no G1 (veja [Interface Unitree G1](#interface-unitree-g1)) |
| Conversor DC-DC para 12 V | 1 | Alimentação da Jetson. A entrada precisa aceitar a tensão da bateria do robô (por exemplo, cerca de 30 V no Go2), a saída tem que ser 12 V e a corrente tem que bastar para o hardware |
| Conector WAGO | 2 | 2 vias |
| Rabicho Jack Barrel | 1 | 5,5 mm x 2,5 mm, 10 cm |

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_01.jpg" alt="botbrain_assembly_01" width="75%">
</p>

> ℹ️ **Observação**
>
> Os cabos do conversor DC-DC não precisam ser cortados no comprimento mostrado nas imagens; o comprimento original também é adequado.

</details>

<details open>
<summary><b>🔌 Cabos de conexão com o robô</b></summary>

Ligam o BotBrain ao Unitree Go2/Go2-W e ao G1. A Tita usa o mesmo rabicho XT-30, mas troca o cabo Ethernet por um cabo DB25 próprio (veja [Interface Tita](#interface-tita)).

| Cabo | Quantidade | Recomendado | Mínimo | Notas |
|------|:---:|:---:|:---:|-------|
| Cabo Ethernet RJ45–RJ45 | 1 | 40 cm | 30 cm | |
| Rabicho XT-30 | 1 | 30 cm | 20 cm | XT-30 macho soldado numa ponta; a outra desencapada para o WAGO de entrada |

<p align="center">
  <img src="../../../hardware/images/connection_cables.jpg" alt="connection_cables" width="75%">
</p>

</details>

> ❗ **Importante**
>
> O fio recomendado para os rabichos (XT-30 e jack barrel) é **16 AWG**.

### Etapas de Montagem - BotBrain

#### Etapa 1: Imprima as Peças da Carcaça

Imprima a carcaça e os fixadores usando as [configurações de impressão](#configurações-de-impressão) acima.

#### Etapa 2: Prepare as Peças da Carcaça

- Remova todo o material de suporte com alicate de corte
- Lixe quaisquer bordas ou saliências ásperas
- Verifique se todos os pontos de montagem estão livres

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_02.jpg" alt="botbrain_assembly_02" width="60%"><br>
  <sub>Peças finalizadas, prontas para a montagem</sub>
</p>

> 💡 **Dica**
>
> Depois da impressão, passe o parafuso impresso correspondente pela rosca do fixador roscado algumas vezes, para conformar melhor a rosca. Isso vale para todos os fixadores roscados, inclusive os das interfaces.

- Encaixe o fixador roscado no local adequado

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_03.jpg" alt="botbrain_assembly_03" width="45%">
</p>

> ❗ **Importante**
>
> Existe um lado correto para colocar o fixador.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_04.jpg" alt="botbrain_assembly_04" width="100%"><br>
      <sub>❌ Incorreto</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/botbrain_assembly_05.jpg" alt="botbrain_assembly_05" width="100%"><br>
      <sub>✅ Correto</sub>
    </td>
  </tr>
</table>

> 💡 **Dica**
>
> Prenda o fixador na carcaça com um pouco de cola instantânea ou aproveite alguma rebarba restante do *brim* para firmá-lo melhor.

#### Etapa 3: Instale os Componentes Eletrônicos

O diagrama mostra como a eletrônica fica ligada, da bateria do robô até a Jetson:

<p align="center">
  <img src="../../../hardware/images/wiring_diagram.png" alt="Como tudo se conecta" width="100%">
</p>

<table align="center">
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_06.jpg" alt="botbrain_assembly_06" width="100%"><br>
      <b>3.1</b> Conecte os conectores WAGO aos terminais de entrada e saída do conversor DC-DC de 12 V, monte o conversor no local designado na carcaça inferior e conecte o rabicho do jack barrel ao conector WAGO de saída.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_07.jpg" alt="botbrain_assembly_07" width="100%"><br>
      <b>3.2</b> Coloque as câmeras RealSense em suas posições de montagem com os cabos USB pré-conectados.
    </td>
  </tr>
  <tr>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_08.jpg" alt="botbrain_assembly_08" width="100%"><br>
      <b>3.3</b> Coloque a Jetson Orin Nano na posição correta.
    </td>
    <td align="center" width="50%" valign="top">
      <img src="../../../hardware/images/botbrain_assembly_09.jpg" alt="botbrain_assembly_09" width="100%"><br>
      <b>3.4</b> Conecte os cabos USB e o cabo de energia (jack barrel) na Jetson Orin Nano.
    </td>
  </tr>
</table>

**3.5** Passe o conector WAGO de entrada pelo orifício inferior.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_10.jpg" alt="botbrain_assembly_10" width="100%">
</p>

#### Etapa 4: Finalize Conforme o Robô

> ⚠️ **Aviso**
>
> **Go2 / Go2-W:** a montagem do BotBrain termina na etapa anterior. Não siga adiante e continue em [Interface Unitree Go2 / Go2-W](#interface-unitree-go2--go2-w).

**4.1** *(Tita e G1)* Conecte a ponta desencapada do rabicho XT-30 ao WAGO de entrada, que já está para fora pelo orifício inferior.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_11.jpg" alt="botbrain_assembly_11" width="60%">
</p>

> ⚠️ **Aviso**
>
> **Tita:** a montagem do BotBrain termina aqui. Não siga adiante e continue em [Interface Tita](#interface-tita).

**4.2** *(G1)* Passe o cabo Ethernet pelo orifício inferior e conecte-o à Jetson.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_12.jpg" alt="botbrain_assembly_12" width="60%">
</p>

**4.3** *(G1)* Encaixe a tampa sobre o BotBrain usando as flanges de alinhamento.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_13.jpg" alt="botbrain_assembly_13" width="60%">
</p>

**4.4** *(G1)* Aperte o parafuso traseiro.

<p align="center">
  <img src="../../../hardware/images/botbrain_assembly_14.jpg" alt="botbrain_assembly_14" width="75%"><br>
  <sub>BotBrain finalizado</sub>
</p>

---

## Montagens de Interface do Robô

Escolha o guia de montagem de interface para sua plataforma de robô específica.

---

### Interface Unitree Go2 / Go2-W

Interface de montagem para os quadrúpedes Unitree Go2 e Go2-W. A peça e o procedimento são os mesmos para os dois modelos.

#### Lista de Materiais - Interface Go2

<details open>
<summary><b>🖨️ Peças impressas em 3D</b></summary>

| Peça | Quantidade | Arquivos | Notas |
|------|:---:|------|-------|
| Suporte de Interface Go2 | 1 | [3MF](../../../hardware/Go2/go2_interface.3mf) · [STL](../../../hardware/Go2/go2_interface.stl) · [STEP](../../../hardware/Go2/go2_interface.step) | Suporte de montagem principal |
| Parafuso BotBrain/Interface | 2 ou 4 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_screw.stl) · [STEP](../../../hardware/Go2/go2_interface_screw.step) | 2 prendem o BotBrain nos fixadores roscados; os outros 2 são opcionais e prendem os fixadores na interface antes de montá-la no robô. 3MF junto com os fixadores |
| Fixador roscado BotBrain/Interface | 2 | [3MF](../../../hardware/Go2/go2_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Go2/go2_interface_insert.stl) · [STEP](../../../hardware/Go2/go2_interface_insert.step) | 3MF junto com os parafusos |

</details>

<details open>
<summary><b>🔩 Parafusos</b></summary>

| Item | Quantidade | Notas |
|------|:---:|-------|
| M3x30 | 2 | Cabeça Allen (sextavado interno) |
| M3x20 | 2 | Cabeça Allen (sextavado interno) |
| Arruela de Pressão M3 | 4 | - |

</details>

> ℹ️ **Observação**
>
> Cabos de conexão: veja [Cabos de conexão com o robô](#lista-de-materiais---botbrain).

#### Etapas de Montagem - Interface Go2

##### Etapa 1: Imprima as peças necessárias

Imprima a interface e os fixadores do Go2 usando as [configurações de impressão](#configurações-de-impressão).

##### Etapa 2: Prepare as partes impressas

- Remova todo o material de suporte
- Lixe quaisquer bordas ou saliências ásperas
- Verifique se todos os pontos de montagem estão livres

<p align="center">
  <img src="../../../hardware/images/go2_mount_01.png" alt="go2_mount_01" width="60%"><br>
  <sub>Materiais utilizados</sub>
</p>

##### Etapa 3: Monte no Robô

**3.1** Desparafuse os parafusos da tampa superior do robô.

<p align="center">
  <img src="../../../hardware/images/go2_mount_02.jpg" alt="go2_mount_02" width="60%">
</p>

**3.2** Conecte o cabo Ethernet e o rabicho XT-30 ao robô.

<p align="center">
  <img src="../../../hardware/images/go2_mount_03.jpg" alt="go2_mount_03" width="60%">
</p>

**3.3** Encaixe os dois fixadores roscados na interface.

> 💡 **Dica**
>
> Se quiser, prenda cada fixador com um parafuso impresso: assim eles não saem do lugar enquanto a interface é montada no robô.

**3.4** Coloque a interface nas costas do robô e aperte os dois parafusos M3x30 na flange frontal e os dois M3x20 na flange traseira. Em seguida, passe os cabos pela abertura da interface.

<p align="center">
  <img src="../../../hardware/images/go2_mount_04.jpg" alt="go2_mount_04" width="45%">
</p>

**3.5** Passe os cabos pelo orifício inferior do BotBrain e encaixe-o na interface, com a câmera frontal voltada para a frente do robô e os fixadores roscados entrando na carcaça inferior. Em seguida, aperte um parafuso impresso de cada lado e conecte o cabo Ethernet à Jetson e a ponta desencapada do rabicho XT-30 ao WAGO de entrada.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_05.jpg" alt="go2_mount_05" width="100%"><br>
      <sub>Lado direito</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/go2_mount_06.jpg" alt="go2_mount_06" width="100%"><br>
      <sub>Lado esquerdo</sub>
    </td>
  </tr>
</table>

**3.6** Posicione a tampa sobre o BotBrain usando as flanges de alinhamento e aperte o parafuso traseiro.

<p align="center">
  <img src="../../../hardware/images/go2_mount_07.jpg" alt="go2_mount_07" width="45%">
</p>

---

### Interface Unitree G1

Interface de montagem para o robô humanoide Unitree G1.

> ℹ️ **Observação**
>
> No G1, o mapeamento e a navegação usam só o lidar MID360 do robô, e as câmeras servem apenas para visualização no dashboard. Por isso, o BotBrain pode ser montado sem as câmeras RealSense. Para visualização, use a câmera da cabeça do robô: desconecte-a da Jetson do G1 e conecte-a à porta USB-C da Jetson do BotBrain. A configuração está em [Configuração de Câmeras](../README_pt.md#configuração-de-câmeras).

#### Lista de Materiais - Interface G1

<details open>
<summary><b>🖨️ Peças impressas em 3D</b></summary>

| Peça | Quantidade | Arquivos | Notas |
|------|:---:|------|-------|
| Suporte de Interface G1 | 1 | [3MF](../../../hardware/G1/g1_interface.3mf) · [STL](../../../hardware/G1/g1_interface.stl) · [STEP](../../../hardware/G1/g1_interface.step) | Suporte de montagem principal |
| Parafuso BotBrain/Interface | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_screw.stl) · [STEP](../../../hardware/G1/g1_interface_screw.step) | Prendem o BotBrain nos fixadores roscados. 3MF junto com os fixadores |
| Fixador roscado BotBrain/Interface | 2 | [3MF](../../../hardware/G1/g1_interface_screw_and_inserts.3mf) · [STL](../../../hardware/G1/g1_interface_insert.stl) · [STEP](../../../hardware/G1/g1_interface_insert.step) | 3MF junto com os parafusos |

</details>

<details open>
<summary><b>🔩 Parafusos</b></summary>

| Item | Quantidade | Notas |
|------|:---:|-------|
| M6x30 | 4 | Cabeça Allen (sextavado interno) |
| Arruela de Pressão M6 | 4 | - |
| Arruela Lisa M6 | 4 | - |

</details>

> ℹ️ **Observação**
>
> Cabos de conexão: veja [Cabos de conexão com o robô](#lista-de-materiais---botbrain).

#### Etapas de Montagem - Interface G1

> 💡 **Dica**
>
> Mais fácil de montar com o robô deitado, com as costas para cima, mas também é possível montar com ele em pé.

##### Etapa 1: Imprima as peças necessárias

Imprima a interface e os fixadores do G1 usando as [configurações de impressão](#configurações-de-impressão).

##### Etapa 2: Prepare as partes impressas

- Remova todo o material de suporte
- Lixe quaisquer bordas ou saliências ásperas
- Verifique se todos os pontos de montagem estão livres

<p align="center">
  <img src="../../../hardware/images/g1_mount_01.jpg" alt="g1_mount_01" width="60%"><br>
  <sub>Materiais utilizados</sub>
</p>

##### Etapa 3: Monte no Robô

**3.1** Encaixe os dois fixadores roscados na interface.

<p align="center">
  <img src="../../../hardware/images/g1_mount_02.jpg" alt="g1_mount_02" width="60%">
</p>

> 💡 **Dica**
>
> Prenda cada fixador na interface com um pingo de cola instantânea, para firmá-lo melhor.

**3.2** Coloque em cada parafuso M6x30 uma arruela de pressão e, em seguida, uma arruela lisa. A arruela lisa fica em contato com a interface e impede que a arruela de pressão marque o plástico.

<p align="center">
  <img src="../../../hardware/images/g1_mount_03.jpg" alt="g1_mount_03" width="60%">
</p>

**3.3** Remova a proteção adesiva dos quatro furos de montagem nas costas do robô.

<p align="center">
  <img src="../../../hardware/images/g1_mount_04.jpg" alt="g1_mount_04" width="45%">
</p>

**3.4** Coloque a interface nas costas do robô, com o lado mais largo para cima e o recorte em arco para baixo, e aperte os quatro parafusos M6x30 com as arruelas.

<p align="center">
  <img src="../../../hardware/images/g1_mount_05.jpg" alt="g1_mount_05" width="45%">
</p>

**3.5** Passe as pontas livres dos cabos pela abertura da interface e pela abertura do painel e conecte-as ao robô: o rabicho XT-30 na porta de 24 V (a do meio) e o cabo Ethernet em uma das duas portas Ethernet. Em seguida, encaixe o BotBrain na interface, com a câmera frontal voltada para cima e os fixadores roscados entrando na carcaça inferior, acomodando a sobra dos cabos.

<p align="center">
  <img src="../../../hardware/images/g1_mount_06.jpg" alt="g1_mount_06" width="45%">
</p>

> ℹ️ **Observação**
>
> Se necessário, dependendo do comprimento dos cabos do conversor DC-DC e do rabicho XT-30, o conector WAGO pode ficar dentro do BotBrain.

**3.6** Aperte um parafuso impresso de cada lado.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_07.jpg" alt="g1_mount_07" width="100%"><br>
      <sub>Lado direito</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/g1_mount_08.jpg" alt="g1_mount_08" width="100%"><br>
      <sub>Lado esquerdo</sub>
    </td>
  </tr>
</table>

---

### Interface Tita

Interface de montagem para o robô Direct Drive Tita.

#### Lista de Materiais - Interface Tita

<details open>
<summary><b>🖨️ Peças impressas em 3D</b></summary>

| Peça | Quantidade | Arquivos | Notas |
|------|:---:|------|-------|
| Suporte de Interface Tita | 1 | [3MF](../../../hardware/Tita/tita_interface.3mf) · [STL](../../../hardware/Tita/tita_interface.stl) · [STEP](../../../hardware/Tita/tita_interface.step) | Suporte de montagem principal |
| Parafuso BotBrain/Interface | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_screw.stl) · [STEP](../../../hardware/Tita/tita_interface_screw.step) | Prendem o BotBrain nos fixadores roscados. 3MF junto com os fixadores |
| Fixador roscado BotBrain/Interface | 2 | [3MF](../../../hardware/Tita/tita_interface_screw_and_inserts.3mf) · [STL](../../../hardware/Tita/tita_interface_insert.stl) · [STEP](../../../hardware/Tita/tita_interface_insert.step) | 3MF junto com os parafusos |

</details>

<details open>
<summary><b>🔩 Parafusos</b></summary>

| Item | Quantidade | Notas |
|------|:---:|-------|
| M4x35 | 1 | Cabeça Allen (sextavado interno) |
| Arruela Lisa M4 | 1 | - |

</details>

<details open>
<summary><b>🔌 Componentes adicionais</b></summary>

| Item | Quantidade | Notas |
|------|:---:|-------|
| Cabo DB25 para Ethernet/Energia | 1 | Feito sob medida. DB25 de um lado; RJ45 e XT-30 fêmea do outro |
| Rabicho XT-30 | 1 | O mesmo dos outros robôs; veja [Cabos de conexão com o robô](#lista-de-materiais---botbrain) |

</details>

> ℹ️ **Observação**
>
> O cabo de energia e comunicação para o robô Tita usa um conector DB25 no lado da Tita. Este cabo pode ser feito/soldado usando este [esquema elétrico da Tita](../../../hardware/Tita/third_party/tita_conn_sch.pdf) como referência.

#### Etapas de Montagem - Interface Tita

##### Etapa 1: Imprima as peças necessárias

Imprima a interface e os fixadores da Tita usando as [configurações de impressão](#configurações-de-impressão).

##### Etapa 2: Prepare as partes impressas

- Remova todo o material de suporte
- Lixe quaisquer bordas ou saliências ásperas
- Verifique se todos os pontos de montagem estão livres

<p align="center">
  <img src="../../../hardware/images/tita_mount_01.jpg" alt="tita_mount_01" width="60%"><br>
  <sub>Materiais utilizados</sub>
</p>

##### Etapa 3: Monte no Robô

**3.1** Encaixe os dois fixadores roscados na interface.

<p align="center">
  <img src="../../../hardware/images/tita_mount_02.jpg" alt="tita_mount_02" width="60%">
</p>

> 💡 **Dica**
>
> Prenda cada fixador na interface com um pingo de cola instantânea, para firmá-lo melhor.

**3.2** Conecte o lado DB25 do cabo ao conector da Tita, na frente dos trilhos.

<p align="center">
  <img src="../../../hardware/images/tita_mount_03.jpg" alt="tita_mount_03" width="60%">
</p>

**3.3** Deslize a interface nos trilhos da Tita, entrando por trás e com a aba do parafuso voltada para trás, até que o furo da aba fique alinhado com o último furo do trilho do meio (o mais distante da frente). Ao deslizar, guie a ponta do cabo com o RJ45 e o XT-30 para que ela passe por baixo da interface, dê a volta por trás dos trilhos, passe por baixo dela de novo e saia pela abertura central.

<p align="center">
  <img src="../../../hardware/images/tita_mount_04.jpg" alt="tita_mount_04" width="60%">
</p>

**3.4** Aperte o parafuso M4x35 com a arruela lisa no furo da aba.

<p align="center">
  <img src="../../../hardware/images/tita_mount_05.jpg" alt="tita_mount_05" width="45%">
</p>

**3.5** Conecte o XT-30 fêmea do cabo ao rabicho XT-30 macho do BotBrain, passe o RJ45 pelo orifício inferior do BotBrain e conecte-o à Jetson. Em seguida, acomode o excesso de cabo embaixo da interface e encaixe o BotBrain nos fixadores roscados, com a câmera frontal voltada para a frente da Tita.

<p align="center">
  <img src="../../../hardware/images/tita_mount_06.jpg" alt="tita_mount_06" width="60%">
</p>

**3.6** Aperte um parafuso impresso de cada lado.

<table align="center">
  <tr>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_07.jpg" alt="tita_mount_07" width="100%"><br>
      <sub>Lado direito</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../../hardware/images/tita_mount_08.jpg" alt="tita_mount_08" width="100%"><br>
      <sub>Lado esquerdo</sub>
    </td>
  </tr>
</table>

**3.7** Posicione a tampa sobre o BotBrain usando as flanges de alinhamento e aperte o parafuso traseiro.

<p align="center">
  <img src="../../../hardware/images/tita_mount_09.jpg" alt="tita_mount_09" width="45%">
</p>


---

## Licença

> ❗ **Importante**
>
> O hardware (as peças, este guia, as fotos e os diagramas) está licenciado sob a **CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S-2.0)**. Veja o [LICENSE](../../../hardware/LICENSE). O esquemático da Tita em `hardware/Tita/third_party/` é de terceiros e mantém a própria licença.
>
> O restante do repositório (software e documentação) está sob AGPL-3.0; veja o [LICENSING.md](../../LICENSING.md).

---

<p align="center">Feito com 💜 no Brasil</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
