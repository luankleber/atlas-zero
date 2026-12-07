# Atlas Zero

Plataforma de robótica móvel desenvolvida com ROS 2 Humble e Gazebo Classic, voltada à simulação de um robô autônomo para inspeção de campos solares.

## Sobre o projeto

O Atlas Zero é uma plataforma robótica de quatro rodas desenvolvida para explorar e validar tecnologias de navegação, percepção computacional e autonomia em ambientes de inspeção de painéis solares.

O projeto utiliza ROS 2 para integração dos sistemas, Gazebo Classic para simulação física e Blender para modelagem dos ambientes e elementos 3D.

Atualmente, o robô possui movimentação por teleoperação, câmera de profundidade e um sistema de detecção de marcadores ArUco com capacidade de docking visual.

## Tecnologias

- **ROS 2 Humble** — Middleware de comunicação robótica.
- **Gazebo Classic 11** — Simulação física e ambiental.
- **URDF/Xacro** — Descrição e configuração do robô.
- **RViz2** — Visualização de sensores, modelos e dados ROS.
- **OpenCV** — Processamento de imagens e detecção ArUco.
- **cv_bridge** — Integração entre imagens ROS e OpenCV.
- **Python** — Desenvolvimento dos nós de controle e percepção.
- **SolidWorks** — Modelagem 3D do robô.
- **Blender** — Modelagem 3D do ambiente.
- **ament_cmake / colcon** — Sistema de build ROS 2.


## Estrutura do pacote

```text
atlas-zero/
├── config/                  # Configurações do projeto
├── description/             # Descrição do robô em URDF/Xacro
│   ├── robot.urdf.xacro
│   ├── robot_core.xacro
│   ├── camera.xacro
│   └── gazebo_control.xacro
├── launch/                  # Arquivos de inicialização
│   ├── rsp.launch.py
│   └── launch_sim.launch.py
├── meshes/                  # Modelos 3D do robô
├── scripts/                 # Nós ROS 2 em Python
│   └── aruco_docking.py
├── worlds/                  # Ambientes de simulação Gazebo
│   └── solar-field.world
├── CMakeLists.txt
└── package.xml
```

## Ambiente de simulação

O cenário atual representa um campo de painéis solares, modelado no Blender e exportado para o Gazebo Classic.

O ambiente contém:

- Fileiras de painéis solares.
- Códigos de barras posicionados na parte traseira dos painéis.
- Marcador QR representando a estação de carregamento.
- Estrutura organizada para futuros testes de navegação e inspeção autônoma.

O arquivo `solar-field.world` é carregado automaticamente pelo launch principal.

## Sensores e percepção

### Câmera de profundidade

O robô possui uma câmera frontal integrada ao modelo URDF/Xacro e ao Gazebo.

Principais tópicos:

| Tópico | Descrição |
|---|---|
| `/camera/front/image_raw` | Imagem RGB |
| `/camera/front/camera_info` | Parâmetros de calibração |
| `/camera/front/points` | Nuvem de pontos 3D |

A câmera permite visualizar o ambiente, obter informações de profundidade e fornecer dados para futuros sistemas de percepção e navegação.

### Detecção ArUco

Foi implementado um sistema de detecção visual utilizando OpenCV.

Configuração atual:

- Dicionário: `DICT_4X4_50`.
- ID do marcador: `42`.
- Dimensão física: `0,69 m`.
- Estimativa de posição relativa ao marcador utilizando calibração da câmera.

Imagem de depuração publicada em:

```text
/aruco/debug_image
```

## Docking visual

O sistema de docking utiliza a câmera frontal para localizar e se aproximar de um marcador ArUco que representa a estação de carregamento.

O controlador implementa uma máquina de estados:

| Estado | Comportamento |
|---|---|
| `IDLE` | Aguarda ativação manual |
| `SEARCHING` | Aguarda a detecção do marcador |
| `APPROACHING` | Aproxima o centro do robô do eixo perpendicular à placa e segue esse eixo na entrada |
| `REVERSING` | Se entrar desalinhado, recua a 0,10 m/s corrigindo a orientação até recuperar 1 m além da entrada |
| `DOCKED` | Finaliza a aproximação |
| `LOST` | Interrompe a movimentação quando perde o marcador |

Parâmetros atuais:

| Parâmetro | Valor |
|---|---:|
| ID do marcador | 42 |
| Distância final da câmera ao plano da placa | 1,50 m |
| Início da zona de entrada (`entry_distance`) | 2,00 m |
| Tolerância lateral do centro de tração (`lateral_tolerance`) | ±0,05 m |
| Velocidade linear máxima | 0,20 m/s |
| Velocidade angular máxima | 0,60 rad/s |
| Tolerância angular | ±3° |
| Frequência de controle | 15 Hz |
| Timeout de detecção | 0,4 s |

O docking é ativado manualmente através do tópico `/docking/enable`.

Quando o marcador é perdido durante a operação, o robô interrompe a movimentação e exige uma nova ativação.

## Compilação

A partir do workspace:

```bash
cd ~/ros2_ws/atlas_ws
colcon build --symlink-install
```

Após a compilação:

```bash
source install/setup.zsh
```

## Execução

### 1. Iniciar a simulação

```bash
ros2 launch atlas-zero launch_sim.launch.py
```

O launch inicia:

- `robot_state_publisher`;
- Gazebo Classic;
- Mundo `solar-field.world`;
- Spawn do Atlas Zero após a inicialização do Gazebo.

### 2. Iniciar o sistema de docking

Em outro terminal:

```bash
ros2 run atlas-zero aruco_docking.py
```

### 3. Ativar o docking

```bash
ros2 topic pub --once /docking/enable std_msgs/msg/Bool "{data: true}"
```

### 4. Desativar o docking

```bash
ros2 topic pub --once /docking/enable std_msgs/msg/Bool "{data: false}"
```

### 5. Visualizar a detecção ArUco

```bash
ros2 run rqt_image_view rqt_image_view
```

Selecione o tópico:

```text
/aruco/debug_image
```

## Principais tópicos ROS 2

| Tópico | Tipo | Função |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Comandos de movimentação |
| `/camera/front/image_raw` | `sensor_msgs/Image` | Imagem da câmera |
| `/camera/front/camera_info` | `sensor_msgs/CameraInfo` | Calibração da câmera |
| `/camera/front/points` | `sensor_msgs/PointCloud2` | Nuvem de pontos |
| `/aruco/debug_image` | `sensor_msgs/Image` | Imagem com detecção ArUco |
| `/docking/enable` | `std_msgs/Bool` | Ativação do docking |

## Próximos passos

- Desenvolver dashboard de operação utilizando PyQt5.
- Integrar visualização da câmera e monitoramento dos estados do docking.
- Implementar navegação autônoma pelo campo solar.
- Desenvolver sistema de localização e mapeamento 3D (SLAM).
- Implementar leitura e identificação dos códigos de barras dos painéis.
- Desenvolver sistema de inspeção automatizada.
- Integrar planejamento e gerenciamento de missões.
### Controle de Xbox, PlayStation ou genérico

Conecte o controle por USB ou Bluetooth ao PC que executa o dashboard e pressione um botão ou mova um analógico. Em **Condução manual**, o cartão passa de **NO GAMEPAD** (cinza) para o nome do controle (branco). Clique em **Off** para ativar o controle e ver os comandos em verde. Clique em **On** para desativá-lo. No modo **MANUAL**, centralize o analógico esquerdo e solte RB e LB para habilitar o movimento. Segure **RB (R1)** para avançar ou **LB (L1)** para recuar na velocidade linear ajustada no painel. O analógico esquerdo controla a direção e também permite avançar ou recuar proporcionalmente quando os dois botões estão soltos. Pressionar ambos zera o movimento linear. O teclado mantém prioridade. Ao desconectar, o cartão volta a **Off**.

O painel procura interfaces Linux legíveis em `/dev/input/event*` e `/dev/input/js*`. Se o cartão permanecer apagado, confira se o dispositivo aparece em `/proc/bus/input/devices` e se o usuário que abriu o painel pode ler a interface correspondente. Em contêiner ou máquina virtual, o dispositivo precisa estar disponível dentro desse ambiente. Se definiu `ATLAS_GAMEPAD_DEVICE`, confira o caminho ou use `unset ATLAS_GAMEPAD_DEVICE` antes de iniciar o painel para voltar à busca automática.

No WSL2, o dashboard também lê controles Xbox e compatíveis com XInput diretamente do Windows por meio do Windows PowerShell. A leitura é automática quando não há interface de controle Linux acessível e a variável `ATLAS_GAMEPAD_DEVICE` está sem definição. Pressione um botão após abrir o painel para identificar o controle e depois ative **On**.

Ao sair do dashboard, o seletor passa para **Off** e o comando manual é zerado. Volte em menos de 30 segundos para restaurar **On** se o mesmo controle permaneceu conectado. Centralize o analógico para retomar a condução. Após 30 segundos ou uma desconexão, ative **On** manualmente.
