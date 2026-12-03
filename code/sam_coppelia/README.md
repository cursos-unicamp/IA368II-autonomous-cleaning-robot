# sam_coppelia — SAM na casa do CoppeliaSim

O professor pediu para usar seu cenário do CoppeliaSim (`scene_house.zip`) com seu robô **SAM** (tirado de
`LCA refroma5.ttt`). O SAM é o torso do Pepper (HeadYaw, HipPitch, ombros, mãos Amazing Hand) sobre uma
**base diferencial** (`leftMotor`/`rightMotor`, rodas de r = 0.0975 m separadas por 0.331 m), com um fastHokuyo
(2 sensores de visão de 120°, 5 m) e 16 sensores ultrassônicos.

Fica na branch `coppelia` (pasta `../2026-IA368II-Proyecto-Robotica-Coppelia`, git worktree). O
repositório tem **duas branches permanentes que nunca se misturam**: `main` = Gazebo (Pepper) e
`coppelia` = CoppeliaSim (SAM). Tudo do Coppelia é enviado só para `coppelia`; não se faz merge com `main`. Os arquivos do professor (`scene_house.zip`, `LCA refroma5.ttt`, `SAM.ttm`) e
as cenas geradas não são enviados (pesam 13–200 MB).

## Usar

```bash
# 1. CoppeliaSim 4.10 COM interface (sem ela a cena com o SAM fica parada)
~/CoppeliaSim/coppeliaSim.sh sam_coppelia/scenes/scene_house_sam.ttt     # e Play
# 2. /clock para os nós com use_sim_time
source /opt/ros/jazzy/setup.bash && source ~/pepper_ws/install/setup.bash
ros2 run sam_coppelia clock_relay
# 3. movê-lo
ros2 topic pub -r 10 /sam/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

Regenerar a cena (a partir dos originais do professor + `config/house.yaml`), com um CoppeliaSim aberto:

```bash
~/.venvs/yolo_pf/bin/python -I sam_coppelia/tools/build_scene.py --port 23000           # tudo
~/.venvs/yolo_pf/bin/python -I sam_coppelia/tools/build_scene.py --port 23000 --only-script   # só sam_ros2.lua
```

## Interface ROS 2 (`coppelia/sam_ros2.lua`, simROS2)

| Tópico | Tipo | O que é |
|---|---|---|
| `/sam/cmd_vel` | Twist | v, w → rodas (satura em 2π rad/s ≈ 0.61 m/s sem mudar a curvatura); 0.5 s sem comando = parar |
| `/sam/odom` | Odometry | odometria das rodas (frame `odom`) |
| `/sam/odom_groundtruth` | Odometry | pose real de `base_footprint` no mundo (só para avaliar) |
| `/sam/scan` | LaserScan | 683 raios, ±120°, 0.05–5 m, frame `laser` |
| `/tf` | | `odom → base_footprint → laser` (laser em (0.124, 0, 0.225)) |
| `/clock` | Clock | publicado pelo `clock_relay` com o carimbo de `/sam/odom` (o simROS2 não traz `rosgraph_msgs/Clock`) |
| `/sam/camera/image_raw`, `/pepper/head/{yaw,pitch}`, `/pepper/joints/Head*` | | do script da câmera do professor (sem mudanças, exceto a de abaixo) |

`base_footprint` = ponto médio do eixo das rodas, no chão. Todos os carimbos são do tempo da
simulação (dt 0.05 s → 20 Hz simulados).

## Pessoas (`config/house.yaml`)

4 paradas (`Standing Bill`: sala, cozinha, hall de entrada, quarto) e 3 que andam (`Bill on path`: corredor,
cozinha–sala de jantar, sala; vão e voltam com pausas). O laser as vê.

## 1. Mapa da casa (SLAM) — `launch/slam.launch.py`

slam_toolbox com `/sam/scan` (reutiliza `pepper_multilaser_slam/launch/slam.launch.py` + `config/slam_sam.yaml`:
laser denso de 240°/5 m, penalizações do Karto padrão). O SAM percorre a casa com o `route_driver`
(rota `mapping` de `config/house.yaml`, ~52 m, guiada pela pose real como na Fase 1), na casa
**sem pessoas** (`scenes/scene_house_sam_empty.ttt`, `build_scene.py --no-people --out ...`).

```bash
ros2 launch sam_coppelia slam.launch.py route:=mapping out:=$PWD/results/coppelia/slam/vacia_r1
ros2 run nav2_map_server map_saver_cli -f results/coppelia/slam/vacia_r1/map --ros-args -p use_sim_time:=true
python3 sam_coppelia/tools/map_to_world.py results/coppelia/slam/vacia_r1/{map.yaml,trajectory.csv} \
    sam_coppelia/maps/house --block sam_coppelia/config/house.yaml       # mapa do Nav2 (frame world)
python3 sam_coppelia/tools/eval_slam.py results/coppelia/slam/vacia_r1     # métricas + overlay.png
```

Resultado (`results/coppelia/slam/vacia_r1`, 52 m, 800 s simulados): **ATE do SLAM 0.053 m** (máx. 0.13,
final 0.04, yaw 3.9°) contra 1.67 m da odometria sozinha; mapa: 98 % das células ocupadas a < 10 cm da
casa real, distância média de 3.5 cm. Referência: `maps/house_floorplan_laser` = as malhas da casa
cortadas a 0.22 m (`tools/house_floorplan.py`, o corte é feito dentro do CoppeliaSim).

`maps/house.yaml` está no **frame world do CoppeliaSim** (map = world): os lugares, as rotas e as
pessoas de `config/house.yaml` valem tal como estão em `map`, e o ground truth é comparado diretamente.
Paredes virtuais (`nav_blocked`): saídas para o exterior com desnível (o laser horizontal não as vê) e o
contorno das mesas (o laser só vê os pés; o SAM não cabe embaixo do tampo).

## 2. Nav2 para a base diferencial — `launch/nav.launch.py`, `config/nav2_sam.yaml`

AMCL `DifferentialMotionModel` (alpha1 0.1 por causa da derrapagem ao girar), MPPI `DiffDrive` (0.4 m/s,
1.2 rad/s, sem marcha à ré: `vx_min` 0), footprint poligonal medido na cena, costmaps com `/sam/scan`
e `inf_is_valid`, collision monitor → `/sam/cmd_vel`. Começa na saída do robô (7.855, 0.7, 180°).

## 3. Lugares — `config/places.yaml`

10 lugares (início, entrada, corredor, sala de jantar, cozinha, balcão, sala, quarto, hall de distribuição, banheiro) com o
`place_navigator` da Fase 3 (`pepper_visitors`, `places_file` = este yaml): `/pepper/go_to` "a cozinha".

```bash
ros2 launch sam_coppelia nav.launch.py                              # cena com pessoas, em Play
ros2 topic pub --once /pepper/go_to std_msgs/String "data: a cozinha"
python3 sam_coppelia/tools/places_test.py results/coppelia/nav/lugares_r1   # percorre os 10
```

Resultados com as 7 pessoas: `lugares_r1` **10/10**, erro médio de 0.20 m e 5.3°, 62 s simulados por lugar;
`lugares_r2` (com a cozinha e a sala movidas para longe das pessoas paradas, para a tarefa 4) **9/10**, 0.20 m
e 4.2°. A falha: a sala de jantar (3.1, 1.1) fica entre a parede virtual da mesa e a rota da pessoa do
corredor; o SAM parou a 0.23 m (tolerância 0.25) e o MPPI não conseguiu avançar os últimos centímetros.

## 4. Visitantes — `launch/visitors.launch.py`, `sam_coppelia/visitor_approach.py`

O `visitor_approach` da Fase 3 (subclasse de `pepper_visitors.visitor_approach`: mesmo comportamento —
varredura com a cabeça, giro de 180°, a pessoa parada mais próxima, Nav2 até 1 m, de frente, segue-a com a
cabeça, fim da conversa com `/pepper/visitor_done`). Mudanças para o SAM:

- **Sem câmera de profundidade**: a câmera (YOLO11m) escolhe o grupo de ecos do laser (o mais próximo no
  setor da caixa, com o rumo = HeadYaw real + coluna) e a posição é o centro dos ecos das
  duas pernas (+5 cm). Erro medido: 0.04–0.14 m.
- Cabeça por `/pepper/head/{yaw,pitch}` (Float32), base por `/sam/cmd_vel`; sem classificador de aparência
  (treinado com as pessoas do Gazebo).
- `min_conf` 0.3 (câmera de 320×240), `map_clearance` 0.1 (as pessoas estão junto a paredes e móveis),
  `dwell` 4 s e `static_frac` 0.9 (as pessoas que andam param por 2–3 s e pareciam paradas).
- **Câmera do professor corrigida** (`build_scene.py`): está montada girada 180° sobre seu eixo; na 4.10 a
  imagem crua sai na posição certa, mas espelhada, e a inversão de linhas do script a deixava de cabeça para baixo (o YOLO não
  via ninguém). Agora espelhamento horizontal com `sim.transformImage(img, res, 2)` e carimbo do tempo simulado.

```bash
ros2 launch sam_coppelia visitors.launch.py log_file:=$PWD/calls.jsonl
ros2 topic pub --once /pepper/visitor_call std_msgs/String "data: olá sam"
python3 sam_coppelia/tools/visitor_test.py results/coppelia/visitors/r1     # 6 lugares
```

Resultado (`results/coppelia/visitors/r1`): **6/6 chamadas terminam junto a alguém, 5/6 junto a uma pessoa
parada** (erro de posição de 0.10 m em média, para a 1.10 m). A outra: a partir do hall de distribuição escolheu a
pessoa do corredor parada na ponta de sua rota (ali ela se detém mais tempo). Da cozinha e da sala de jantar a
"mais próxima em linha reta" está atrás de uma parede: foi até a da cozinha, que é a que se vê.

## 5. App de celular — `tools/sam_bridge.py`

O app (`pepper_app/`, Flutter) fala por HTTP :8080 com o bridge `pepper_app/bridge/pepper_bridge.py`
(+ `gemini_agent.py`). `tools/sam_bridge.py` **importa esse mesmo bridge** (não o copia nem o altera) e
muda só o que o SAM tem de diferente; no app nada muda (mesmo IP e porta):

| O quê | Pepper (Gazebo) | SAM (CoppeliaSim) |
|---|---|---|
| Base | `/pepper/cmd_vel` holonômica | remapeamento para `/sam/cmd_vel`; o `linear.y` do controle é ignorado (diferencial) |
| Pose | `/pepper/odom_groundtruth` | remapeamento para `/sam/odom_groundtruth` (map = world) |
| Câmera | `/pepper/camera/front/image_raw` (+ inferior) | remapeamento para `/sam/camera/image_raw`; sem câmera inferior |
| Cabeça | `/pepper/Head_controller/command` (JointTrajectory) | `std_msgs/Float32` em `/pepper/head/yaw` e `/pepper/head/pitch` (rad) |
| Textos | Pepper, guia do museu | SAM, robô de serviço da casa: o que ele diz, o chat e as instruções e ferramentas do Gemini (descrição da casa em vez do museu) |

O resto já era igual: lugares (`/pepper/go_to`, `/pepper/places`), visitantes (`/pepper/visitor_*`),
voz (`/pepper/say`, `/pepper/voice/*`), limpeza e base (`/pepper/clean_*`, `/pepper/dock_*`,
`/pepper/battery`, `/pepper/dirt/status`). Trazer a maçã (`/pepper/fetch*`) não tem nada por trás até
a tarefa 8 (o Gemini não oferece `bring_object` se o `fetch_object` não estiver rodando).

```bash
ros2 launch sam_coppelia cleaning.launch.py visitors:=true    # ou visitors.launch.py (sem limpeza)
python3 sam_coppelia/tools/sam_bridge.py                      # :8080; .env do Gemini como na main
```

`visitors.launch.py` (e `cleaning.launch.py visitors:=true`) também inicia o `voice_listener` de
`pepper_visitors` com `source:=topic` (Whisper, hotword "SAM") para a voz do celular; `voice:=false` o remove.

Testado (2026-11-25, com `cleaning.launch.py visitors:=true`): `/api/status` dá pose, bateria, base e
limpeza por zonas do SAM; `/stream/front` e `/snapshot/front`, a câmera do SAM (~14 fps); 10 lugares de
`config/places.yaml`; o chat com o Gemini responde como SAM e descreve o que sua câmera vê ("estou no
quarto e vejo a cama…"); voz: um WAV do Piper por `/api/voice` → Whisper → texto exato, e o chat
respondeu com o estado real ("me restam 37 % de bateria e a casa está 57 % limpa…"); a cabeça
segue `/api/head` (0.6 rad → 0.59 em ~5 s).

## 6. Limpeza + base de carga — `launch/cleaning.launch.py`

A Fase 4 do Gazebo (`pepper_cleaning`: chão sujo que se limpa ao passar, base de carga com feixe IR,
bateria e autodocking, limpeza por cobertura com o Nav2) levada para a casa **sem copiar seus nós**:

| Nó | De onde | O que muda para o SAM |
|---|---|---|
| `dock_station` | `pepper_cleaning` tal como está | `config/dock.yaml` daqui (map = world), `/sam/odom_groundtruth`, receptor a 0.22 m (ponta do footprint) |
| `battery_sim` | `pepper_cleaning` tal como está | `/sam/odom_groundtruth` |
| `autodock` | subclasse mínima (`sam_coppelia/autodock.py`) | prazos em **tempo de simulação**, `/sam/cmd_vel` |
| `cleaner` | subclasse mínima (`sam_coppelia/cleaner.py`) | prazo de cada trecho em tempo de simulação; "a casa" |
| `dirt_floor` | subclasse (`sam_coppelia/dirt_floor.py`) | pessoas de `config/house.yaml`; em vez de malhas do Gazebo, publica os ladrilhos sujos em `/sam/dirt/tiles_xy` |

- **Base de carga** (`config/dock.yaml`): caixa azul de 0.22 × 0.50 × 0.30 m encostada na parede leste do
  quarto, contatos em (12.15, 2.75) voltados para o oeste, predock (10.5, 2.75, 0°). À frente há ~5 m livres
  (o feixe de 2.5 m cabe inteiro) e nenhuma pessoa a menos de 2.5 m. É respondable e o laser a vê (o Nav2
  não a atravessa). É criada por `tools/build_scene.py` (`add_cleaning`).
- **Chão sujo** (`config/dirt.yaml`): 4 zonas (sala, sala de jantar, corredor, quarto), ladrilhos de 0.3 m sobre
  as células livres de `maps/house` (que já tem o contorno das mesas) → **178 ladrilhos, 16 m²**.
  `coppelia/dirt_view.lua` (script avulso da cena) monta com `/sam/dirt/tiles_xy` uma malha marrom em
  xadrez 3 mm acima do chão e a refaz quando muda: a câmera do SAM vê o chão sujo e como ele é limpo.
  A malha não é colidível nem mensurável (o laser não a vê).
- **Por que os prazos em tempo de simulação** (`sam_coppelia/sim_time.py`): `autodock` e `cleaner`
  mediam com `time.monotonic()`. No Gazebo (RTF ~1) dava no mesmo; a casa roda a ~0.45× do tempo real e no
  primeiro teste os trechos do Nav2 expiravam antes que o SAM conseguisse percorrê-los (timeout a cada 2–3 trechos).

```bash
~/CoppeliaSim/coppeliaSim.sh -GzmqRemoteApi.rpcPort=23010 sam_coppelia/scenes/scene_house_sam.ttt   # Play
sam_coppelia/tools/nag_watch.sh &                       # fecha o aviso Registration
ros2 launch sam_coppelia cleaning.launch.py             # battery:=50.0  visitors:=true  rviz:=false
ros2 topic pub -w 1 --once /pepper/clean_cmd std_msgs/String "data: start"          # ou "start la sala", "stop"
ros2 topic pub -w 1 --once /pepper/dock_cmd std_msgs/String "data: dock"            # | undock
python3 sam_coppelia/tools/record_cleaning.py results/coppelia/limpieza/r1          # run.jsonl, summary.json, cleaning.png
```

Cena já gerada: `build_scene.py --port 23010 --only-cleaning` adiciona/atualiza só a base e o `dirt_view`.

Resultado (`results/coppelia/limpieza/r1`, casa com as 7 pessoas, bateria inicial de 50 %, `cleaning.png`):
**71 % do chão limpo em 22.8 min simulados** (corredor 89 %, quarto 86 %, sala 66 %, sala de jantar 53 %),
94.6 m percorridos, **2/2 acoplamentos à base** (um no meio da missão ao cair para 20 % e outro ao
terminar; 61 e 81 s simulados desde que deixa a limpeza até o contato, sem nunca entrar em LOST) e
volta à limpeza no trecho onde parou. AMCL: RMSE 0.077 m (p95 0.12). Bateria mínima de 12.9 %
(chegando à base a partir da sala de jantar, a ~11 m; a reserva é de 10 %).

O que fica sujo (ainda sem correção):
- **Sala de jantar (53 %)**: a passagem entre a mesa e o balcão (y 2.0–2.5) é a rota da pessoa que anda
  pela sala de jantar; o cleaner deixa 0.45 m para quem o laser vê e pula o que está bloqueado. Além disso, o MPPI trava
  junto à mesa (`Optimizer fail to compute path`, `Failed to make progress`: SAM parado ~50 s até o
  tempo limite do trecho, 7 trechos com timeout na execução), como no lugar "comedor" da tarefa 3.
- **Sala (66 %)**: a faixa entre o sofá e a mesa oval e o lado oeste da mesa: há espaço para o
  centro do SAM (≥ 0.32 m de todo obstáculo), mas não para girar seu footprint (raio circunscrito ~0.38 m) e
  o Nav2 não entra.
- Corredor e quarto: bordas junto às paredes e um ladrilho junto a cada porta.

No Gazebo, o Pepper (holonômico, mais estreito) chegava a 84 % no museu.

## 7. Atender quem o chama enquanto limpa — `cleaning.launch.py visitors:=true`

Sem código novo: é o comportamento da Fase 4 do Gazebo (o `cleaner` passa para PAUSED_VISITOR com a
chamada e retoma o mesmo trecho ao terminar; o `autodock` adia o docking automático enquanto atende, salvo
abaixo da reserva; o `visitor_approach` sai da base se tiver ≥ 40 % e, se não, pede que venham até a base) com
os nós do SAM. Teste: `tools/visitor_calls.py` (cópia do de `pepper_cleaning` para o SAM) chama a cada
60 s simulados de limpeza com um plano de 5 tipos de chamada.

```bash
ros2 launch sam_coppelia cleaning.launch.py visitors:=true battery:=45.0
python3 sam_coppelia/tools/visitor_calls.py results/coppelia/limpieza/visitantes_r1 \
    --plan chat,silent,chat,charging_low,charging --first 60 --gap 60 &
python3 sam_coppelia/tools/record_cleaning.py results/coppelia/limpieza/visitantes_r1 &
ros2 topic pub -w 1 --once /pepper/clean_cmd std_msgs/String "data: start"
```

Resultado (`results/coppelia/limpieza/visitantes_r1`, bateria inicial de 45 %):

| # | Chamada | Onde | O que fez | Pausa | Retoma |
|---|---|---|---|---|---|
| 1 | conversa | corredor | foi até a pessoa que anda pelo corredor, parada em sua rota (a 1.28 m ao chegar: já estava indo embora) e conversou | 0.8 s | 80 s, mesmo trecho |
| 2 | silêncio | corredor | não viu ninguém parado ("só gente passando") | 0.7 s | 43 s, mesmo trecho |
| 3 | conversa | corredor | foi até a pessoa do hall de entrada (0.81 m, de frente) e conversou | 0.6 s | 132 s, mesmo trecho |
| 4 | carregando com 18 % | base | não sai: "preciso carregar… venha falar comigo na base" | — | continua carregando |
| 5 | carregando com 56 % | base | sai da base e procura; ninguém à vista (a pessoa do quarto fica encoberta pela cama) | 6 s | 48 s, mesmo trecho |

**5/5 chamadas atendidas como esperado, 4/4 retomadas no trecho onde parou, escova nunca ligada
enquanto atendia.** A limpeza terminou do mesmo jeito: **80 % do chão em 27.6 min simulados** (sala 66 %, sala de jantar
80 %, corredor 87 %, quarto 88 %), 2 recargas, AMCL 0.085 m, bateria mínima de 10.4 %. A sala de jantar subiu
em relação à r1 (53 %): desta vez a pessoa que anda por ela não bloqueou a passagem mesa–balcão (questão de
quando o SAM passa). Ir até uma pessoa que anda (chamada 1) é o mesmo que na tarefa 4.

Esta execução foi a segunda: na primeira a cabeça estava travada (ver "HeadYaw com voltas a mais" em
Armadilhas); ela foi interrompida após a primeira chamada, a cena foi corrigida e o teste foi repetido.

## Mudanças em relação aos arquivos do professor (medidas em 2026-11-24)

1. **Paredes e portas respondable**: na casa só 4 móveis colidiam; o SAM atravessava as paredes.
   Os demais móveis continuam sem colisão (malhas pesadas), mas os sensores os veem.
2. **Ultrassônicos com acionamento explícito**: mediam a cada passo contra as malhas da casa → 0.025× o tempo
   real. Nenhum script os usava (o script principal colocava as rodas em 0).
3. **Câmera**: `simROS2.publisherTreatUInt8ArrayAsString(imgPub)`; sem isso o simROS2 convertia a imagem em
   uma tabela Lua a cada frame → 0.13× o tempo real. Agora ~0.5–0.66×.
4. **Script principal do SAM substituído** por `sam_ros2.lua` (o original colocava as rodas em 0 a cada
   passo e abria a remote API antiga na porta 23000, a mesma do ZMQ).
5. O Hokuyo fica dentro da carcaça da base: `sam_ros2.lua` faz seus sensores renderizarem
   "tudo menos o SAM" (senão, tudo a ~2 cm).
6. **Pessoas que andam não respondable**: o modelo as move à força e elas arrastavam o SAM (no
   primeiro teste do Nav2 o deslocou 1.7 m e o AMCL se perdeu). O laser as vê do mesmo jeito.
7. **Câmera**: espelhamento horizontal em vez de inversão de linhas (estava de cabeça para baixo) e carimbo do tempo simulado.
8. **Base de carga e script `dirt_view`** adicionados (tarefa 6).

## Testado (2026-11-24)

- Tópicos a ~9 Hz de relógio de parede (20 Hz simulados, simulação a ~0.45× com as 7 pessoas).
- O laser projetado com a pose real cai sobre as paredes do corredor e vê a pessoa que anda.
- `cmd_vel` 0.3 m/s × 5 s: avança 1.543 m (odometria 1.545). Giro 0.6 rad/s × 5 s: real 156.5°, odometria
  163.2° (derrapa, como um robô real).

## Armadilhas

- **Script do rosto (`Face`) do professor**: anima a tela com imagens de `_face animation/` (não
  vêm com os arquivos) e as conta com `io.popen('dir ... /b')` do Windows: no Linux lançava um processo
  do sistema e um print a cada passo da simulação (centenas de linhas `dir: no se puede acceder` no
  terminal). `build_scene.py` (`patch_face`, também com `--only-camera`) o deixa vazio; o rosto fica fixo.
- **Aviso "Undo / redo"** (modal, congela tudo): desativá-lo de vez com `undoRedoEnabled = false` em
  `~/.CoppeliaSim/usrset.txt` (lido na inicialização). `tools/nag_watch.sh` também responde Yes a ele.
- **HeadYaw com voltas a mais**: após horas de simulação a posição do HeadYaw chegou a -10.49 rad
  (a cabeça estava em +2.07, contra seu batente de ±2.09): o script da câmera do professor empurrava contra
  o batente e a cabeça não respondia, e `/pepper/joints/HeadYaw` dava um rumo falso ao `visitor_approach`.
  `build_scene.py` (`patch_camera`) trabalha com o ângulo reduzido a (-π, π];
  `build_scene.py --port 23010 --only-camera` aplica isso à cena já gerada.
- No CoppeliaSim 4.10 `'.'` dentro de um objeto script é o próprio script: usar seu pai
  (`sim.getObjectParent(sim.getObject('.'))`) e `sim.getObject(path, {proxy = robot})`.
- Um erro num script de simulação **pausa a simulação sem escrever nada no terminal** (só
  `scriptState` = 11). `sam_ros2.lua` envolve init e sensing em `pcall` e escreve o erro no log.
- `nav_msgs/Odometry.covariance` deve ter exatamente 36 valores (com `{}` o script falha).
- O simROS2 4.10 não tem `rosgraph_msgs/Clock`, `sensor_msgs/JointState`, `tf2_msgs/TFMessage` nem
  `geometry_msgs/PoseStamped` (usar `sendTransform(s)` para TF).
- Sem interface (`-h`) é preciso manter o stdin aberto (`tail -f /dev/null | coppeliaSim.sh -h ...`) e mesmo assim
  a cena com o SAM não avança: usar a interface.
- Script do rosto do professor: usa `dir /b` (Windows) e uma pasta `_face animation/` que não veio;
  no Linux só escreve erros de `dir`, não bloqueia.
- O `defaultPython` do CoppeliaSim aponta para um caminho apagado: os scripts Python dentro do Coppelia não rodam.
- **Aviso "Registration" do CoppeliaSim Edu**: aparece de tempos em tempos e **congela a simulação**
  (e a remote API) até ser fechado com Cancel. `tools/nag_watch.sh` o fecha sozinho (atenção: o xdotool do
  Ubuntu 24.04 não combina `--class` com `--name`; com os dois não encontra nada e não avisa).
- Ao parar um `ros2 launch` do Nav2, verificar que não restam nós vivos: com dois Nav2 ao mesmo tempo (dois AMCL,
  dois controladores) o SAM faz qualquer coisa. `pkill -f` com um padrão que aparece na própria linha de
  comando mata o shell que o chama: usar um script separado.
- `sim.getShapeMesh` da casa inteira pela remote API (450 mil triângulos) deixa o CoppeliaSim travado:
  processar as malhas dentro dele (`sim.executeLuaCode`).
