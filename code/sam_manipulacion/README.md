<div align="center">

# sam_manipulacion

**Manipulação física do SAM no CoppeliaSim: vê o objeto, decide como pegá-lo e o levanta.**

Torso do Pepper + duas Amazing Hand · ROS 2 Jazzy · MoveIt 2 · CoppeliaSim 4.10 (Bullet)

<img src="../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_3_levantada_frente.png" width="32%" alt="Garrafa, mão direita">
<img src="../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_d525/ensayo01_3_levantada_costado.png" width="32%" alt="Banana, mão direita">
<img src="../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella_izq/ensayo02_3_levantada_frente.png" width="32%" alt="Garrafa, mão esquerda">

<sub>Pegadas <b>automáticas e físicas</b> (sem colar o objeto à mão), aprendidas de demonstrações humanas por teleoperação.<br>
Da esquerda para a direita: garrafa com a mão direita · banana com a mão direita · garrafa com a mão esquerda (modelo espelhado).</sub>

</div>

---

## Resultados num relance

| Objeto | Lugar | Mão | Demonstrações | Pegadas automáticas sustentadas |
|---|---|---|:-:|:-:|
| Banana Ø 5,25 cm, 60 g | sofá (almofada, 0,48 m) | direita | 10 | **8/10** · **8/8 na lixeira** |
| Banana Ø 5,25 cm, 60 g | mesa da cozinha | direita | 12 | **5/10** ao acaso · 3/3 em poses verificadas |
| Banana Ø 5,25 cm | mesa da cozinha | esquerda | — (espelho da direita) | **5/6** |
| Garrafa Ø 5 × 18 cm com anéis, 40 g | mesa da cozinha | direita | 11 | **9/10** · 3/3 |
| Garrafa com anéis | mesa da cozinha | esquerda | — (espelho da direita) | **5/5** |
| Garrafa com anéis | cama (elevada, 0,50 m) | direita | 5 | 2/4 fechando ao descer · **retirada** |
| **Árvore de comportamento** `clean_table` (banana direita + garrafa esquerda → lixeira) | mesa da cozinha | ambas | — | **3/3 episódios · 6/6 na lixeira**, todos na primeira tentativa |
| Árvore `clean_table` com o **detector** em `perceive` (pose percebida para pegar) | mesa da cozinha | ambas | — | episódios SUCCESS · 5/6 na lixeira (3 episódios) · percepção a 1–4 mm |
| Soltar na lixeira (girando e avançando a base) | mesa da cozinha | ambas | — | **8/8** + 4/4 |
| Detector geométrico (cabeça, RGB-D) | cozinha e sofá | — | — | ponto de pegada a **4–6 mm** da pose real |

Sem demonstrações, a pegada física automática não sustentava nenhum cilindro (0/11 com a banana). Antes disso, o
pick **com objeto colado** já funcionava na mesa da cozinha, na mesa da sala, no sofá e na cama (12/12).

> **Documento de estudo completo** (cada etapa explicada e fundamentada, com equações, evidências, problemas e
> referências): [**`docs/agarre_aprendido_por_demostracion.md`**](docs/agarre_aprendido_por_demostracion.md)

## Como funciona

```mermaid
flowchart LR
    A[Câmera RGB-D<br/>da cabeça] --> B[Nuvem de pontos<br/>em base_footprint]
    B --> C[Mesa: plano com<br/>mais pontos]
    C --> D[Objetos: grupos<br/>de voxels de 1 cm]
    D --> E[Classe, caixa orientada,<br/>ponto de pegada e alvo]
    E --> F[GMM aprendido de<br/>demonstrações]
    F --> G[IK + plano em juntas<br/>aproximação e fechamento]
    G --> H[Levantar e<br/>verificar sustentação]
    T[Teleoperação<br/>com o teclado] -. demonstrações .-> F
```

### Percepção: da imagem de profundidade ao alvo

<img src="../results/sam/percepcion/cocina_ambos/1_rgb_profundidad.png" width="100%" alt="RGB e profundidade">

<table>
<tr>
<td width="62%"><img src="../results/sam/percepcion/cocina_ambos/3_nube_pasos.png" alt="Nuvem passo a passo"></td>
<td width="38%"><img src="../results/sam/percepcion/cocina_ambos/4_objetivo.png" alt="Alvo"></td>
</tr>
<tr>
<td><sub>A nuvem passo a passo: bruta → sem o robô → mesa e faixa de objetos → objetos agrupados (em cima: vista superior; embaixo: de lado).</sub></td>
<td><sub>Caixa orientada (PCA), ponto de pegada (×), pose real (+) e alvo escolhido ().</sub></td>
</tr>
</table>

### Pegada aprendida de demonstrações

1. **Demonstrar** — uma pessoa controla uma mão com o teclado (`tools/grabar_demos.sh`) e grava pegadas que sustentam o objeto.
2. **Aprender** — `tools/demo_gmm.py` ajusta uma mistura de gaussianas sobre a pose da mão em relação ao objeto ao
   começar a fechar, o fechamento e o torso.
3. **Executar** — `teleop_demo.py --auto` amostra uma pegada, descarta as que o braço não alcança, aproxima-se em
   juntas, fecha como o humano e testa se sustenta.
4. **Espelhar** — a mão esquerda usa o modelo da direita refletido (`p_y`, `r_x` e `r_z` trocam de sinal).

<table>
<tr>
<td align="center"><img src="../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_1_llegada_frente.png" width="100%"><br><sub>1 · chegada</sub></td>
<td align="center"><img src="../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_2_cerrada_frente.png" width="100%"><br><sub>2 · fechamento</sub></td>
<td align="center"><img src="../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_3_levantada_frente.png" width="100%"><br><sub>3 · levantada (sustentada)</sub></td>
</tr>
</table>

### Soltar na lixeira: a base gira e avança

Com o objeto sustentado, a mão sobe e se recolhe junto ao corpo; a base **gira 126° no lugar** (sobre o ponto
médio do eixo das rodas, que giram o que rolariam), **avança 33 cm** até a lixeira, o torso se inclina, a
mão se abre sobre o seu centro e verifica-se que o objeto caiu dentro; depois recua e volta à sua pose exata.
Lixeiras atrás do SAM (`tools/build_house_manip.py`, `BINS`/`GIRO`); `teleop_demo.py --auto … --basurero` ou tecla `t`.

<table>
<tr>
<td align="center"><img src="../results/sam/pick/demos/basurero/fotos/auto_grasp_demo_gmm_botella/ensayo01_4_basurero_arriba.png" width="100%"><br><sub>Garrafa, mão direita (cozinha)</sub></td>
<td align="center"><img src="../results/sam/pick/demos/basurero/fotos/auto_grasp_demo_gmm_d525_izq/ensayo01_4_basurero_arriba.png" width="100%"><br><sub>Banana, mão esquerda (cozinha)</sub></td>
<td align="center"><img src="../results/sam/pick/demos/sofa/fotos/auto_grasp_demo_gmm_sofa/ensayo01_4_basurero_arriba.png" width="100%"><br><sub>Banana, mão direita (sofá)</sub></td>
</tr>
</table>

### Pegada aprendida no sofá

Assento elevado 8 cm com uma almofada (0,48 m; só na cópia de teste). Com a superfície baixa a mão só chega com
os dedos para baixo; o quadril e os **joelhos** entram na teleoperação (`z/x`, `,/.`) e no GMM. Pose base
definida pelo Ervin (`config/pose_base_sofa.json`). 10 demonstrações → `config/grasp_demo_gmm_sofa.json` → **8/10**.

<table>
<tr>
<td align="center"><img src="../results/sam/percepcion/sofa_ambos/1_rgb_profundidad.png" width="100%"><br><sub>Câmera da cabeça sobre o sofá: RGB e profundidade</sub></td>
<td align="center"><img src="../results/sam/pick/demos/sofa/fotos/auto_grasp_demo_gmm_sofa/ensayo01_3_levantada_frente.png" width="100%"><br><sub>Banana levantada (pegada automática)</sub></td>
</tr>
</table>

### Árvore de comportamento: limpar a mesa (py_trees)

A tarefa completa é decidida por uma **árvore de comportamento** (`tools/bt_clean.py`, py_trees). Suas folhas chamam as
ações do SAM, em inglês, de `tools/sam_skills.py` (classe `Sam`, com o objeto e a mão em cada chamada):
`goto`, `perceive`, `home`, `pickup` (GMM de demonstrações), `drop_in_bin`, `release`, `arm_rest`.

- **Novas tentativas:** até 3 tentativas por objeto; se não o sustenta, pula-o e registra (aceitamos falhar).
- **Lixeira:** a base **recua 25 cm antes de girar** (girando colada à mesa, um braço batia na borda),
  gira 104° e avança 10 cm. A mão esquerda solta com o **espelho exato** da postura direita.
- **Postura inicial:** a trajetória do repouso até a pose base foi **ensinada pelo Ervin** com a teleoperação (teclas `9`, `+`,
  `_`; `config/ruta_inicial_mesa_cocina.json`). O braço que não trabalha **sempre fica pendurado** na vertical.
- **Percepção com o detector** (câmera da cabeça, camada geométrica): `perceive` pede ao detector que centralize com o
  olhar cada classe conhecida (`/sam/objetivo`) e tira a média de 3 medições estáveis; `pickup` pega com essa pose (a real
  só é usada para medir o erro). Erro de posição de **1–4 mm** (banana: rumo a 1–2°). Correções para chegar a isso: a
  banana grossa saía como «botella_acostada» (agora se distinguem pela seção: o arco a deixa mais larga que alta), a
  varredura da cabeça não olhava junto ao robô (`head_pitch` 0,4), os dedos da mão eram vistos como uma «banana»
  (agora são descartados) e antes de cada tentativa o braço fica pendurado para não tapar o objeto.

```bash
python3 sam_manipulacion/tools/bt_clean.py --place mesa_cocina --episodes 3
```

Resultado com a pose real: 3 episódios `SUCCESS`, **6/6 objetos na lixeira na primeira tentativa**. Com o detector (`mesa_cocina_v4…v8`): todos os episódios `SUCCESS`; 3 episódios completos com 5/6 na lixeira, e nas execuções curtas de ajuste as falhas foram ao soltar (objeto contra a parede da lixeira), já corrigidas soltando mais ao fundo. A primeira versão (girando
primeiro) deu 5/6. Evidências em `results/sam/bt/mesa_cocina_v*/` (uma pasta por versão): árvore, registro de cada tick (`bt.log`), ações
(`acciones.jsonl`), episódios e fotos.

<p align="center"><img src="../results/sam/bt/mesa_cocina_v8_detector_parcial/arbol_clean_table.png" width="85%"></p>

<table>
<tr>
<td align="center"><img src="../results/sam/bt/mesa_cocina_v3_pose_real/fotos/01_banana_2_lifted_front.png" width="100%"><br><sub>pickup: banana, mão direita</sub></td>
<td align="center"><img src="../results/sam/bt/mesa_cocina_v3_pose_real/fotos/02_botella_delgada_2_lifted_front.png" width="100%"><br><sub>pickup: garrafa, mão esquerda</sub></td>
<td align="center"><img src="../results/sam/bt/mesa_cocina_v3_pose_real/fotos/02_botella_delgada_3_bin_top.png" width="100%"><br><sub>drop_in_bin: mão esquerda espelhada</sub></td>
</tr>
</table>

Como se decide e quem orquestra (árvore de decisão vs. árvore de comportamento, as três camadas e as decisões
pendentes): [`docs/arbol_y_orquestador.md`](docs/arbol_y_orquestador.md).

### Cama: garrafa (retirada)

Cama elevada 11 cm sobre quatro cubos (colchão a 0,50 m) e SAM 5 cm mais perto (só na cópia de teste). Com a
mão esquerda não saiu nenhuma demonstração; com a direita, 5 → `config/grasp_demo_gmm_cama.json`. O automático
chega a 1–3 mm da pegada, mas ao fechar os dedos inclinam a garrafa e, a 13 cm da borda, ela cai no chão: 0/12
fechando parado, 2/4 fechando enquanto desce 3 cm. **Decisão do Ervin: a garrafa na cama fica retirada**
(comentada em `build_house_manip.py`). As modificações do cenário, com seus valores e fotos, estão em
[`docs/modificaciones_escenario.md`](docs/modificaciones_escenario.md) para levá-las à casa completa.

<table>
<tr>
<td align="center"><img src="../results/sam/escenario/cama/cama_general.png" width="100%"><br><sub>Cama elevada, SAM e lixeiras</sub></td>
<td align="center"><img src="../results/sam/escenario/cama/cama_cubo_pata.png" width="100%"><br><sub>Cubo sob um pé (11 cm)</sub></td>
<td align="center"><img src="../results/sam/pick/demos/cama/fotos/auto_grasp_demo_gmm_cama/ensayo01_3_levantada_frente.png" width="100%"><br><sub>Garrafa sustentada (automático, fechando ao descer)</sub></td>
</tr>
</table>

### Pick com objeto colado em lugares baixos

<table>
<tr>
<td align="center"><img src="../results/sam/pick/banco/mesa_sala/lata_pegar/fotos/rep0_3_levantada_costado.png" width="100%"><br><sub>Mesa da sala</sub></td>
<td align="center"><img src="../results/sam/pick/banco/sofa/botella_delgada_pegar/fotos/rep2_3_levantada_frente.png" width="100%"><br><sub>Sofá</sub></td>
<td align="center"><img src="../results/sam/pick/banco/cama/cintura_pegar/fotos/rep0_3_levantada_costado.png" width="100%"><br><sub>Cama</sub></td>
</tr>
</table>

## Início rápido

```bash
cd ~/Documents/Repos/Phd-IA368-Project-coppelia
sam_manipulacion/tools/levantar_gui.sh                                   # CoppeliaSim + ponte + MoveIt + detector
python3 sam_manipulacion/tools/percepcion_figuras.py --escena ambos      # figuras de percepção
sam_manipulacion/tools/grabar_demos.sh --objeto botella_delgada          # gravar demonstrações (teclado)
sam_manipulacion/tools/grabar_demos.sh --objeto botella_delgada \
    --auto sam_manipulacion/config/grasp_demo_gmm_botella.json --ensayos 10 --fotos   # pegadas automáticas
```

## Conteúdo deste README

- [O que há](#o-que-há) · [Ponte](#ponte-sam_bridge) · [Usar](#usar) · [Na casa do Kevin](#na-casa-do-kevin-toolsbuild_house_manippy--sceneshouse_manipttt)
- [Posturas da Amazing Hand](#posturas-da-amazing-hand-toolshand_posturespy--confighand_posturesyaml) · [Detecção de objetos](#detecção-de-objetos-e-olhar-camada-1-sem-ia-ros2-run-sam_manipulacion-detector)
- [Pick na mesa da cozinha](#pick-na-mesa-da-cozinha-2026-11-25) · [Testes mais rápidos](#testes-mais-rápidos-2026-11-25) · [Lugares baixos](#lugares-baixos-mesa-da-sala-sofá-e-cama-2026-11-25)
- [Pegada física com GMM por exploração](#pegada-física-com-gmm-2026-11-25-em-andamento) · [Pegada aprendida de demonstrações](#pegada-física-aprendida-de-demonstrações-humanas-2026-11-25)

---

# Diário técnico

SAM (o robô do professor) é o torso do Pepper com duas **Amazing Hand** sobre uma base diferencial. Este
pacote leva ao SAM a manipulação que fizemos com o Pepper no Gazebo + MoveIt. **Só manipulação:** a base
fica fixa e a navegação é do Kevin (`sam_coppelia`). A cena do CoppeliaSim é a fonte da verdade: o URDF
é gerado a partir dela e a ponte só publica o que a cena mede.

## O que há

| Arquivo | O que faz |
|---|---|
| `tools/export_scene.py` | Lê da cena (sem modificá-la) as juntas do SAM e as duas mãos → `config/sam_export.json` + malhas STL |
| `tools/make_urdf.py` | URDF do SAM = URDF do Pepper (sem alterá-lo) com as juntas levadas à cena, sem a mão/rodas do Pepper, com a base do SAM e as Amazing Hand → `urdf/sam.urdf` |
| `tools/check_fk.py` | FK do URDF contra a cena em posturas aleatórias |
| `tools/build_scene_manip.py` | Cena mínima (chão + SAM com base fixa) enquanto a casa não estiver pronta |
| `sam_manipulacion/bridge.py` (`sam_bridge`) | Ponte CoppeliaSim ↔ ROS 2 em modo passo a passo |
| `tools/bridge_check.py` | Trajetórias para braços e mãos pela ponte; continuidade de `/pepper/joint_states` |
| `tools/make_srdf.py`, `tools/collision_pairs.py` | SRDF do SAM a partir do do Pepper + pares que sempre colidem (amostragem no move_group) |
| `tools/moveit_check.py` | O MoveIt planeja e executa metas de posição; o punho é medido na cena |
| `config/cameras.yaml`, `tools/add_cameras.py` | Câmeras RGB-D do Gazebo (cabeça de perto, uma em cada punho): frames no URDF e sensores na cena |
| `tools/camera_check.py` | Localiza a caixa com a nuvem de uma câmera e a compara com a cena (`--pregrasp L/R` para as de punho) |
| `tools/hand_postures.py` | Posturas da mão sem colisões entre dedos e seu ponto de pegada → `config/hand_postures.yaml` |
| `sam_manipulacion/detector.py`, `percepcion.py` | Detector geométrico de objetos e olhar da cabeça (`ros2 run sam_manipulacion detector`) |
| `tools/detector_check.py` | Detector contra a cena: classe e ponto de pegada de cada objeto |
| `tools/export_body.py` | Colisão do corpo (braços, cabeça, torso, quadril) com as formas respondables do SAM → `meshes/sam_body/`, `config/sam_body.json` (make_urdf.py as usa em vez das do Pepper) |
| `sam_manipulacion/agarre.py` | Pegada lateral (palma vertical): IK própria do braço com orientação, ponto de contato das pontas dos dedos, altura mínima sobre a superfície |
| `tools/pick_check.py` | Pick em um lugar da casa (`--lugar`): detector → IK → pré-pegada com MoveIt → descer → colar ou pegada física → levantar |
| `tools/build_house_manip.py` | Cópia de manipulação da casa do Kevin com o SAM diante de um lugar (`--lugar mesa_cocina/mesa_sala/sofa/cama`) → `scenes/house_<lugar>.ttt`; com `--liviana`, bancada de testes (só o SAM, o móvel e os objetos) → `scenes/banco_<lugar>.ttt` |
| `tools/sim_stack.sh` | Pilha de simulação isolada sem interface (CoppeliaSim, ponte, move_group, detector) com sua porta e `ROS_DOMAIN_ID`, para rodar testes em paralelo |
| `config/arm_postures.yaml` | Posturas de braço próprias do SAM (`arms_down` do Pepper enfia o polegar na pelve) |
| `tools/teleop_demo.py`, `tools/grabar_demos.sh` | Teleoperação de uma mão com o teclado (demonstrações) e modo `--auto` que executa pegadas do GMM |
| `tools/demo_gmm.py` | GMM de pegadas a partir das demonstrações (frame plano, pose de aproximação, espelho para a outra mão) |
| `tools/percepcion_figuras.py` | Figuras da percepção: RGB, profundidade, histograma de z, nuvem passo a passo, alvo |
| `tools/levantar_gui.sh` | CoppeliaSim com interface (bancada), ponte, move_group e detector com um comando |

## Ponte (`sam_bridge`)

Em cada passo da simulação (50 ms) escreve o ponto de trajetória correspondente, chama `sim.step()`, lê as
39 juntas e publica, com o mesmo carimbo de tempo de simulação:
- `/pepper/joint_states`;
- `/clock`;
- TF `odom → base_footprint`.

Serve `FollowJointTrajectory` com os nomes do Gazebo:
- `/pepper/{LeftArm,RightArm,Head,Pelvis,LeftHand,RightHand}_controller/follow_joint_trajectory`;
- as mãos com 12 juntas cada uma: `[L|R]{Index,Middle,Ring,Thumb}{Abd,Prox,Dist}`.

**Por que uma ponte em Python e não os joint states só no ROS:**
- O ROS veria o braço onde o mandou, não onde está. Não veria colisões, o braço cedendo pelo peso nem um dedo
  travado contra o objeto, e o pick depende dessa medida.
- simROS2 4.10 não traz `JointState`, `PointCloud2`, mensagens de trajetória nem ações.
- Em modo passo a passo a simulação espera a ponte, então nenhum estado se perde.

## Usar

```bash
# 0. (uma vez, ou quando a cena mudar) CoppeliaSim 4.10 aberto COM interface, ZMQ em 23000
python3 sam_manipulacion/tools/build_scene_manip.py --lca "/ruta/LCA refroma5.ttt"   # → scenes/sam_manip.ttt
xacro $(ros2 pkg prefix pepper_description)/share/pepper_description/urdf/pepper_robot.urdf.xacro > /tmp/pepper.urdf
python3 sam_manipulacion/tools/export_scene.py --pepper-urdf /tmp/pepper.urdf       # malhas + sam_export.json
python3 sam_manipulacion/tools/export_body.py                                       # colisão do corpo do SAM (antes de make_urdf)
python3 sam_manipulacion/tools/make_urdf.py --pepper-urdf /tmp/pepper.urdf
python3 sam_manipulacion/tools/make_srdf.py --pepper-srdf .../pepper_moveit_config/config/pepper.srdf
# 1. com a cena carregada e SEM Play (a ponte a inicia passo a passo)
ros2 launch sam_manipulacion bridge.launch.py
ros2 launch sam_manipulacion move_group.launch.py          # rviz:=true
```

**Requisitos e arquivos que não vão para o repositório:**
- **CoppeliaSim com interface:** sem ela, a cena com o SAM não avança.
- **Malhas:** `meshes/` não é enviado porque vem do modelo do professor, como os `.ttt`/`.ttm`. É regenerado com
  `export_scene.py`.

## Na casa do Kevin (`tools/build_house_manip.py` → `scenes/house_manip.ttt`)

Cópia de `sam_coppelia/scenes/scene_house_sam.ttt`; o arquivo do Kevin não é modificado. Inicialização:

```bash
source /opt/ros/jazzy/setup.bash   # CoppeliaSim com ROS 2 carregado: sam_ros2.lua do Kevin publica /sam/odom, /sam/scan e TF
~/CoppeliaSim/coppeliaSim.sh -f sam_manipulacion/scenes/house_manip.ttt        # sem Play
ros2 launch sam_manipulacion bridge.launch.py casa:=true
ros2 launch sam_manipulacion move_group.launch.py
```

**Disposição da cena:**
- O SAM está de frente para o **balcão da cozinha** (`countertop`, superfície a 0,98 m, 7 cm acima do ombro), entre duas
  banquetas, com a frente da base a 3 cm da borda. A base é fixa.
- A frente da base se projeta 0,28 m à frente de `base_footprint` e os ombros ficam 0,06 m atrás. Só com o
  torso inclinado (`HipPitch` −0,3) a palma chega para baixo a objetos a 3–12 cm da borda. De lado se alcança
  muito menos.
- `countertop` não tem colisão, então se adiciona uma caixa invisível com a sua pegada.

**Motor: Bullet, o do Kevin.** Com MuJoCo a navegação tem conflitos. Na cópia de manipulação, o Bullet
trabalha com **400 iterações do solver** em vez de 100.

Deformação da cadeia do braço com a mão de 0,7 kg; palma medida contra o URDF com os mesmos ângulos:

| Bullet | Desvio da palma | Velocidade |
|---|---|---|
| 100 iterações, 5 ms (Kevin) | 4–14 mm, 0,8–2,5° | 0,70× |
| **400 iterações, 5 ms** | **0,2–2,5 mm, ≤ 0,5°** | 0,63× |
| 400 iterações, 2 ms | ≤ 0,4 mm | 0,48× |
| 100 iterações, 1 ms | ≤ 0,5 mm | 0,47× |

Além disso, a ponte publica cada nuvem no frame **medido** da sua câmera (`<óptico>_medido`): a pose real do
sensor na cena, não a do URDF. Assim a percepção não depende de a cadeia ceder.

| Teste no balcão (Bullet, 400 iterações) | Resultado |
|---|---|
| Câmera da cabeça, caixa a 3–9 cm da borda | 6/6 vistas; **0,8–0,9 mm** se é vista inteira, 16–19 mm na borda do campo (falta girar a cabeça) |
| Câmera do punho esquerdo em pré-pegada (torso −0,3) | mesa a +0,5 mm (100 iterações e frame do URDF: +6 a +14 mm); caixa ~6 mm (vista parcial); pré-pegada com palma para baixo planejada em 3/6 |

**Limite físico: `ShoulderRoll` não sustenta o braço horizontal ao lado.** Seu torque máximo é 2,67 N·m. Com a
Amazing Hand de 0,7 kg fica no limite de torque e oscila entre 13° e 73°, com qualquer motor. A Amazing Hand
real pesa 0,4 kg.

## Posturas da Amazing Hand (`tools/hand_postures.py` → `config/hand_postures.yaml`)

Com a simulação parada, as 12 juntas são colocadas em cada postura candidata e verifica-se com `sim.checkCollision`,
sobre as malhas da cena, que nenhum dedo entre em outro nem uma ponta de dedo na palma. As peças unidas por uma
junta (duas falanges do mesmo dedo, palma e nó do dedo) não contam: suas malhas se sobrepõem ao dobrar e o CoppeliaSim
também não as faz colidir.

É necessário porque a cena desliga as colisões internas da mão e o SRDF não as verifica, então as posturas
têm de ser válidas por construção. A mão direita usa a **abdução espelhada**: com as mesmas juntas, sua
pinça ficava com as pontas dos dedos a 24,7 mm. As posturas vão também para o SRDF como `group_state` de `left_hand` e
`right_hand`.

| Postura | Colisões (esq./dir.) | Ponto de pegada no punho (mm) | Abertura |
|---|---|---|---|
| abierta | 0 / 0 | (147, 0, −22) | 215 mm |
| preforma_pinza | 0 / 0 | (120, ∓27, −74) | 140 mm |
| **pinza** (indicador + polegar; médio e anelar dobrados) | 0 / 0 | (103, ∓26, −66) | pontas a 6 mm |
| preforma_fuerza | 0 / 0 | (143, 0, −55) | 119 mm |
| **fuerza** (4 dedos e polegar oposto, fechamento vazio) | 0 / 0 | (83, 0, −47) | 55 mm |

## Detecção de objetos e olhar (camada 1, sem IA): `ros2 run sam_manipulacion detector`

O nó `sam_manipulacion/detector.py` usa a biblioteca `sam_manipulacion/percepcion.py`, portada de
`tools/objetos/percepcion.py` do Gazebo. Trabalha com a nuvem da câmera de perto da cabeça, em base_footprint:
1. **Remove o próprio robô:** cápsulas ao redor de antebraços e mãos, a partir da TF.
2. **Superfície:** o plano horizontal com mais pontos, sem usar a pose conhecida do balcão.
3. **Objetos:** grupos conexos sobre a superfície, a ≤ 1,2 m do robô.
4. **Classe e ponto de pegada de cada objeto:**
   - **bola ou caixa:** distinguem-se pela planicidade de cima; o ponto é o centro da extensão da face de
     cima, com limiar de 3 mm;
   - **garrafa:** ajuste de círculo aos últimos 5 cm. Da cabeça a tampa não é vista, e o centro do que estava
     em cima caía um raio, 33 mm, em direção à câmera;
   - **banana:** o critério do Gazebo, corrigido perpendicularmente ao eixo com a extensão da face de cima.

Publica `/sam/objetos` (JSON) e `/sam/objetos_markers`, com o alvo pedido em `/sam/objetivo` (uma classe ou "").

**Olhar:**
- **Sem alvo:** varredura da cabeça em duas fileiras, porque a câmera está inclinada 0,5 rad para baixo e a
  parte de cima de uma garrafa sobre o balcão fica fora da imagem.
- **Com alvo:** a cabeça o centraliza apontando para o seu **centro**, não para o seu ponto de pegada. Ao centralizar a tampa da
  garrafa a cabeça subia a −40° e a garrafa deixava de ser vista inteira.
- **Rastreamento:** o alvo é mantido mesmo que mude a classe vista, se está a < 5 cm do último.
- **Alcance:** o alvo é escolhido a ≤ 0,6 m. A casa tem uma banana visual, sem física, a 0,93 m.
- **«estável»:** a cabeça está parada e o alvo a < 6° do centro, ou a < 12° se a cabeça está num limite.

| `detector_check.py`: 4 objetos sobre o balcão, 5 disposições aleatórias | Estável e classe correta | Erro do ponto de pegada |
|---|---|---|
| caixa 5 cm | 4/5 (falha sempre a disposição inicial, sem explicação) | 2,1 mm (máx 2,8) |
| bola 6 cm | 5/5 | 3,9 mm (máx 4,5) |
| garrafa em pé 20 cm | 5/5 | 0,3 mm (máx 0,4) |
| banana (prisma 17 cm) | 5/5 | perpendicular ao eixo 1,1–1,3 mm (ao longo, ~15 mm) |

## Resultados na cena mínima (2026-11-24, `sam_manip.ttt`, motor MuJoCo salvo onde indicado)

| Teste | Resultado |
|---|---|
| URDF do Pepper tal qual contra a cena (`check_fk`, 30 posturas) | Braço esq. ≤ 3,4 mm; **braço dir. 15–19 mm**: o eixo de `RElbowRoll` do SAM está girado 7,4° em relação ao do Pepper |
| URDF do SAM contra a cena (30 posturas, 39 juntas, incluídas as 24 das mãos) | **0,00 mm e 0,00°** |
| Ponte, 10 posturas aleatórias por braço (sem mesa) | 20/20; erro de junta mediano **0,01° / 0,04°**, máx 1,3° (Bullet: 1,1° / 0,6°, máx 3,4°) |
| Mãos, 5 posturas (aberta, média, fechada, abdução ±0,3) | **0,00–0,01°** (Bullet: o polegar ficava a 10–30°, colidindo com a palma) |
| `/pepper/joint_states` | uma mensagem a cada 50,0 ms de simulação, **0 lacunas, 0 retrocessos** |
| MoveIt, 10 metas de posição por braço (esfera de 1 cm, mesa na cena) | **19/20** (1 plano rejeitado por `ValidateSolution`); punho real ao planejado **0,0 mm** de mediana, máx 1,9 mm (Bullet: 7,4 mm) |
| Câmera da cabeça (`depth_cerca`), caixa de 5 cm em 8 posições | 8/8 vistas; erro XY mediano **2,1 mm**, Z ≤ 0,2 mm; 21,7 mm quando a caixa fica na borda do campo (y = −0,18 com a cabeça para a frente) |
| Câmeras de punho, pré-pegada com palma para baixo | mesa a ≤ 1,2 mm (Bullet: +6 a +14 mm); caixa: Z ≈ 0, XY 6–36 mm (vista parcial da face superior e dedos na imagem; falta o filtro da mão) |
| Velocidade | ≈ 2,2× tempo real com janela (Bullet, sem câmeras) |

## Descobertas

1. **O braço direito do SAM não é exatamente o do Pepper.** `RElbowRoll` está girado 7,2° e `RWristYaw`
   deslocado 4 mm. Por isso o URDF toma as juntas da cena.
2. **Juntas com limites que não contêm o 0.** Ao colocar «tudo em 0», a cena deixa `ShoulderRoll` e
   `ElbowRoll` em 0,5°. O exportador usa a postura real (`q_ref`); senão, o braço inteiro fica deslocado 1,6 mm.
3. **`arms_down` do Pepper não serve no SAM.** A Amazing Hand é maior e o polegar entra na pelve.
   Ver `config/arm_postures.yaml`.
4. **Com Bullet a cadeia do braço cede sob o peso da mão (0,7 kg).** As juntas são restrições
   moles: a palma ficava até 7 mm e 1,6° fora de onde dizem os ângulos medidos. O erro cresce a partir
   do ombro: 2 mm no cotovelo e 5,7 mm no punho. Por isso a câmera do punho via a mesa 6–14 mm mais alta.
   **Com MuJoCo, 0,00 mm**, porque resolve em coordenadas articulares.
5. **MuJoCo com as colisões internas do SAM é instável.** Usa o envoltório convexo de cada malha, o da
   palma se sobrepõe às falanges, e os dedos saltavam 20–75° e o braço 40° em 0,2 s. As colisões internas
   são desligadas (byte local da máscara a 0): o SAM continua colidindo com a mesa e os objetos. As colisões
   consigo mesmo o MoveIt evita e, entre dedos, as posturas da mão.
6. **O limite de uma junta cede sob carga (Bullet).** `LShoulderRoll` chegou a 0,0055 com limite 0,0087 e
   o MoveIt rejeitava o estado inicial. O URDF abre os limites em 0,01 rad.
7. **Porta ocupada pelo script do professor.** Seu script principal abre o remote API antigo na porta
   23000, a do ZMQ, e a simulação trava ao iniciar; a cena de manipulação o remove, como o Kevin faz
   na casa. O script da câmera do rosto movia a cabeça por conta própria e também foi removido.
8. **Carimbo de tempo:** com `floor(t)` separado, t = 32,9999999 dava um retrocesso de 1 s. Arredonda-se em
   nanossegundos totais.
9. **Não mover os braços com trajetórias diretas perto da mesa:** em linha reta pelas juntas a mão varre
   a mesa e fica travada. A volta ao repouso é planejada pelo MoveIt, e a cena é salva com os braços para baixo.

## Pendente

- Câmeras de punho: remover da nuvem os pontos da própria mão e estimar com vista parcial (`percepcion.py`).
- Medir o ritmo com MuJoCo e as três câmeras.
- Kevin: confirmar que a navegação não muda com 400 iterações do Bullet se as duas cenas forem unidas.
- Pré-pegada junto ao balcão: hoje o MoveIt a planeja em 3/6 casos.
- Integrar a cabeça com o script da câmera do Kevin: na cópia de manipulação foi removido porque movia a
  cabeça por conta própria.
- YOLO (camada 2) para nomear objetos: quando houver objetos com textura (YCB) e pedidos por nome; instalação à parte.
- Pick com pegada física e, se não funcionar, objeto colado à mão.
- A casa do Kevin (mesa da cozinha): falta `scene_house.zip` nesta máquina.

## Pick na mesa da cozinha (2026-11-25)

Cena: `build_house_manip.py --lugar mesa_cocina` → `scenes/house_mesa_cocina.ttt`.
- A mesa é a da sala de jantar, junto à cozinha (`dinertable`, 0,70 m); na cozinha só há o balcão.
- O SAM fica diante do lado sul, com a base 4 cm sob o tampo (`E` = 0,25 m: a base mede 0,23 m de altura e o
  torso se projeta 0,20 m).
- Foi removida a cadeira do meio desse lado.
- No MoveIt carrega-se só o tampo (0,62–0,71 m).

O balcão (0,98 m) foi retirado como lugar de coleta: fica 7 cm acima do ombro.

Ciclo de `tools/pick_check.py`, em modo colar (como DetachableJoint no Gazebo):
1. detector da cabeça;
2. IK própria (pegada lateral com a palma vertical; inclinação do torso conforme o objeto: −0,15, 0 ou −0,3);
3. pré-pegada com MoveIt;
4. descer;
5. critério estrito;
6. colar à palma (sem colisão enquanto está colado) e fechar até tocar;
7. levantar 6 cm;
8. voltar pela trajetória do MoveIt ao contrário.

| Objeto | Levantados / executados | Erro do TCP | Falhas |
|---|---|---|---|
| caixa 5 cm | 4/4 (de 6) | 0,6–2,4 mm | 2 sem plano até a pré-pegada |
| bola 6 cm | 2/2 (de 4) | 1,7–1,9 mm | 2 sem detecção estável |
| caneca com alça | 4/4 | 1,1–2,5 mm | — |
| garrafa fina 5 × 18 cm | 4/4 | 3,9–4,9 mm | — |
| objeto com cintura 16 cm | 3/3 (de 4) | 5,4–5,7 mm | 1 sem plano até a pré-pegada |
| banana (prisma 17 cm) | 2/2 (de 4) | 17–19 mm, ao longo do eixo | 2 sem IK cruzando o eixo |

Na caneca, «empurrão ao descer» marca 15 mm em todas as repetições. É a distância entre o centro do corpo e
o frame do objeto, não um empurrão real.

A pegada física (sem colar) não é confiável com a Amazing Hand nessas posturas:
- a pinça toca de lado só com as pontas dos dedos;
- a bola sai voando;
- a caixa foi sustentada em 2 de 3 tentativas.

Lugares baixos (mesa da sala, 0,38 m; assento dos sofás, 0,40 m; colchão, 0,38 m; medidos com um sensor de
profundidade zenital):
- Com quadril −0,7 e joelho −0,5 e os dedos para baixo, o SAM alcança uma faixa ampla.
- O SAM não tem pitch de punho e as pontas dos dedos ficam 66 mm abaixo do TCP: o TCP não desce de uns 8 cm acima da
  superfície. Só servem objetos de uns 9 cm ou mais.

Pendente:
- falhas de plano até a pré-pegada (−2);
- detecção da bola (2 de 4);
- banana em outras orientações.

## Testes mais rápidos (2026-11-25)

Medido com a mesa da sala (fator = segundos de simulação por segundo de relógio):

| Configuração | Fator |
|---|---|
| Casa completa, com ponte, MoveIt e detector (antes) | 0,44 |
| Casa completa, sem ROS | 0,78 |
| Bancada de testes (`--liviana`), sem ROS | 1,9 |
| Bancada com ponte em lote e só a câmera da cabeça a 5 Hz | 1,26 |

Por passo de 50 ms, antes: física ~26 ms; ~100 chamadas ZMQ avulsas da ponte, 28–35 ms; câmeras ~20 ms (10 das
de punho, que o pick não usa). Mudanças:
- **Bancada de testes** (`build_house_manip.py --liviana`): o SAM, o móvel do lugar (tirado de `/house`), o chão,
  as luzes e os objetos. Removem-se também `scene_setup` e `objects_Locator`, que procuram `/house` (sem a casa
  falhavam e a simulação ficava em pausa).
- **Script do rosto** (`/Sam/Face`) removido em todas as cópias: procura `_face animation/` junto à cena (não
  está no repositório) e a cada passo fazia `io.popen('dir …')` e `print`, sem animar nada.
- **Ponte em lote**: um script de personalização criado ao conectar (`sam_bridge_lote`) lê e escreve todas as
  juntas em uma chamada (0,7 ms em vez de 28).
- **Câmeras**: `bridge.launch.py camaras:=depth_cerca:5` publica só a da cabeça a 5 Hz (o detector a lê a
  2 Hz).
- **pick_check**: esperas em tempo de simulação e MoveIt a 0,8 de velocidade (`--vel`).
- **Em paralelo**: `tools/sim_stack.sh up <n> <escena> [args del detector]` sobe uma pilha sem interface na
  porta 23000 + 10n com `ROS_DOMAIN_ID` 40 + n. Duas pilhas ao mesmo tempo levam o mesmo que uma (114 e 118 s contra
  112 s, 4 repetições cada); cada simulação ocupa ~1 núcleo.

Mesmos resultados na bancada e na casa (cintura na mesa da sala: detecção 2,5/2,5/1,7/3,4 mm nos
dois). A validação final é feita na casa.

## Lugares baixos: mesa da sala, sofá e cama (2026-11-25)

Decisão do Ervin: nos lugares baixos, só objetos altos. Pegada com os dedos para baixo
(`agarre.orientation(modo="abajo")`, torso a 43° com quadril −0,4 e joelho −0,35). Lugares em
`build_house_manip.PLACES` (medidos com as malhas):
- mesa da sala: tampo a 0,372 m;
- sofá: assento a 0,40 m, entre braços de 0,70 m;
- cama: colchão de 0,33–0,39 m.

Pré-forma (`agarre.down_grasp`): com os dedos para baixo o polegar fica acima do TCP, do lado oposto ao indicador.
Na pré-forma da pinça (35 mm do eixo) virava a garrafa. Escolhe-se a pré-forma mais fechada sem que nenhum dedo
entre no objeto ao descer. A caneca (9 cm) não entra, porque o TCP fica a ≥ 8,8 cm; foi substituída por uma lata de
6,6 × 12,2 cm.

Detector:
- superfícies a partir de 0,30 m (antes 0,40);
- `head_pitch:=0.45`: a garrafa fica quase embaixo do rosto;
- cápsulas do peito, da cabeça e dos braços: com o torso inclinado o peito aparecia como objeto;
- «em pé» a partir de 10,5 cm de altura;
- em superfícies irregulares (colchão), o tampo é o percentil 99 da faixa de ±3 cm.

`pick_check` agora compara o TCP com o objeto depois de descer e exige que continue em pé (antes uma garrafa
virada contava).

Folga dos dedos (`agarre.down_options` + `down_clear`): para cada pré-forma, da mais fechada à mais aberta,
e com o TCP até 3 cm mais alto, resolve-se a IK e verificam-se com a FK os dedos durante a descida contra o
cilindro do objeto. Exigem-se 8 mm. A mão fica até ~15° fora da vertical, e a base do polegar (25 mm do
eixo, 83 mm acima do TCP) roçava a tampa da garrafa. Antes de mudar a postura do quadril, valida-se o
corpo com o objeto na cena do MoveIt.

Resultados finais, 4 repetições por objeto (levantados; erro do TCP contra o objeto):

| Lugar | Garrafa 5 × 18 cm | Lata 6,6 × 12,2 cm | Cintura 16 cm |
|---|---|---|---|
| Mesa da sala (bancada) | 4/4 (0,8–3,4 mm) | 3/4 (0,5–1,6 mm) | 4/4 (0,5–4,1 mm) |
| Sofá (bancada) | 4/4 (1,3–3,0 mm) | 4/4 (1,6–3,2 mm) | 4/4 (1,2–2,6 mm) |
| Cama (bancada) | 4/4 (1,1–3,7 mm) | 3/4 (1,1–5,3 mm) | 4/4 (0,8–5,4 mm) |
| Mesa da sala (casa completa) | 4/4 (0,7–3,7 mm) | 4/4 (0,9–2,2 mm) | 4/4 (0,4–4,6 mm) |

Resultados em `results/sam/pick/banco/` e `results/sam/pick/casa/`; foram rodadas 4 pilhas em paralelo. Falhas:
- mesa da sala, lata: 1 sem plano do MoveIt até a pré-pegada (−2);
- cama, lata: 1 vez a lata deslizou 15 cm antes de descer, após a execução da garrafa; não se reproduziu com a
  pilha recém-iniciada. O relatório agora registra o deslocamento do objeto por fase (`desplazamiento_mm`).

## Pegada física com GMM (2026-11-25, em andamento)

`tools/grasp_gmm.py` e `pick_check.py --explorar` / `--gmm`. Geram-se tentativas na simulação (sem colar),
ajusta-se um GMM por combinação de pré-forma e postura sobre [largura, altura, θ] das pegadas sustentadas (2 s
levantado), e propõem-se pegadas por GMR condicionado ao objeto. θ inclui:
- altura;
- deslocamento em relação ao eixo;
- rumo da mão (eixo z do punho, `ArmIK(heading_axis=2)`);
- pré-forma;
- postura;
- aperto;
- ordem de fechamento.

Cada repetição testa até 8 θ e executa o primeiro com IK e folga. O relatório registra os contatos de cada
parte da mão durante o fechamento (`checkCollision`), os contatos dinâmicos do objeto (`getContactInfo`) e o
alvo, a posição e o torque de cada junta.

Descobertas:
- **A garrafa perdia a dinâmica** (`dynamicFlag` 0) depois de cair da mesa: flutuava e nem os dedos nem a
  gravidade a moviam; `resetDynamicObject` não a recupera. Agora `pick_check` a substitui por uma cópia. As
  rodadas anteriores com a garrafa na bancada podem ter rodado com a garrafa fixa (o «empurrão 0» não vale).
- **Rodada 0 + rodada 1** (θ aleatório, 157 tentativas válidas): 16 sustentadas, todas com o objeto com cintura (sua
  cabeça fica presa nos dedos); cilindros (garrafa, lata) 0 de ~65. GMM: `config/grasp_gmm_r1.json`.
- **Contatos nos cilindros**: o polegar e os dedos quase nunca ficam os dois em contato no final (0/29 e
  1/36). O objeto desliza 30–50 mm ao fechar. Testado sem sucesso (0/31, 0/30, 0/27):
  - TCP centralizado;
  - fechar os dedos primeiro;
  - dedos só até o contato e depois o polegar (parede);
  - atrito do objeto de 1,0.

  Com os dedos para baixo, as pontas fecham em arco (o indicador sobe de 7 cm abaixo do TCP e o polegar desce de
  cima) e roçam o cilindro de lado antes de se opor: empurram-no em vez de apertá-lo.
- **Mão inclinada** (θ `tilt`, `ArmIK(up_vec=…)`, verificação dos dedos contra a superfície com a pose real):
  alcança até 40° para o lado do polegar; rodada 2 com cilindros: 0/61.
- **Teste com o objeto fixo** (`--fijo`): os dedos apertam SIM. Torque de 0,5 N·m (limite) nas proximais do
  indicador, do médio e do polegar, e contatos de 50–120 N. O problema é dinâmico: o objeto (30–80 g) desliza com o
  primeiro contato antes de ficar apertado.
- **Fechamento rápido** (0,3 e 0,15 s): lança o objeto para fora da mesa (cai 40 cm) na maioria das tentativas; uma
  garrafa subiu 114 mm e não aguentou 2 s.
- GMM `config/grasp_gmm_r2.json` (rodadas 0–2): só aprende a cintura.

## Pegada física aprendida de demonstrações humanas (2026-11-25)

**Documento de estudo completo** (percepção com nuvem de pontos e imagens de profundidade, IK, teleoperação, GMM,
espelho para a outra mão, resultados, problemas e referências): [`docs/agarre_aprendido_por_demostracion.md`](docs/agarre_aprendido_por_demostracion.md).

Sem demonstrações, a pegada física automática não sustentava cilindros (0/11 com a banana). Com teleoperação por
teclado foram gravadas pegadas humanas e ajustou-se um GMM sobre elas; o robô depois pega sozinho amostrando do GMM.

| Objeto (cena `banco_mesa_cocina.ttt`) | Mão | Demonstrações sustentadas | Pegadas automáticas sustentadas |
|---|---|---|---|
| Banana Ø 5,25 cm, 60 g | direita | 12 | 5/10 (aleatórias); 3 poses verificadas em `config/poses_banana_exitosas.json` |
| Banana Ø 5,25 cm | esquerda (GMM da direita espelhado) | — | 5/6 (poses verificadas espelhadas) |
| Garrafa Ø 5 cm × 18 cm com dois anéis Ø 5,8 cm, 40 g | direita | 11 | **9/10** |
| Garrafa com anéis | esquerda (GMM da direita espelhado) | — | **5/5** |

Ferramentas:

```bash
sam_manipulacion/tools/levantar_gui.sh                       # CoppeliaSim (bancada), ponte, move_group e detector
sam_manipulacion/tools/grabar_demos.sh [--lado L] [--objeto botella_delgada] [--practica]   # teleoperação
python3 sam_manipulacion/tools/demo_gmm.py fit --objeto botella_delgada --variante anillos --out config/grasp_demo_gmm_botella.json
sam_manipulacion/tools/grabar_demos.sh --objeto botella_delgada --auto sam_manipulacion/config/grasp_demo_gmm_botella.json --ensayos 10
```

- `tools/teleop_demo.py`: uma mão com o teclado (w/s/a/d/r/f, q/e, i/k, u/o; c/v fechamento; l levantar e gravar;
  n objeto novo; 0 pose base). Grava em `results/sam/pick/demos/demos.jsonl` (pose da mão em relação ao objeto
  antes de levantar, fechamento, torso, se sustentou) e sua saída em `teleop.log`. `--auto MODELO` executa pegadas do GMM.
- `tools/demo_gmm.py`: um GaussianMixture por postura sobre [TCP em relação ao objeto, rotação da mão, fechamento,
  torso]. O que fez funcionar: o frame plano do objeto (a inclinação da mão em relação à vertical do
  robô, só o rumo segue o objeto; sem rumo para a garrafa), a pose de **aproximação** tomada ao começar a
  fechar (antes de levantar, a banana já tinha sido arrastada 2–7 cm), plano em juntas em vez de IK passo a passo, e fechar
  descendo 3 cm com a banana (como nas demonstrações). A mão esquerda usa o GMM da direita espelhado.
- Fotos (`teleop_demo --auto … --fotos`: chegada, fechada e levantada, de frente e de lado), em
  `results/sam/pick/demos/fotos/` (banana direita 3/3, banana esquerda 2/3, garrafa 3/3 nessa execução):

  | Garrafa, mão direita | Banana, mão direita | Banana, mão esquerda |
  |---|---|---|
  | ![](../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_3_levantada_frente.png) | ![](../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_d525/ensayo01_3_levantada_costado.png) | ![](../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_d525_izq/ensayo01_3_levantada_frente.png) |

- Se um objeto tomba ou cai pode perder a dinâmica (`dynamicFlag` 0: flutua e os dedos não o movem; a garrafa
  passou de 9/10 a 0/3 assim): `place_object` o substitui por uma cópia.
- Limitações: usa a pose real do objeto (não a do detector); só a bancada da cozinha; o punho
  (`RWristYaw`, 0,2 N·m) cede ao tocar o objeto; a banana falha com rumos longe dos demonstrados.
