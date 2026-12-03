# Agarre físico aprendido por demostración en SAM (CoppeliaSim)

Documento de estudio del pipeline completo con el que SAM (torso de Pepper con dos Amazing Hand) toma una banana y
una botella de una mesa **sin pegar el objeto a la mano** (agarre físico, motor Bullet): qué hace cada etapa, por qué
se eligió así, qué se probó antes, qué falló y cómo se corrigió, con los números medidos. Rama `coppelia-moveit`,
2026-11-25.

## Índice

1. [Resultado en una tabla](#1-resultado-en-una-tabla)
2. [El sistema](#2-el-sistema)
3. [Percepción: de la imagen de profundidad al objetivo](#3-percepción-de-la-imagen-de-profundidad-al-objetivo)
4. [Cinemática: dónde poner la mano](#4-cinemática-dónde-poner-la-mano)
5. [Por qué un agarre aprendido](#5-por-qué-un-agarre-aprendido-lo-que-se-probó-antes)
6. [Demostraciones por teleoperación](#6-demostraciones-por-teleoperación)
7. [El modelo: mezcla de gaussianas (GMM)](#7-el-modelo-mezcla-de-gaussianas-gmm)
8. [Ejecución automática](#8-ejecución-automática-de-un-agarre-del-gmm)
9. [Resultados](#9-resultados)
10. [Problemas encontrados y cómo se resolvieron](#10-problemas-encontrados-y-cómo-se-resolvieron)
11. [Limitaciones y siguiente paso](#11-limitaciones-y-siguiente-paso)
12. [Cómo reproducir](#12-cómo-reproducir)
13. [Referencias](#13-referencias)

---

## 1. Resultado en una tabla

| Objeto (banco `mesa_cocina`) | Mano | Demostraciones humanas sostenidas | Agarres automáticos sostenidos |
|---|---|---|---|
| Banana (5 cilindros en arco, Ø 3,5 cm, 120 g) | derecha | 0 (agarre analítico) | **0/11** |
| Banana Ø 4,375 cm, 120 g | derecha | 17 | 2/10 (primer GMM) |
| Banana Ø 5,25 cm, 60 g | derecha | 12 | **5/10** al azar; 3/3 y 3/5 en poses verificadas |
| Banana Ø 5,25 cm | izquierda | 0 (GMM de la derecha **espejado**) | **5/6** y 2/3 en poses verificadas espejadas |
| Botella Ø 5 cm × 18 cm con dos anillos Ø 5,8 cm, 40 g | derecha | 11 | **9/10** y 3/3 |
| Botella con anillos | izquierda | 0 (GMM de la derecha espejado) | **5/5** |

«Sostenido» = después de cerrar, la mano sube 6 cm, espera 2 s de simulación y el objeto queda **≥ 4,2 cm (0,7 × 6 cm)
sobre su altura de reposo en la mesa**.

## 2. El sistema

| Pieza | Qué es | Dónde |
|---|---|---|
| Robot | SAM: torso, cabeza y brazos de Pepper (5 juntas por brazo: ShoulderPitch, ShoulderRoll, ElbowYaw, ElbowRoll, WristYaw; sin pitch de muñeca) + dos Amazing Hand (4 dedos, 3 juntas cada uno) | `urdf/sam.urdf` |
| Simulador | CoppeliaSim 4.10, motor Bullet (400 iteraciones), paso de 50 ms; escena de banco con sólo SAM, la mesa de la cocina y los objetos | `scenes/banco_mesa_cocina.ttt` (`tools/build_house_manip.py --liviana`) |
| Puente | `sam_bridge`: ROS 2 ↔ CoppeliaSim por ZMQ; avanza la simulación paso a paso, publica juntas, cámaras y TF, y expone un `FollowJointTrajectory` por grupo (brazos, manos, pelvis, cabeza). Lee y escribe todas las juntas en una sola llamada (0,7 ms en vez de 28) | `sam_manipulacion/bridge.py` |
| Planificador | MoveIt 2 (`move_group`): sólo para moverse a posturas con la mesa como obstáculo | `launch/move_group.launch.py` |
| Cámara | `depth_cerca`: RGB-D en la cabeza, 640 × 480, 58° horizontal, inclinada 0,5 rad hacia abajo, 10 Hz | `config/cameras.yaml` |
| Marco de trabajo | `base_footprint`: x adelante, y a la izquierda, z arriba, en el piso bajo el robot. La mesa empieza en x = 0,25 m y su tablero está a z ≈ 0,70 m | — |

## 3. Percepción: de la imagen de profundidad al objetivo

Capa 1, **geométrica**: no usa la forma de los objetos ni redes neuronales. Corre en `detector.py` (nodo ROS) con
las funciones de `percepcion.py`. Las figuras de esta sección las genera `tools/percepcion_figuras.py`, que repite
cada paso del detector sobre una captura real.

**Escena con los dos objetos** (`results/sam/percepcion/cocina_ambos/`):

![RGB y profundidad](../../results/sam/percepcion/cocina_ambos/1_rgb_profundidad.png)

La imagen de profundidad da, por píxel, la distancia a lo largo del eje óptico. Con la intrínseca de la cámara
(f = (W/2)/tan(58°/2)), cada píxel (u, v) con profundidad d es un punto 3D en el marco óptico:
x = (u − cₓ)·d/f, y = (v − c_y)·d/f, z = d. El puente publica esa **nube de puntos** (`/pepper/camera/depth_cerca/depth/points`),
y el detector la lleva a `base_footprint` con la TF del instante de la imagen: **P_b = R·P_c + t**.

### 3.1 Pasos sobre la nube

![Pasos sobre la nube](../../results/sam/percepcion/cocina_ambos/3_nube_pasos.png)

**a) Nube cruda.** Se toma 1 de cada 2 píxeles en cada eje (≈ 77 000 puntos), suficiente para objetos de ≥ 3 cm.

**b) Quitar al propio robot.** El brazo y la mano entran en la imagen y saldrían como «objetos». Cada parte del robot se
aproxima con una **cápsula** (segmento entre dos marcos del URDF más un radio): antebrazos (5 cm), manos (10 cm),
bíceps (6 cm), pecho, cuello y cabeza (12–13 cm). Se quita todo punto a menos del radio de algún segmento. La TF da la
posición de esos marcos en el mismo instante que la imagen.

**c) La superficie.** La mesa es el **plano horizontal con más puntos**:

![Histograma de z](../../results/sam/percepcion/cocina_ambos/2_histograma_z.png)

1. Histograma de la altura z de los puntos entre 0,30 y 1,30 m, en franjas de 4 mm. Desde 0,30 m quedan fuera el piso
   y la base del robot, y entran los lugares bajos (sofá y cama, a 0,38–0,40 m).
2. La franja con más puntos es el tablero. Su altura se refina con la **mediana** de los puntos a ±6 mm: la mediana no
   se mueve por los bordes ni por el ruido.
3. La **huella** del tablero es el rectángulo orientado que contiene esos puntos. Su orientación es el eje principal
   de los puntos en xy (PCA: el autovector de mayor autovalor de la covarianza 2×2), y sus límites son los percentiles
   0,5–99,5 a lo largo y a lo ancho, para que un punto suelto no la agrande.
4. En superficies blandas (colchón), si en la franja de ±3 cm el percentil 90 supera en más de 3 mm a la mediana, el
   tablero pasa a ser el percentil 99. El pico del histograma está bajo el nivel en que se apoyan los objetos.

**d) Objetos.** Son los puntos **dentro de la huella** y entre **+6 mm y +30 cm** sobre el tablero, agrupados en
**componentes conexas**:

- Se discretizan en vóxeles de 1 cm.
- Dos vóxeles ocupados son vecinos si se tocan por cara, arista o vértice (26-vecindad, `scipy.ndimage.label`).
- Una agrupación con menos de 30 puntos es ruido, y una de más de 40 cm es parte del mueble.

### 3.2 Describir cada objeto y elegir el objetivo

![Objetivo](../../results/sam/percepcion/cocina_ambos/4_objetivo.png)

Por agrupación (`describe`):

- **Eje principal (PCA en xy).** Largo y ancho son la extensión entre los percentiles 1 y 99 a lo largo del eje y
  perpendicular a él. El alto es el percentil 99 de z menos el tablero. Así sale la caja orientada de la figura.
- **Clase por tamaño:**

  | Condición | Clase |
  |---|---|
  | alto > 10,5 cm | `botella_de_pie` |
  | si no: largo ≥ 2 × ancho o largo ≥ 12 cm | `botella_acostada` si alto > 5 cm; si no, `platano` |
  | si no, compacto: fracción de puntos a ≤ 4 mm de la cima ≥ 0,2 (cara de arriba plana) | `caja` |
  | si no | `bola_papel` |

- **Punto de agarre según la clase.** Es lo que más pesa en el error:
  - *Botella de pie.* Desde la cabeza no se ve la tapa sino la pared que mira a la cámara, y el centro de lo de arriba
    se corre un radio hacia la cámara. Por eso se ajusta un **círculo** a los puntos de los últimos 5 cm de altura con
    el método algebraico de Kåsa: se minimiza Σ(x² + y² − 2aₓx − 2a_y y − c)² (mínimos cuadrados lineales). El centro
    (aₓ, a_y) es el eje aunque se vea sólo un arco, y se acepta si el radio queda entre 1,2 y 7 cm.
  - *Plátano.* Su centroide cae fuera del cuerpo, por ser un arco. Se toma el punto del cuerpo más cercano al centro
    de la extensión a lo largo del eje, y luego se centra en el ancho de la cara de arriba.
  - *Caja / bola.* Centro de la extensión de la cara de arriba.
- **Objetivo.** El objeto alcanzable más cercano, con el punto de agarre a ≤ 0,6 m del robot en el plano (círculo
  punteado). Si se pide una clase (`/sam/objetivo`), el más cercano de esa clase.
- **Mirada.** La cabeza gira para centrar el objetivo en la imagen. La detección es «estable» cuando el objetivo está a
  < 6° del eje óptico, o a < 12° con la cabeza en un tope. Sólo entonces se usa.

**Precisión medida** (punto de agarre detectado frente a la pose real de la simulación):

| Escena | Objeto | Clase detectada | Error en xy |
|---|---|---|---|
| `cocina_banana` | banana | `botella_acostada` (*) | 5,4 mm |
| `cocina_botella` | botella con anillos | `botella_de_pie` | 4,4 mm |
| `cocina_ambos` | botella / banana | `botella_de_pie` / `botella_acostada` (*) | 4,3 / 5,9 mm |

(*) Con 5,25 cm de diámetro la banana supera el umbral de 5 cm de alto que separa `platano` de `botella_acostada`. La
posición sale bien, pero la clase no. Para usar la detección en el agarre aprendido hay que subir ese umbral o
distinguir el arco.

## 4. Cinemática: dónde poner la mano

### 4.1 El TCP

El «punto de la herramienta» (TCP) no es la palma. Es el **punto entre las yemas en el momento en que tocan un objeto
del ancho pedido** al cerrar desde la preforma hasta la postura (`Grasp.contact`):

1. Se interpolan las juntas de los dedos entre la preforma y la postura cerrada (`s` de 0 a 1).
2. En cada `s` se calcula, con la FK de los dedos, la distancia entre el pulgar y el índice (pinza), o entre el pulgar
   y el centro de índice, medio y anular (fuerza).
3. El primer `s` en que esa distancia es igual al ancho da el TCP: el punto medio, en el marco de la muñeca.

Apuntar el objeto a ese TCP lo deja centrado cuando los dedos lo tocan. Con el TCP de la mano cerrada, el índice, que
recorre 7 cm, empujaba el objeto 2–3 cm.

### 4.2 Cinemática inversa (IK)

El brazo tiene **5 juntas** y una pose completa de la mano son **6 números** (3 de posición y 3 de orientación). No
toda posición con toda orientación es alcanzable, y la IK tiene que elegir qué ceder. Se resuelve como **mínimos
cuadrados no lineales con límites** (`scipy.optimize.least_squares`, región de confianza reflectiva):

  min_q ‖r(q)‖²,   q_min ≤ q ≤ q_max

con residuos escalados de modo que «1» signifique un error tolerable:

| Término | Residuo | Escala (≈ 1) |
|---|---|---|
| posición del TCP | p_TCP(q) − p* | 2 mm |
| un eje de la muñeca hacia una dirección (palma vertical, o dedos abajo) | R(q)·e_k − u* | 0,05 rad |
| rumbo de los dedos (opcional) | sen del desvío | 0,05 rad / peso |
| orientación completa (teleoperación, agarre aprendido) | R(q) − R* (9 términos) × w_R | 0,1 ≈ 6° |

- Se arranca **desde las juntas actuales**, para que la solución sea continua con la pose anterior, y luego desde
  semillas al azar si hace falta.
- Una solución es válida si el TCP queda a ≤ 4–8 mm.
- Cuando la orientación exacta no se alcanza, se baja **w_R** (0,3 y luego 0,03): se prioriza la posición y se cede
  orientación.
- Una IK exitosa tarda ~10 ms. Una que falla recorre todas sus semillas, y por eso hay un tope de 0,4 s.

### 4.3 MoveIt sólo para posturas

MoveIt planifica entre posturas de juntas, con la mesa en la escena de planificación, por ejemplo para ir a reposo.
Las aproximaciones finas son trayectorias de juntas directas, porque se conoce el camino.

## 5. Por qué un agarre aprendido (lo que se probó antes)

1. **Agarre «pegado»:** el objeto se une rígidamente a la mano al cerrar. Funciona: 12/12 en mesa de sala, sofá y cama.
   Sirve para probar la cadena percepción → IK → movimiento, pero no es físico.
2. **Agarre físico analítico** (`pick_check.py`): dedos hacia abajo y cierre en arco, con distintas preformas, alturas
   y apriete.
   - Con cilindros dio **1/9**, y con la banana **0/11**.
   - Diagnóstico con el sensor de contacto y los pares: los objetos livianos se empujan antes de que el pulgar haga
     oposición, y con el objeto fijo los dedos llegan a apretar (0,5 N·m).
   - El problema es dónde y cómo cerrar, no la fuerza.
3. **GMM por exploración** (`grasp_gmm.py`): se probaron ~300 agarres con parámetros al azar en 4 simulaciones en
   paralelo y se ajustó un GMM con los exitosos.
   - Con cilindros, **0/~150**: si la exploración casi nunca acierta, no hay datos de éxito de los que aprender.
   - Sólo la «cintura» (un cilindro con una parte más angosta) se sostenía siempre. Esa pista inspiró después los
     anillos de la botella.

**Conclusión:** el espacio de agarres buenos es pequeño y difícil de encontrar al azar. Un humano lo encuentra en
segundos mirando la escena. De ahí el **aprendizaje por demostración** (LfD, Argall et al. 2009): el humano muestra
agarres exitosos y el robot generaliza a partir de ellos.

## 6. Demostraciones por teleoperación

`tools/teleop_demo.py` (o `tools/grabar_demos.sh`): una mano controlada con el teclado.

| Teclas | Acción |
|---|---|
| w/s, a/d, r/f | TCP ±5 mm en x, y, z (mayúscula: 2 cm) |
| q/e, i/k, u/o | girar la mano alrededor de la vertical, del eje y y del eje x de la muñeca (±5°; mayúscula ±15°) |
| z/x | inclinar el torso (HipPitch) |
| 1/2/3, p | preforma (pinza/fuerza/abierta); postura de cierre (pinza ↔ fuerza) |
| c/v | cerrar/abrir 0,1 |
| l | levantar 6 cm, esperar 2 s y **grabar** (sostenida o fallida) |
| g, n, b, 0 | grabar como fallida; objeto nuevo; soltar y reintentar; pose base |

Diseño, con su motivo:

- **Cada tecla mueve la pose deseada de la mano**, no una junta, y la IK la convierte en juntas. El humano piensa en
  el espacio de la tarea.
- **Pose base fija y ruta segura.** La mesa es un bloque macizo hasta 0,694 m que empieza en x = 0,25 m, y la base de
  SAM está pegada a él. Subir el brazo por delante dejaba la mano trabada bajo el canto. Por eso el brazo sube por el
  costado, en abducción, fuera del bloque, y vuelve al frente a la altura del hombro. Para objetos altos (botella) hay
  una pose base más alta: las yemas a 0,93 m, sobre la tapa a 0,88 m.
- **Sin bloqueo.** Cada tecla envía la trayectoria y no espera a que termine: el puente reemplaza la meta anterior.
  Las teclas que llegan mientras tanto se suman en una sola IK. Así no se encolan.
- **Qué se graba** (`results/sam/pick/demos/demos.jsonl`, una línea por demostración): pose del objeto, pose del TCP
  **en el marco del objeto** antes y después de levantar, juntas, torso, preforma, postura, cierre, lado, objeto,
  diámetro, variante y si sostuvo. La salida completa queda en `teleop.log`, de donde se extrae la pose al **empezar a
  cerrar** (§7.3).

Las demostraciones: banana Ø 4,375 cm, 17 sostenidas; banana Ø 5,25 cm, 12; botella con anillos, 11. Las fallidas
también se graban.

## 7. El modelo: mezcla de gaussianas (GMM)

### 7.1 Qué es

Un GMM modela la densidad de un vector θ como suma de K gaussianas:

  p(θ) = Σₖ πₖ · 𝒩(θ; μₖ, Σₖ),   Σₖ πₖ = 1

Cada componente es un «tipo» de agarre: una media μₖ y una covarianza Σₖ (completa, con correlaciones entre
variables). Se ajusta por **máxima verosimilitud con EM** (Dempster et al. 1977): el paso E asigna a cada
demostración la responsabilidad de cada componente, y el paso M recalcula πₖ, μₖ y Σₖ con esas responsabilidades. Se
usa `sklearn.mixture.GaussianMixture` con `reg_covar = 1e-4`, que suma a la diagonal para que Σ sea invertible con
pocas muestras.

**Cuántas componentes.** Se elige K con el **BIC** (Schwarz 1978): BIC = −2 ln L̂ + p ln n, con p el número de
parámetros y n el de demostraciones. El BIC penaliza la complejidad, y con K ≤ n/4 se evita una componente por
demostración. Con 11–12 demostraciones salió **K = 1** (pinza o fuerza) o K = 2 (banana pinza): las demostraciones de
un mismo humano son parecidas entre sí.

**Por qué GMM y no la media.** Representa la **variación** de los agarres buenos, que es lo que permite generalizar a
otra pose del objeto. También puede tener varios modos (por ejemplo, desde la izquierda o desde la derecha), y se
**muestrea**: si un agarre no es alcanzable, se toma otro (§8). Es el modelo clásico de LfD en humanoides (Calinon et
al. 2007).

Sobre el GMM de la exploración (`grasp_gmm.py`) se usó además **GMR**, regresión con la mezcla (Calinon 2007), para
condicionar el agarre a los rasgos del objeto (ancho y alto):

  μ_{θ|c} = μ_θ + Σ_θc Σ_cc⁻¹ (c − μ_c),   Σ_{θ|c} = Σ_θθ − Σ_θc Σ_cc⁻¹ Σ_cθ

Con las demostraciones cada modelo es de un solo objeto y no hace falta condicionar.

### 7.2 Qué variables (θ)

θ = [p_x, p_y, p_z, r_x, r_y, r_z, cierre, torso], un GMM por postura de cierre (pinza o fuerza):

- **p:** TCP respecto del punto de agarre del objeto (m).
- **r:** rotación de la mano, como vector de rotación (eje × ángulo, rad).
- **cierre:** de 0 = preforma a 1 = cerrada.
- **torso:** HipPitch, en rad.

### 7.3 Tres decisiones que hicieron que funcionara (con su evidencia)

**(a) El marco «plano» del objeto, no su marco completo.**

- *Primer intento.* La relación mano–objeto se guardó en el marco completo del objeto. Al aparecer la banana con otro
  rumbo, la orientación pedida ya no era alcanzable para un brazo de 5 juntas: **40–70° de error** en la IK, incluso
  con las propias demostraciones.
- *Solución.* Un marco con origen en el objeto, z vertical y sólo el **rumbo** del objeto (su eje x proyectado), Rf =
  Rz(ψ):
  - p = Rfᵀ (p_TCP − o)
  - R_rel = Rfᵀ R_mano
- *Por qué funciona.* La **inclinación** de la mano queda referida a la vertical del robot, tal como el humano la logró
  (alcanzable por construcción), y sólo el rumbo sigue al objeto.
- *Resultado.* Las demostraciones propias quedan a **0–4°**, y con el objeto girado ±15°, a 5–14°.
- *Objetos de revolución* (botella): no tienen rumbo y Rf = I.

**(b) La pose de APROXIMACIÓN, no la de agarre final.**

- *Lo que pasaba.* Se probó la pose de la mano justo antes de levantar, y el robot llegaba con la mano abierta a una
  pose pensada para la mano cerrada: los dedos caían encima de la banana y la empujaban.
- *Lo que mostró el log.* Entre el momento en que el humano empieza a cerrar y el momento en que levanta, **la banana se
  desplaza 2–7 cm respecto de la mano**: los dedos la arrastran hacia la palma, y además el humano baja la mano
  mientras cierra.
- *Solución.* Usar la pose del instante en que el cierre pasa de 0 a > 0 (`close_start_from_log`). Ahí el TCP está a
  pocos mm o cm del centro de la banana.
- *Resultado.* Con la mano llegando a 2 mm y 4° de esa pose, el agarre pasó de 0/1 a sostener.

**(c) Imitar también CÓMO se cierra.**

- *Banana.* En las demostraciones el humano bajaba la mano **2–4 cm mientras cerraba**, apretando la banana contra la
  mesa para que los dedos la rodearan. Cerrar quieto hacía que los dedos resbalaran por encima. El modo automático
  cierra en 10 pasos bajando 3 cm.
- *Botella.* El humano **no** bajaba: la botella se deslizaba 0–4 cm dentro de la mano hasta trabarse en el anillo
  superior. El modo automático cierra sin bajar.

**Limpieza de datos:**

- Se quitan las demostraciones grabadas con la mano abierta y los duplicados.
- Se descartan las de rotación atípica: a más de 1,2 rad de la mediana, por ejemplo cuando la banana se dio vuelta.
  Con el marco plano dejaron de aparecer.

### 7.4 Espejo: la mano izquierda sin demostraciones

La mano izquierda es la **imagen especular** de la derecha respecto del plano x–z del robot. Con
M = diag(1, −1, 1), las juntas espejadas cumplen

  R_izq ≈ M · R_der · M

y el TCP en la muñeca cambia de signo en y. Se verificó numéricamente: la diferencia fue de ~7°, por asimetrías del
URDF. La banana es simétrica respecto de su plano medio y la botella es de revolución, así que el agarre espejado de
un objeto espejado es igual de válido. En el marco plano:

- posición: p' = M p, es decir, p_y cambia de signo;
- rotación: R' = M R M. Su vector de rotación es un **vector axial**, que ante una reflexión se transforma como
  r' = det(M) · M r = (−r_x, r_y, −r_z);
- rumbo del objeto: ψ' = −ψ.

En la práctica, con `demo_gmm.mirror_theta` + `sample(lado=…)`, el GMM de la derecha sirve para la izquierda. Se
comprobó con la IK que los agarres espejados son alcanzables con el **mismo error** que los originales (2–15°).

## 8. Ejecución automática de un agarre del GMM

`teleop_demo.py --auto MODELO` (con `--lado L` para la izquierda, `--poses` para poses fijas y `--fotos` para las
fotos):

1. **Pose base, y después colocar el objeto.** Al volver al frente la mano barre la zona, y con la banana de 5,25 cm la
   tiraba de la mesa.
2. **Muestrear θ del GMM y comprobar que es alcanzable antes de moverse.** Debe haber IK para el agarre, para 6 cm
   arriba y para 14 cm arriba, con la orientación pedida a **≤ 20°**. Si no, se toma otro θ, hasta 30 veces. Así se
   evitan los agarres con orientaciones imposibles.
3. **Moverse en juntas, no con IK paso a paso.**
   - Se va de la pose base a 14 cm sobre el agarre, luego a 6 cm, y se baja en 12 pasos interpolados en juntas.
   - La IK paso a paso cedía un poco de orientación en cada paso y llegaba **30–45° torcida**. En juntas llega a
     **1–6 mm y 4–19°**.
   - El punto a 14 cm evita que la trayectoria baje y barra el objeto.
4. **Cerrar** en 10 pasos desde la preforma hasta el cierre del GMM, bajando 3 cm con la banana y sin bajar con la
   botella.
5. **Prueba de sostén:** subir 6 cm, esperar 2 s y medir la altura sobre el reposo.

Fotos de los agarres automáticos (`--fotos`, `results/sam/pick/demos/fotos/`):

| Botella, mano derecha | Botella, mano izquierda (espejo) |
|---|---|
| ![](../../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_3_levantada_frente.png) | ![](../../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella_izq/ensayo02_3_levantada_frente.png) |

| Banana, mano derecha | Banana, mano izquierda (espejo) |
|---|---|
| ![](../../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_d525/ensayo01_3_levantada_costado.png) | ![](../../results/sam/pick/demos/fotos/auto_grasp_demo_gmm_d525_izq/ensayo01_3_levantada_frente.png) |

Cada ensayo tiene 6 fotos (llegada, cerrada y levantada; de frente y de costado) en
`results/sam/pick/demos/fotos/<modelo>[_izq]/`.

## 9. Resultados

Ensayos automáticos (`results/sam/pick/demos/auto_*.jsonl`). Cada línea guarda el θ usado, la pose colocada y la
llegada:

| Corrida | Qué cambió | Sostenidos |
|---|---|---|
| sin demostraciones (`pick_check`) | agarre analítico | 0/11 |
| primer GMM, banana Ø 4,375 cm | marco del objeto completo, pose «antes de levantar» del log | 2/10 |
| banana Ø 5,25 cm, marco del objeto | — | 0/2 (orientaciones inalcanzables) |
| + marco plano + plan en juntas | — | 0/1 (la mano llega bien pero los dedos caen encima) |
| + pose al empezar a cerrar | cierre quieto | 1/2 |
| + **cerrar bajando 3 cm** | — | **5/10** |
| poses verificadas (derecha) | 3 poses de las 5 exitosas | 3/5 → 3/3 |
| **izquierda, GMM espejado** | poses espejadas | **5/6**; 2/3 |
| **botella con anillos, derecha** | marco sin rumbo, sin bajar | **9/10**; 3/3 |
| **botella con anillos, izquierda (espejo)** | sin demostraciones de la izquierda | **5/5** (llegada a 1–2 mm y 0–16°) |

**Por qué la botella sale mejor que la banana:**

- Es de revolución, así que no hay rumbos que la mano no alcance.
- Los anillos dan una retención de forma: el anillo superior se apoya en los dedos al levantar.
- Las demostraciones fueron muy consistentes entre sí y ninguna se descartó.

**Por qué falla la banana:**

- Con rumbos lejos de los demostrados, la orientación no es alcanzable.
- La muñeca (`RWristYaw`, 0,2 N·m) cede al tocarla.
- A veces los dedos no la rodean al cerrar.

## 10. Problemas encontrados y cómo se resolvieron

| Síntoma | Causa | Solución |
|---|---|---|
| El brazo se trababa al ir a la pose base | La mesa es un bloque macizo desde x 0,25 m y la mano quedaba bajo el canto | Ruta por el costado (abducción) y luego al frente sobre la mesa |
| «sin IK» al bajar desde la pose base | Brazo casi estirado: sin alcance hacia abajo | Pose base con el codo a medio doblar (TCP en x 0,375) |
| Control lento; teclas que «no cargaban» | Cada tecla esperaba su trayectoria y las pulsaciones se encolaban; 4 simulaciones ociosas en paralelo | Envío sin bloqueo, teclas agrupadas, simulaciones apagadas |
| Congelamientos de 2–4 s | IK fallida recorriendo 12 semillas | Menos semillas y tope de 0,4 s |
| Demostración sostenida grabada como fallida | Se medía la subida durante la prueba y no la altura sobre la mesa | Altura respecto del reposo; no se graban duplicados |
| Agarres automáticos torcidos 30–45° | La IK incremental cedía orientación | Plan directo en juntas |
| La banana caía de la mesa | La vuelta a la pose base barría la zona; la aproximación en juntas bajaba | Pose base antes de colocar; punto a 14 cm |
| La botella pasó de 9/10 a 0/3 | Al volcarse perdió la dinámica (`dynamicFlag` 0) y quedó flotando | Reemplazo por una copia si `dynamicFlag` = 0 |
| La simulación quedaba pausada en t = 0,15 s al arrancar | Sin causa encontrada | `levantar_gui.sh` la reanuda |
| Otros objetos en la zona de la mano | La escena trae caja, taza y bola sobre la mesa | Se apartan al fondo de la mesa al arrancar |

## 11. Limitaciones y siguiente paso

1. **El modo automático usa la pose real del objeto**, no la del detector. El detector da 4–6 mm de error, así que
   conectarlo es el siguiente paso. Antes hay que corregir la clase de la banana gruesa (§3.2).
2. **Sólo el banco de la mesa de la cocina.** Falta validar en la casa completa y en los lugares bajos.
3. **Muñeca débil** (`RWristYaw`, 0,2 N·m frente a 2,7–5,4 N·m del resto). Subirla es un cambio del modelo del robot y
   queda por decidir.
4. **Pocas demostraciones** (11–12 por objeto): el GMM tiene una sola componente. Con más variedad (rumbos y
   posiciones donde falla) generalizaría mejor.
5. **Masas reducidas** (60 g y 40 g) para la demostración; con las reales (120 g y 80 g) habría que volver a medir.

## 12. Cómo reproducir

```bash
cd ~/Documents/Repos/Phd-IA368-Project-coppelia
sam_manipulacion/tools/levantar_gui.sh                       # CoppeliaSim (banco), puente, move_group y detector
# percepción (figuras de la §3)
python3 sam_manipulacion/tools/percepcion_figuras.py --escena ambos     # banana | botella | ambos
# demostraciones (teclado)
sam_manipulacion/tools/grabar_demos.sh --objeto botella_delgada        # [--lado L] [--practica]
# GMM
python3 sam_manipulacion/tools/demo_gmm.py fit --objeto botella_delgada --variante anillos --out sam_manipulacion/config/grasp_demo_gmm_botella.json
python3 sam_manipulacion/tools/demo_gmm.py fit --diametro 0.0525 --out sam_manipulacion/config/grasp_demo_gmm_d525.json
# agarres automáticos
sam_manipulacion/tools/grabar_demos.sh --objeto botella_delgada --auto sam_manipulacion/config/grasp_demo_gmm_botella.json --ensayos 10 --fotos
sam_manipulacion/tools/grabar_demos.sh --lado L --auto sam_manipulacion/config/grasp_demo_gmm_d525.json --poses sam_manipulacion/config/poses_banana_exitosas.json
```

Archivos:

- `tools/teleop_demo.py`, `tools/demo_gmm.py`, `tools/percepcion_figuras.py`;
- `sam_manipulacion/percepcion.py`, `sam_manipulacion/detector.py`, `sam_manipulacion/agarre.py`;
- `config/grasp_demo_gmm_*.json` y `config/poses_banana_exitosas.json`;
- datos en `results/sam/pick/demos/` y `results/sam/percepcion/`.

## 13. Referencias

- B. D. Argall, S. Chernova, M. Veloso, B. Browning. *A survey of robot learning from demonstration.* Robotics and
  Autonomous Systems 57(5), 2009.
- S. Calinon, F. Guenter, A. Billard. *On learning, representing, and generalizing a task in a humanoid robot.* IEEE
  Trans. on Systems, Man, and Cybernetics, Part B 37(2), 2007. (GMM + GMR para aprendizaje por demostración.)
- A. P. Dempster, N. M. Laird, D. B. Rubin. *Maximum likelihood from incomplete data via the EM algorithm.* Journal of
  the Royal Statistical Society B 39(1), 1977.
- G. Schwarz. *Estimating the dimension of a model.* The Annals of Statistics 6(2), 1978. (BIC.)
- C. M. Bishop. *Pattern Recognition and Machine Learning*, cap. 9 (mezclas y EM). Springer, 2006.
- I. Kåsa. *A circle fitting procedure and its error analysis.* IEEE Trans. on Instrumentation and Measurement 25(1),
  1976.
- M. A. Branch, T. F. Coleman, Y. Li. *A subspace, interior, and conjugate gradient method for large-scale
  bound-constrained minimization problems.* SIAM J. Scientific Computing 21(1), 1999. (Región de confianza reflectiva
  de `scipy.optimize.least_squares`.)
- J. Bohg, A. Morales, T. Asfour, D. Kragic. *Data-driven grasp synthesis — a survey.* IEEE Trans. on Robotics 30(2),
  2014.
