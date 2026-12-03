# Árbol de comportamiento y orquestador de SAM

Este documento explica cómo SAM decide y ejecuta sus acciones, y propone las capas que faltan por encima. Es la base
para la siguiente fase: pensar la tarea a un nivel mayor (qué hacer, en qué orden y qué pasa cuando algo falla).

## 1. Árbol de decisión y árbol de comportamiento

Son dos cosas distintas:

| | Árbol de decisión | Árbol de comportamiento (*behavior tree*) |
|---|---|---|
| Para qué sirve | **Clasificar o elegir**: se responde una pregunta en cada nodo y se llega a una hoja que da la respuesta | **Ejecutar** una tarea que dura en el tiempo |
| Cómo se recorre | Una vez, de la raíz a una hoja | Muchas veces por segundo (cada recorrido es un *tick*) |
| Qué devuelve | Una respuesta («es una banana») | Un estado por nodo: `SUCCESS`, `FAILURE` o `RUNNING` |
| Ejemplo en SAM | `percepcion.classify`: alto > 10,5 cm → botella de pie; alargado → plátano o botella acostada… | `tools/bt_clean.py`: limpiar la mesa |

Usamos los dos: el árbol de decisión dentro de la percepción y el árbol de comportamiento para ejecutar la tarea.

## 2. Cómo funciona el árbol de comportamiento

Las **hojas** son de dos tipos:

- **Acciones**: hacen algo y devuelven si salió (`goto`, `perceive`, `home`, `pickup`, `drop_in_bin`, `rest_arm`).
  Mientras duran devuelven `RUNNING`; cada una corre en su propio hilo, así el árbol no se bloquea.
- **Condiciones**: verifican algo del mundo (`visible?`, `held?`, `table_clear?`).

Los **nodos internos** combinan a sus hijos:

| Nodo | Regla | Uso en `clean_table` |
|---|---|---|
| **Secuencia** | hace los hijos en orden; si uno falla, falla | `rest_arm` → `visible?` → `home` → `pickup` |
| **Selector** (alternativa) | prueba hijos hasta que uno funcione | `pickup_or_skip`: agarrar, o si no se puede, saltar el objeto |
| **Decorador** | modifica al hijo | `retry ×3`, `repeat` hasta que no queden objetos, `inverter` |

Por eso el árbol **monitorea** (sabe en cada tick que `pickup` sigue `RUNNING`), **verifica** (después de agarrar
pregunta `held?`; al soltar comprueba si cayó adentro; antes de cada intento vuelve a percibir) y **reacciona**
(reintenta, salta el objeto, registra que cayó afuera y sigue).

Árbol actual (`results/sam/bt/mesa_cocina_v8_detector_parcial/arbol_clean_table.png`):

```
clean_table (secuencia)
├── goto(place)
├── perceive                                  detector → objetos (clase, pose, mano)
└── until_clear (repetir hasta que no queden)
    └── next_object (secuencia)
        ├── objects_left?
        ├── select_target                     siguiente objeto y la mano de su lado
        ├── pickup_or_skip (selector)
        │   ├── retry ×3
        │   │   └── attempt: rest_arm → visible? → home → pickup
        │   └── skip: home → mark_failed
        ├── dispose (selector)
        │   ├── held? → drop_in_bin (o mark_dropped_outside) → home
        │   └── not_held
        └── rest_arm
```

## 3. ¿Quién orquesta?

Hoy **nadie decide**: el orden lo escribimos nosotros al construir el árbol, y el árbol lo ejecuta. Eso tiene ventajas
(predecible, rápido, se lee y se prueba, no depende de un modelo de lenguaje para mover un brazo), y un límite: sólo
resuelve lo que está escrito. Un objeto nuevo, un lugar distinto o «primero la cocina y después el sofá» no lo puede
decidir.

Propuesta en tres capas:

```
3. ORQUESTADOR (agente o planificador)   ¿QUÉ hacer y en qué orden?
      │  elige o arma un árbol y le da parámetros; recibe el resultado
2. ÁRBOL DE COMPORTAMIENTO               ¿CÓMO hacerlo con seguridad?  secuencia, reintentos, verificación
      │  llama acciones
1. ACCIONES (sam_skills.Sam)             hacer UNA cosa y decir si salió
```

- **Capa 3, el orquestador**, decide la tarea: qué lugares, en qué orden, con qué prioridad, y qué hacer cuando un árbol
  entero falla («la cama no se pudo: pasa al sofá y avisa a una persona»). Puede ser:
  - **A. Lista fija** de lugares (cocina → sofá → cama). Simple; suficiente para una demo.
  - **B. Planificador clásico** (PDDL u otro): estado y metas simbólicas, produce el plan.
  - **C. Agente con un modelo de lenguaje**: recibe una orden en lenguaje natural («limpia la casa») y el estado (qué se
    vio, qué falló), elige el siguiente árbol y sus parámetros.
- **Capa 2, el árbol**, monitorea y verifica cada paso de UNA tarea.
- **Capa 1, las acciones**, son las únicas que mueven el robot.

La idea de «un agente que define cómo se toman las acciones y además monitorea y verifica que se hicieron» queda
repartida: el agente (capa 3) decide QUÉ; el árbol (capa 2) monitorea y verifica el CÓMO.

## 4. Acciones y condiciones disponibles

| Acción | Entrada | Devuelve | Estado |
|---|---|---|---|
| `goto(place)` | lugar | ¿llegó? | en los bancos sólo comprueba; falta navegación (Nav2) en la casa |
| `perceive()` | — | objetos: clase, pose, mano | detector geométrico + mirada; error 1–4 mm |
| `home(side, obj)` | mano, objeto | ¿en la pose base? | ruta enseñada por Ervin desde el reposo |
| `pickup(obj, side, T)` | objeto, mano, pose percibida | ¿lo sostiene? | GMM de demostraciones (espejado para la otra mano) |
| `drop_in_bin(obj, side)` | objeto, mano | ¿cayó adentro? | la base retrocede, gira y avanza |
| `release(side)` / `rest_arm(side)` | mano | — | abrir y subir / brazo colgando |
| condiciones | `visible?`, `held?`, `table_clear?` | sí / no | |

Secuencia correcta por lugar:

```
goto(lugar) → perceive → [por cada objeto: rest_arm → visible? → home → pickup → held? → drop_in_bin → rest_arm]
```

## 5. Decisiones pendientes (nivel mayor)

1. **Quién es el orquestador** (A, B o C). Recomendación: empezar con A dejando la interfaz lista para C (cada árbol
   como una «herramienta» con parámetros y un resultado estructurado).
2. **Qué pasa cuando un objeto falla tres veces**: hoy se salta y se registra; ¿pedir ayuda a una persona?
3. **Cuándo volver a percibir**: hoy antes de cada intento (por si el objeto se movió o la mano lo tapaba).
4. **Qué árboles existen** además de `clean_table`: por ejemplo `go_and_clean(lugar)`, `inspect(lugar)`,
   `recharge()`, `ask_for_help(objeto)`.
5. **Qué estado comparte el orquestador**: mapa de lugares, objetos vistos, fallos, batería.
