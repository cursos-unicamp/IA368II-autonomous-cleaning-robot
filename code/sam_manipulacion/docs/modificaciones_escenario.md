# Modificaciones del escenario para la manipulación (bancos de prueba)

Las pruebas de agarre se hacen en **copias de banco** de la casa (`sam_manipulacion/scenes/banco_<lugar>.ttt`,
generadas por `tools/build_house_manip.py`), nunca en la escena de Kevin (`sam_coppelia/scenes/scene_house_sam.ttt`).
Durante las pruebas se cambiaron algunos muebles para que SAM alcance los objetos. Este documento las reúne para
**trasladarlas después al escenario completo**. Los valores salen de `PLACES`, `BIN`, `BINS` y `GIRO` en
`tools/build_house_manip.py`.

Las fotos de referencia se generan con:

    python3 sam_manipulacion/tools/fotos_escenario.py --lugar <lugar> --out results/sam/escenario/<lugar>

(sensores de visión temporales; la escena no se guarda).

## Resumen

| Lugar | Mueble | Cambio | Antes | Después | Motivo |
|---|---|---|---|---|---|
| Sofá | `/house/sofa[0]` | cojín de 8 cm sobre el asiento (cubo estático, respondable, 0,50 × 0,50 m) | asiento a 0,40 m | 0,48 m | con los dedos hacia abajo la mano trabajaba en su límite |
| Cama | `/house/Bed` | elevada 11 cm sobre 4 cubos de 0,12 × 0,12 × 0,11 m bajo las patas (estáticos) | colchón a 0,39 m | 0,50 m | muy baja para agarrar (primero 8 cm, luego 3 más) |
| Cama | posición de SAM | 5 cm más cerca del borde oeste del colchón | E = 0,30 m | E = 0,25 m | quedaba lejos para la mano |
| Todos | basureros (nuevos) | 2 cajas abiertas de 0,24 × 0,24 × 0,55 m, paredes de 1 cm, estáticas | — | detrás de SAM | soltar el objeto agarrado |
| Mesa de la cocina | `/house/diningchair[1]` | silla quitada | — | — | estorbaba la base de SAM |

## Detalle

### Sofá (cojín de 8 cm)

- Superficie de agarre: x 0,40–0,90, y −3,17 a −2,67 (mundo), arriba a **0,48 m**.
- El cojín es un cubo del tamaño del asiento, de 8 cm de alto, apoyado sobre el asiento original. Es estático y
  respondable, de color (0,55, 0,47, 0,40).
- La caja de colisión de la superficie llega hasta su cara de arriba.
- SAM va del lado +y del sofá, a E = 0,30 m del borde, en x = 0,65.

### Cama (elevada 11 cm)

- Colchón: x 10,16–11,59, y 3,41–4,90 (mundo), arriba a **0,50 m** (antes 0,39).
- El mueble `/house/Bed` sube 11 cm en z.
- Hay cuatro cubos `cubo_pata_0..3` de 0,12 × 0,12 × 0,11 m, uno bajo cada esquina, centrados a 6 cm hacia adentro de
  cada borde y apoyados en el piso (z = 0,055). Son estáticos y de color (0,35, 0,25, 0,18).
- SAM va del lado oeste (−x), mirando a +x, en y = 4,10, a **E = 0,25 m** del borde (x = 9,91).
- Las almohadas (a 0,55 m antes de elevar) quedan al norte de y 4,9, fuera de la zona de agarre.

### Basureros

- Tamaño: 0,24 × 0,24 × 0,55 m, con la abertura a 0,55 m. Son estáticos, de color (0,25, 0,55, 0,25) y no tienen
  tapa.
- Posición, en el marco `base_footprint` de SAM en su pose de agarre: `basurero_der` (−0,587, −0,375) y
  `basurero_izq` (−0,587, +0,375). Quedan a 150° del frente y a 0,75 m del pivote de giro.
- Más cerca estorbaban al brazo y al cuerpo cuando SAM flexiona la cadera y las rodillas.
- Para soltar, la base gira 126,4° sobre el punto medio del eje de las ruedas (0,063, 0) y avanza 0,33 m. La mano
  suelta sobre el centro del basurero, a 0,72 m de altura, con el torso a −0,3. Después la base retrocede y vuelve a
  la pose exacta de antes.
- En el escenario completo habrá que ubicarlos según dónde se pare SAM frente a cada mueble, o fijar una posición por
  habitación y adaptar el giro.

Fotos de la cama: `results/sam/escenario/cama/` (general, costado, hombro, cubo de una pata y la cama elevada).

## Qué falta para el escenario completo

1. Aplicar el cojín del sofá y la elevación de la cama en la escena de la casa. La escena es de Kevin: proponérselo, o
   hacerlo en una copia de integración.
2. Decidir dónde van los basureros en cada habitación.
3. Volver a medir la percepción (altura de la superficie, que el detector toma del mueble) con la cama y el sofá
   nuevos.
