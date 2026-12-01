# Tabla de medidas del brazo

Todo lo que hay que medir para que la cinemática inversa (`brazo_kinematics/ik.py`)
mande la garra al lugar correcto. Cuando la tabla esté completa, los números se
copian a `config/arm_ik.yaml`.

**Reglas para medir**
- Medí en **milímetros**. En el `.yaml` van en metros: 85 mm → `0.085`.
- Los largos se miden **de centro de tornillo a centro de tornillo** (los ejes de giro), no de punta a punta de la pieza.
- Cada medida la miden **las dos por separado**. Si dan distinto por más de 2 mm, se vuelve a medir.
- Si se reimprime o se cambia una pieza, **se vuelve a medir** y se anota la fecha.

| Fecha | Quién midió | Qué cambió |
|---|---|---|
| | | |

---

## Parte 1: el brazo (largos y alturas)

El **punto cero** es el **piso, justo debajo del eje de giro de la base**. Todo se mide desde ahí.
- **x**: hacia adelante del robot.
- **y**: hacia la izquierda.
- **z**: hacia arriba.

```
   Visto de costado (el robot mira a la derecha →)

              codo ●━━━━━━━━━━━━━━━━━━● muñeca
                  ┃        L2           ┃
                  ┃                     ┃ c   (de la muñeca, bajando hasta la punta)
              L1  ┃                     ┃
                  ┃               ◄─ e ─►✋ punta de la garra
     hombro ●─────┘
            │
            │ h
            │
   ─────────┴────────────────────── piso
            ↑
       punto cero (debajo del eje de giro de la base)
       d = cuánto está corrido el hombro hacia adelante de este punto
```

| Medida | Qué es | Cómo medirla | Persona 1 (mm) | Persona 2 (mm) | Final (mm) |
|---|---|---|---|---|---|
| **L1** | Brazo de abajo: eje del hombro → eje del codo | Centro de tornillo a centro de tornillo | | | |
| **L2** | Brazo de arriba: eje del codo → eje de la muñeca | Centro a centro | | | |
| **h** | Altura del eje del hombro desde el piso | Regla vertical, desde la mesa hasta el centro del tornillo del hombro | | | |
| **d** | Cuánto está el eje del hombro adelante del eje de giro de la base | Desde arriba. Si está justo encima, es 0. Si está atrás, va negativo | | | |
| **e** | De la muñeca a la punta de la garra, en horizontal | Con la garra colgando derecha, regla horizontal | | | |
| **c** | De la muñeca a la punta de la garra, en vertical (hacia abajo) | Igual, regla vertical | | | |
| L1 paralela (control) | La **otra** barra del brazo de abajo, tornillo a tornillo | Debería dar igual que L1 (±2 mm) | | | |
| L2 paralela (control) | La **otra** barra del brazo de arriba, tornillo a tornillo | Debería dar igual que L2 (±2 mm) | | | |

> **Cuál es cuál:** L1 es la barra de abajo que está **pegada al servo del hombro**. L2 es la barra de arriba que va **desde la punta de L1 (el codo) hasta la muñeca**. Si la barra sigue más allá del tornillo del codo, esa parte no cuenta. Las paralelas son las "copias" que mantienen la garra derecha. Si no miden igual que las principales, la garra se inclina al moverse: anotarlo.

> **Punta de la garra** = el punto donde **queda el centro del cubo** cuando la garra lo agarra, no la puntita de los dedos. Ese es el punto que la cinemática lleva al cubo.

---

## Parte 2: los servos (calibración)

**Para qué:** cuando mandás "90°", el brazo no queda exactamente a 90°. Depende de cómo encastró el engranaje al armarlo. Acá se anota la diferencia.

**Cómo mover los servos:** desde el panel, pestaña **Brazo**, con los deslizadores o el teclado.

**Lo que ya se sabe**, sacado del panel (`my_robot_bringup/web/panel.html`) y del firmware:

| Servo | Límites del firmware | Reposo probado |
|---|---|---|
| Base | 40° a 140° | 100° |
| Hombro | 0° a 150° | 30° |
| Codo | 0° a 150° | 20° |
| Garra | 30° a 100° | 90° (= abierta) |

### Cómo medir (vale para 2a, 2b y 2c)

- Mové **un solo servo por vez**. Los otros quedan quietos en el valor que dice cada tabla.
- Andá **de a poco** desde el panel. Si un ángulo hace que algo **choque o fuerce**, **no lo mandes**: poné "choca" en la tabla y seguí con el próximo.
- Los ángulos van de **15° en 15°**, dentro de los límites del firmware. Con eso alcanza para ver si el servo es parejo.
- **Ida y vuelta:** primero de menor a mayor y después de mayor a menor. Si el mismo ángulo da distinto (más de 3°), hay **juego** en los engranajes: anotalo.

### 2a. Base: ¿hacia dónde apunta? (8 ángulos)

Dejá quietos: **hombro = 30, codo = 20, garra = 90** (reposo).
Anotá hacia dónde apunta el brazo, visto desde arriba: **0° = derecho adelante, + = izquierda, − = derecha**.

| Mando (°) | Real, ida (°) | Real, vuelta (°) |
|---|---|---|
| 40 | | |
| 55 | | |
| 70 | | |
| 85 | | |
| 100 | | |
| 115 | | |
| 130 | | |
| 140 | | |

¿Qué ángulo hay que mandar para que apunte **derecho hacia adelante**? → ______ °
Al **subir** el número, ¿gira a la izquierda o a la derecha? → ______

### 2b. Hombro: ángulo del brazo de abajo (L1) contra el piso (11 ángulos)

Dejá quietos: **base = la de "derecho adelante" (2a), codo = 45, garra = 90**.
Medilo con transportador o con una app de nivel en el celular apoyada sobre la barra L1 (de costado). **0° = acostado hacia adelante, 90° = parado derecho, más de 90° = tirado hacia atrás**.

| Mando (°) | Real, ida (°) | Real, vuelta (°) | ¿El brazo de arriba (L2) se movió? |
|---|---|---|---|
| 0 | | | |
| 15 | | | |
| 30 | | | |
| 45 | | | |
| 60 | | | |
| 75 | | | |
| 90 | | | |
| 105 | | | |
| 120 | | | |
| 135 | | | |
| 150 | | | |

> Por el paralelogramo, al mover el hombro **el brazo de arriba debería quedar con el mismo ángulo**. Si cambia, anotalo en la última columna: es importante para las cuentas.

### 2c. Codo: ángulo del brazo de arriba (L2) contra el piso (11 ángulos)

Dejá quietos: **base = la de "derecho adelante" (2a), hombro = 60, garra = 90**.
Mismo método, apoyando el celular sobre la barra L2. **0° = horizontal, + = la punta (muñeca) apunta hacia arriba, − = hacia abajo**.

| Mando (°) | Real, ida (°) | Real, vuelta (°) | ¿El brazo de abajo (L1) se movió? |
|---|---|---|---|
| 0 | | | |
| 15 | | | |
| 30 | | | |
| 45 | | | |
| 60 | | | |
| 75 | | | |
| 90 | | | |
| 105 | | | |
| 120 | | | |
| 135 | | | |
| 150 | | | |

> Al mover el codo, **el brazo de abajo no debería moverse**. Si se mueve, anotalo.

### 2d. Garra (6 ángulos + 3 puntos clave)

Brazo en cualquier pose cómoda. Medí con regla la **apertura entre las puntas de los dedos**.

| Mando (°) | Apertura (mm) |
|---|---|
| 30 | |
| 45 | |
| 60 | |
| 75 | |
| 90 | |
| 100 | |

| Punto clave | Ángulo (°) |
|---|---|
| Totalmente abierta (sin forzar) | |
| Cerrada **con el cubo adentro**, firme pero sin que el servo zumbe | |
| Cerrada sin nada (hasta dónde llega) | |

> Para encontrar "cerrada con el cubo": poné el cubo entre los dedos y cerrá **de a 5°**. El buen valor es el primero en el que, al tirar suave del cubo, **no se sale**. Si el servo hace ruido o vibra, está forzando: abrí 5°.

### 2e. Límites reales (hasta dónde se mueve sin chocar)

Mové despacio cada servo hasta que esté por tocar algo (el chasis, otra barra, un cable). Anotá **5° antes** de eso.

| Servo | Mínimo seguro (°) | Máximo seguro (°) | ¿Con qué choca? |
|---|---|---|---|
| Base | | | |
| Hombro | | | |
| Codo | | | |

> Si el hombro y el codo chocan **entre sí** según la combinación (por ejemplo, hombro atrás + codo abajo), anotá las combinaciones peligrosas acá abajo:
>
>

---

## Parte 3: el entorno (el cubo y el depósito)

| Medida | Para qué | Valor (mm) |
|---|---|---|
| Lado del cubo | Visión supone 20 mm | |
| Altura de donde está apoyado el cubo (cilindro / piso) | A qué **z** bajar | |
| Diámetro del cilindro (si hay) | Para no chocarlo al bajar | |
| Distancia **desde el punto cero** hasta el centro del cubo cuando el robot frena frente a él | A qué **x** ir (Navegación frena con el cubo a ~100 mm de la **cámara**, no del brazo) | |
| Altura de la boca del depósito | A qué **z** ir para soltar | |
| Dónde está el depósito respecto del robot cuando llega | Para la pose de soltar | |

### De la cámara al brazo (lo más importante para que se adapte)

El camino del dato es:

```
 cámara ve el cubo ──► visión lo pasa al CENTRO DEL ROBOT ──► nosotras lo pasamos a la BASE DEL BRAZO ──► cinemática
                       (base_footprint, ya lo hace)            (falta: medida 3b)
```

Visión ya convierte la posición del cubo al **centro del robot** (`base_footprint`: el piso, en el medio entre las ruedas). Para eso usa dónde está montada la cámara (`huggin_vision/camera_model.py`). Si esos datos están mal, el cubo "aparece" corrido y el brazo va al lugar equivocado.

**3a. Chequear la cámara.** Medir y comparar con lo que tiene cargado visión:

| Medida | Qué es | Visión supone | Medido (mm) |
|---|---|---|---|
| x | Cámara adelante del centro del robot | 90 mm | |
| y | Cámara a la izquierda del centro | 0 mm | |
| altura | Lente de la cámara sobre el piso | 127 mm | |
| inclinación | Cuánto mira hacia abajo | 0° | |
| servo de la cámara | Ángulo que la hace mirar derecho adelante | 90° | |

> Si algo no coincide, hay que avisarle a quien hace visión (no tocarlo nosotras).

**3b. Dónde está el brazo respecto del centro del robot.** Medir desde el centro del robot (en el piso, en el medio entre las 4 ruedas) hasta el **punto cero del brazo** (debajo del eje de giro de la base):

| Medida | Qué es | Valor (mm) |
|---|---|---|
| x | El eje de la base del brazo está **adelante** (+) o **atrás** (−) del centro del robot | |
| y | Está a la **izquierda** (+) o a la **derecha** (−) del centro | |

### Punto ciego: hasta dónde ve la cámara

Cuando el cubo está muy cerca, la cámara deja de verlo, o el brazo lo tapa. Hay que saberlo para **mirar antes de bajar** y no esperar verlo durante todo el movimiento.

Con el robot quieto, arrimá un cubo de a poco por delante y mirá en el panel (pestaña de visión) cuándo deja de detectarlo.

| Medida | Valor (mm) |
|---|---|
| Distancia más cercana a la que todavía lo detecta (desde la cámara) | |
| Distancia más lejana a la que todavía lo detecta | |
| ¿Con el brazo en pose "mirar" se ve el cubo? (sí/no) | |
| ¿Con el brazo en pose "arriba del cubo" se ve el cubo? (sí/no) | |

---

## Parte 4: cómo agarra (adaptable)

El brazo **no usa poses fijas para agarrar**. Cada vez mira dónde está el cubo y calcula cómo llegar, así que no importa cómo frenó el robot.

### 4a. La secuencia de agarrar

| Paso | Qué hace | A dónde va la garra | Garra |
|---|---|---|---|
| 1. Mirar | Pone el brazo en pose "mirar" y la cámara mide el cubo (varias imágenes, se promedia) | pose fija "mirar" | abierta |
| 2. ¿Llego? | La cinemática revisa si el punto es alcanzable. Si no, contesta **fallo** y Navegación se acomoda | — | — |
| 3. Arriba | Va arriba del cubo | cubo + **___ mm** de altura | abierta |
| 4. Corregir | Si la cámara todavía ve el cubo, vuelve a medir y corrige. Si no lo ve, sigue con la medida del paso 1 | cubo (corregido) + ___ mm | abierta |
| 5. Bajar | Baja despacio | **en** el cubo | abierta |
| 6. Cerrar | Cierra la garra | en el cubo | cerrada (ángulo de 2d) |
| 7. Subir | Levanta | cubo + ___ mm | cerrada |
| 8. Verificar | Mira con la cámara: si el cubo **sigue en el lugar**, falló. Si **no está**, lo tiene | pose "mirar" | cerrada |
| 9. Transporte | Se recoge para no chocar paredes | pose fija "transporte" | cerrada |

Los ___ se ajustan probando (para empezar: 30 mm).

### 4b. Las únicas poses fijas (no dependen del cubo)

Guardá los 4 ángulos [base, hombro, codo, garra] que funcionen bien:

| Pose | Para qué | Base | Hombro | Codo | Garra | Notas |
|---|---|---|---|---|---|---|
| **Mirar** | Brazo levantado y a un costado, **sin tapar la cámara** | | | | | |
| **Transporte** | Recogido, con el cubo, sin chocar paredes ni tapar la cámara | | | | | |
| **Reposo** | Al prender el robot | 100 | 30 | 20 | 90 | Reposo del firmware |

### 4c. Cuánto error aguanta la garra

La cámara **estima** la distancia por el tamaño del cubo, así que puede errar un poco. Esto dice cuánto error se banca la garra:

| Medida | Valor (mm) |
|---|---|
| Apertura de la garra totalmente abierta (entre los dedos) | |
| Margen = apertura − lado del cubo (cuánto puede errar para cada lado: dividir por 2) | |
| Error típico de la cámara: poné un cubo a una distancia medida con regla y compará con lo que dice visión. Hacelo en 3 lugares | |

> Si el error de la cámara es **más grande** que el margen de la garra, hay que mejorar la medición (promediar más imágenes, corregir los datos de 3a) antes de seguir.

### 4d. Soltar en el depósito

Igual que agarrar, pero al revés: mirar el depósito (si la cámara lo ve) o usar su posición de la Parte 3, ir arriba, bajar, **abrir**, subir y volver a transporte.
