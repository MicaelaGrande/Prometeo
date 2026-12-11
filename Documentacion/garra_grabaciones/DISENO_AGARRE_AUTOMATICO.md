# Diseño: agarre automático con cámara y ultrasonidos (borrador, 11/12/2026)

Propuesta de percepción para automatizar el agarre del cubo. Todavía no hay código:
es el plan para discutir con el equipo. Los datos salen de las grabaciones de esta
carpeta (ver `TABLA_AGARRES.md`).

## Idea

Empezar con una **receta** (copiar los ángulos que le funcionaron al operador y
ajustar solo la base según dónde está el cubo) y pasar a la **cinemática inversa**
cuando estén las medidas del brazo (`ros/src/brazo_kinematics/MEDIDAS.md`, rama
`feature/brazo-automatico`).

Funciona porque el robot frena casi siempre igual frente al soporte: el cubo queda casi
en el mismo lugar respecto del brazo y lo que más cambia es si está a la izquierda o a
la derecha.

**Receta de hoy** (3 agarres buenos: hombro 85-86, codo 50-52 en los tres):

1. Abrir la pinza (90) **antes de bajar** (bajar cerrada y abrir abajo puede empujar el cubo).
2. Base ≈ 100 + ángulo hacia el cubo (ver abajo).
3. Hombro a 85.
4. Codo a 50.
5. Cerrar la pinza (40).
6. Reposo con la pinza cerrada.

Los agarres que fallaron bajaron de más el hombro (102, 110, 119) o giraron de más la
base (72 con el cubo a −20°).

## Quién mide qué

| Sensor | Para qué sirve | Para qué no sirve |
|---|---|---|
| Cámara (`/vision/detections`) | **Hacia qué lado** está el cubo (y, ángulo) → base. Confirmar que es el color pedido | De muy cerca o con el brazo abajo: el brazo la tapa |
| Ultrasonido del frente | **A qué distancia** está el soporte → hombro/codo. Chequear la x de la cámara | Debajo de ~5 cm mide mal; cono ancho: mide lo más cercano, no necesariamente el cubo; con el brazo abajo lo mide al brazo |
| Ultrasonidos de los costados | Confirmar que el robot quedó derecho (paredes) | Ubicar el cubo |

## Servo de la cámara

- `/vision/detections` ya sale en `base_footprint` (x adelante, y izquierda, z arriba)
  **con el giro del servo descontado**: el nodo escucha `camara/cmd`
  (`camera_model.mount_pose`, `object_recognition.py`). El agarre tiene que usar esas
  coordenadas, nunca la posición en píxeles.
- El servo no informa su posición real: el nodo usa **el último ángulo que se mandó**.
  Mientras gira, la posición del cubo sale corrida (10° de error ≈ 3-4 cm a 20 cm).
  → **Medir solo con el servo quieto** (≥ 0,5 s desde el último `camara/cmd`).
- El modelo supone la lente sobre el eje del servo. Si está corrida, hay un error chico
  con la cámara muy girada → medir para agarrar con la cámara lo más derecha posible.

## Secuencia propuesta

1. **Acercarse** (ya existe, rama de Micaela): centra el cubo, frena a 18 cm, la cámara
   lo sigue con el servo.
2. **Medir con todo quieto** (robot y servo ≥ 0,5 s):
   - Promediar varias detecciones del cubo del color pedido (confianza ≥ 0,8 y
     z ≈ 0,10-0,13 m, que es la altura en el soporte).
   - Comparar la x de la cámara con el ultrasonido del frente (pasado al centro del
     robot). Si difieren más de ~2 cm: no agarrar, volver a medir.
3. **Calcular**:
   - Base = 100 + ángulo hacia el cubo visto desde el centro del robot (el eje de la
     base del brazo está en el centro del robot, igual que el origen de
     `base_footprint`). En el único agarre bueno de costado el operador giró 25° con el
     cubo a 31°: puede ser imprecisión del operador, que la base no mire derecho
     justo en 100 o que el servo no gire 1:1. Hacen falta más agarres para saberlo.
   - Hombro y codo de la receta; más adelante, según la distancia (x) o con cinemática
     inversa.
4. **Mover sin mirar**: abrir, base, hombro, codo, cerrar. Durante este paso no usar ni
   la cámara ni el ultrasonido del frente.
5. **Verificar con la cámara**: levantar y mirar el soporte.
   - El cubo ya no está → bueno ("Listo").
   - Sigue ahí → falló: medir de nuevo, corregir y reintentar (máximo 2 veces), después
     "No pude".

El paso 5 además resuelve que la grabación no tiene el resultado: el robot lo sabría solo.

## Soltar en la bandeja

Hay un solo soltar con movimientos reales (14:14, azul): base 132, hombro 114, codo 16,
abrir, con el frente a 7 cm de la bandeja. Es el punto de partida; faltan más.

## Qué falta

1. **Base del brazo**: confirmar que con 100 mira derecho hacia adelante y cuántos
   grados gira realmente al mandarle, por ejemplo, 130. Resto de la tabla `MEDIDAS.md`
   de Natasha para la cinemática inversa.
2. **Posición del ultrasonido del frente** respecto del centro del robot (hoy se deduce:
   cámara a 9 cm + 4,5 cm = ~13,5 cm).
3. En las grabaciones:
   - la respuesta **Listo / No pude**;
   - **`camara/cmd`** (ángulo del servo de la cámara);
   - las detecciones del cubo **después de levantar** (para el paso 5);
   - agarres con el cubo **a la derecha** (hoy no hay ninguno bueno de ese lado);
   - más "soltar" con movimientos.

## Qué se puede hacer sin el robot

- Correr `tabla_agarres.py` con cada grabación nueva.
- Ajustar la regla de la base con los agarres buenos que vayan llegando.
- Escribir la parte de medir y calcular (pasos 2 y 3) como funciones puras con tests,
  y probarla contra las grabaciones: para cada agarre bueno, ¿la receta da ángulos
  parecidos a los del operador? ¿y para los que fallaron, da distinto?
