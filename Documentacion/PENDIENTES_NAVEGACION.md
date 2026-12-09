# Pendientes de la navegación (rama `feature/navegacion-adaptativa`)

Lista para retomar en otra sesión o en otra compu. Actualizada el 2026-11-30.
Primero leer "Decisiones tomadas": explican por qué el código está como está.

---

## Pruebas en el robot desde el 08/12: probado y pendiente  ← EMPEZAR ACÁ

Rama de trabajo: `prueba/desde-8d98569` (la prueba de las 17:28 del 08/12, que anduvo
mejor). Regla: **un cambio por prueba, y se commitea recién cuando se probó en el robot**.
Cada cambio de la lista pasa a "Probado" con la fecha y la grabación.

### Probado

| Qué | Commit | Resultado |
|---|---|---|
| Base: prueba de las 17:28 | `8d98569` | Mapea bien casi siempre. A veces pierde la bifurcación pegada al 4 |
| Botón "Volver (prueba)" en el panel (PROVISORIO) | `7f15733` | Anda: la vuelta sigue el camino de la libreta mientras el mapa está bien |
| Regla del mismo cruce apagada (`margen_cruce_m: 0`) | `2d95a0b` | Bien: el 4 vuelve a aparecer (antes lo tomaba como "Sigo en el 1") |

Grabación 18:51 del 08/12: mapeó bien los 8 lugares. La vuelta se trabó en el 6
(tenía que doblar al costado desde una puerta, ver C y F abajo).

### Pruebas sin código (antes de cambiar nada)

- [ ] **Ruedas:** `ros2 run my_robot_bringup medir_avance.py` (4 vueltas de 1 m, comparar
      con la cinta). Repetir con `-p velocidad:=0.15` y `0.25`: ¿el error es fijo?
- [ ] **Giros:** `ros2 run my_robot_bringup medir_giro.py`. ¿Vuelve al mismo lugar?
- [ ] **Ultrasonidos fantasma:** `ros2 run my_robot_bringup medir_fantasmas.py` con el robot
      quieto: "centrado", "pegado" (costado a ~15 cm) y "tapados" (costados tapados).
      Si con los costados tapados no hay fantasmas, es el rebote del TRIG compartido.

### Pendiente (en este orden, uno por prueba)

1. **No girar hacia una pared y salir del bucle** (sin pedir ayuda). Si la salida pedida
   es pared: buscar la abertura con el sensor de ese costado (hasta 30 cm, en
   partida.yaml). Si no aparece, o se repite el mismo lugar 3 veces sin avanzar, salir
   por la abertura que más lo acerque a la largada. Reusa `_salida_es_pared` de `2a8160b`.
2. **Que el frente no corrija la posición del mapa** (`correccion_max_testigo_cm: 0.0`).
   `avanzar.py:309-315` le cree al frente: movió la posición 48-104 cm por largada.
   Depende de la prueba de las ruedas.
3. **Filtrar el frente:** una caída brusca recién vale si la confirma la lectura
   siguiente, y el frente no puede bajar más rápido de lo que avanzan las ruedas.
   Depende de la prueba de fantasmas.
4. **A: el ancho de la puerta con las ruedas, no con el frente** (`lugares.py:289-294`) y
   3 lecturas para la esquina (`lugares.py:306-309`). Es lo que fundió el 1 con el 4.
5. **B: después de girar, volver a detectar recién cuando avanzó de verdad** (~15 cm con
   las ruedas; si no hay ruedas, por tiempo). Una primera lectura ya abierta se compara
   contra el ancho del pasillo (no se pierde el lugar pegado). Probar antes con las
   grabaciones: cuántos "Sigo en el N" desaparecen y que no se pierda ningún lugar.
6. **C: el lugar como zona con centro** (donde se abrió el costado + medio pasillo − 10 cm
   del sensor). El acomodo de las puertas vuelve a ese centro con las ruedas, no con el
   frente (`conductor.py:478`).
7. **E: la vuelta termina en el lugar 0**, avanzando la distancia del tramo 1→0 con las
   ruedas (no 5.9 s de reloj). Contesta "llegué" a Decisión y no hace nada más (sin la
   media vuelta provisoria). Volviendo no anota lugares nuevos. Si después Decisión pide
   explorar, mapeo da primero la media vuelta. La línea verde del panel llega al 0.

### Decidido no hacer

- Ignorar el costado de donde vino hasta ver pared: pierde la curva que se abre hacia ese
  lado justo después de doblar (de la largada al 1, doblar a la derecha, curva 2).
- Cambiar "confío en el camino" de la libreta (D): anduvo bien.
- Callejón en "mirar alrededor" con el frente a menos de 40 (`1d64b9b`): con el frente
  malo daba media vuelta en la largada.

### Para otros equipos (no es código nuestro)

- **Firmware / hardware:** los 3 ultrasonidos comparten un cable de TRIG
  (`sensores.c:104`, commit `6bd4e88`): disparan juntos y el frente escucha el rebote de
  los costados. Con un TRIG aparte para el frente vuelven las dos fases (costados, y el
  frente 60 ms después).
- **Firmware:** el rumbo con IMU de Natasha (`e338128`, rama `feature/firmware/rumbo-imu`,
  apagado) corregiría que el robot vaya torcido. Si lo activan: `ganancia_rumbo: 0`.
  Antes de flashear, guardar el binario que anda.
- **Decisión (Natasha):** si llega el mismo lugar enseguida, no hacer nada (segunda
  protección, además del arreglo B). Hoy al volver con cubo pide soltar ahí mismo, sin
  acercarse al contenedor con visión.
- **Visión:** más adelante, avisar "pared cerca adelante" como tercera opinión para el
  frente.

---

## Decisiones tomadas (no volver a discutirlas)

- **No suponer que la trayectoria salió bien** (01/12): en cada paso se VERIFICA con los
  sensores dónde quedó el robot (torcido, pegado a un costado, pasado del punto). Combinar
  encoders (distancias cortas) con ultrasonidos (marcas de la pista) en vez de confiar en uno solo.
- **El robot se salva solo** (01/12): en la competencia nadie lo toca. Escaleras de rescate,
  aceptar lo "casi bien" con aviso, BLOQUEADA solo cuando ya probó todo.

- **Todo en un solo lugar, sin números mágicos.** Nada fijo de la pista: el robot la aprende.
  Solo las medidas del robot son fijas, en `my_robot_bringup/config/robot.yaml` (todavía no
  lo usa nadie: lo va a usar el mover nuevo).
- **No asumir NADA del laberinto.** Los cubos pueden estar en una zona abierta o en una
  esquina, no solo en callejones.
- **Llave de una sola vía** (`prometeo_navigation/modos.py`, clase `Llave`):
  MANUAL → AUTO → TERMINADO. Se pasa a automático una sola vez y no se vuelve a manual.
  PARAR es definitivo: termina porque el algoritmo terminó o porque se apretó PARAR.
  Para empezar de nuevo hay que relanzar (hasta que exista `/reiniciar`).
  Los textos están como constantes en `prometeo_interfaces/msg/Modo.msg` (nada de strings sueltos).
  Joystick: B = PARAR al instante; Start mantenido 1 s = automático.
- **La garra se maneja a mano** en el cubo y en el contenedor, con los botones Listo / No pude
  del panel, a través de la acción `/brazo`.
- **La largada es el lugar 0 de la libreta** (`libreta.largada`, fuera de `libreta.lugares`
  para que `buscar()` no la confunda con una curva cercana). `arrancar()` sale por el norte;
  `llegar_a_la_largada()` la usa mapeo. Por ahora, al llegar a la largada: media vuelta y listo.
  Más adelante la cámara tiene que reconocer el contenedor y acercarse (toca Decisión).
- **Una salida queda PROBADA solo al llegar al lugar siguiente** (`_unir`). Si sale y no llega
  (el giro falla, o entra a buscar un cubo y vuelve), sigue PENDIENTE.
- **La IMU se usa para girar y, desde el 08/12, para mantener el rumbo en recta** (antes era
  solo para girar). En recta, con la IMU lista, centra con la IMU en lugar del seguidor de
  pared: apunta al cardinal + hasta 12° hacia el medio del pasillo y gira en proporción a lo
  que le falta (`avanzar.py`, `centrar_con_imu`; `ganancia_rumbo: 0` en `partida.yaml` vuelve
  al seguidor). Motivos: prueba 08/12 13:33, salió de un giro 10° torcido y el ultrasonido leyó
  en diagonal una salida que no existe; 15:32 se torció 26° y cruzó el pasillo de pared a
  pared (con el firmware en modo por rueda). Si pide girar más de 0,05 rad/s el firmware deja
  de centrar; derecho y al medio vuelve a centrar él. Sigue sin usarse para la odometría.
- **Valores en `my_robot_bringup/config/partida.yaml`** (29/11): todo valor que se ajusta
  (tiempos, velocidades, distancias, umbrales) va ahí, con un comentario "lo usa: archivo".
  En el código no hay valores por defecto: si falta, el nodo no arranca y dice cuál. Las
  medidas fijas del robot siguen en `robot.yaml`; los nombres (estados, colores) quedan como
  constantes en el código. En el firmware el equivalente es Kconfig (menuconfig).
- **El cubo** (29/11): el robot va solo hasta el cubo, frena y el operador maneja **solo la
  garra** (el brazo queda libre en cualquier modo). Aprieta Listo o No pude y el robot vuelve.
  No pude: reintenta hasta 3 veces y después abandona el color (RETOMAR) y busca el
  siguiente desde donde está. Si nadie contesta en `tiempo_max_brazo_s` (20 s, en
  `partida.yaml`), cuenta como No pude. El único reloj es el de Decisión.
- **Gazebo sin namespace se lanza con `ns:=/`** (ROS Jazzy no acepta `ns:=''`).
- **Panel**: sin pestañas. Cámara | cabina (el robot visto desde arriba en su pasillo) |
  controles; abajo mapa | todos los topics. En la cabina gira el autito, no el pasillo, y al
  terminar el giro se endereza. Nada de explicaciones al pasar el mouse: botón "❔ Explicar".

---

## Lo que ya está hecho

**30/11 — IMU** (rama `feature/firmware/imu`, subida a GitHub, sin mergear):
- Firmware: driver `drivers/mpu6050/`, lógica `logica/imu.c` (200 Hz con esp_timer, calibra
  sola al prender con el robot quieto, detecta "arriba" con la gravedad así sirve con
  cualquier montaje, chequeo de quieto, mide la deriva en cada parada sin corregir nada),
  topics `imu/angulo`, `imu/estado` (JSON), `imu/calibrar`, `imu/poner_cero`.
  Pines SDA=GPIO0, SCL=GPIO15; el servo de la cámara quedó sin pin (`-1`).
- Cómo probarla: `Documentacion/PROBAR_IMU.md`. Hay que reconstruir micro-ROS una vez por
  compu (8 publishers / 8 suscripciones): `Documentacion/RECONSTRUIR_MICROROS.md`.
- En esta rama: el panel muestra estado y deriva (tarjeta IMU, botones Poner en 0 y
  Calibrar) y Gazebo tiene una IMU simulada (`scripts/imu_sim.py`). Probado en Gazebo
  (`world_name:=vision_testground`, que es el de las medidas de la pista).

**24/11:**

- Paso 0: se sacó todo lo de pasar de manual a automático y viceversa (llave, joystick,
  detector, libreta, mapeo, vuelta y nodo_decision). 184 tests de navegación y 63 de decisión pasan.
- Merge de `origin/decision_basica_colores` (Natasha): falsas alarmas, filtro 4 de 5,
  acción `/brazo`.
- Panel nuevo (`my_robot_bringup/web/panel.html`) conectado y probado con datos de ejemplo.
- Nodos nuevos: `scripts/monitor_topicos.py` (resume todos los topics en `/monitor/topicos`)
  y `scripts/estado_camara.py` (lee `http://192.168.4.1:81/status` de la ESP32-CAM y lo
  publica en `/camara/estado`). Los arranca `panel.launch.py`.

---

## Lo que falta, en orden

### 1. Terminar el paso 0
- [x] **`/reiniciar`** = relanzar (hecho 29/11, probado sin robot: falta probarlo en el
  navegador con el robot). El botón del panel publica `/prometeo/reiniciar` (Empty).
  El nodo `relanzador_autonomia` cierra y vuelve a abrir `autonomia.launch.py` (detector_lugares, mover,
  mapeo, nodo_decision y el selector con la llave), así todo arranca de cero. La página,
  rosbridge, la cámara, visión, el joystick y el monitor no se reinician. El panel muestra
  la luz "Autonomía" (verde corriendo, amarilla reiniciando, roja si se cerró sola).
  Se lanza todo con `panel.launch.py` (ya no hace falta `autonomia.launch.py` aparte).
- [x] **`garra_manual.py`** (hecho 04/12, Natasha, en `prometeo_decision`): atiende la acción
  `/brazo` (AGARRAR / SOLTAR → LISTO / FALLO) y espera los botones Listo / No pude del panel
  (`/garra/pedido` y `/garra/respuesta`, los dos JSON). Si no contestan en `tiempo_max_brazo_s`
  (ahora 60 s), cuenta como No pude. Lo lanza `autonomia.launch.py` con `sin_brazo:=false`,
  que ahora es el valor por defecto de `panel.launch.py` y `panel_v2.launch.py` (la garra nunca
  va a ser autónoma). Los botones de los dos paneles ya están conectados. Falta probarlo con el
  robot. Al soltar, el panel dice en qué parte de la bandeja (azul izquierda, verde medio, rojo
  derecha).
- [ ] **Usar `/decision/bandeja`** (`prometeo_interfaces/msg/Bandeja.msg`, Natasha 04/12): mientras
  vuelve con el cubo y mientras esperan que lo suelten, Decisión publica dónde ve la parte de la
  bandeja de su color (`lado` y `x`, `y` en metros). Navegación lo puede usar para acomodar el
  robot frente a esa parte antes de soltar.
- [ ] **Chequeo antes de largar**: cada nodo avisa que está vivo, el panel lo muestra y la
  llave no deja pasar a AUTO si falta alguno.
- [ ] Sacar `pedido_operador` y `freno_operador` de `gazebo.launch.py` y `autonomia.launch.py`
  (remapeos y topics_glob), y lanzar la llave también en Gazebo.
- [ ] Documentación: `Documentacion/ARQUITECTURA.md` (por ejemplo la línea 220 todavía nombra
  `modo_testeo`).
- [ ] **Mensaje para Natasha** sobre `nodo_decision.py`: salieron freno_operador,
  pedido_operador (Abandonar), olvidar_lo_visto y cambio_de_freno; `puede_decidir` solo mira
  `Modo.AUTO`; el nodo nuevo `terminar_si_no_queda_nada` publica `PEDIR_PARAR` cuando la
  lógica llega a TERMINADO (termina al DEJAR el último cubo, no al agarrarlo). `logica.py` no
  se tocó. Le quedan dos comentarios para corregir en `logica.py`: "el cubo está en un callejón"
  (abandonar_color) y el estado VOLVIENDO de abandonar_color, que estaba solo por la garra a mano.
- [ ] `stash@{0}` tiene un cambio suelto de Micaela en `selector_modo.py` (de antes de esta
  rama). Ver si sigue haciendo falta o borrarlo.

### 2. IMU: probar con el robot real (el código ya está, ver "Lo que ya está hecho")
- [ ] Sin la IMU conectada: que el robot ande igual y `imu/estado` diga `SIN_IMU`
  (`PROBAR_IMU.md`, sección 1). Se puede hacer ya.
- [ ] Con la IMU: las pruebas de `PROBAR_IMU.md` y la **prueba de deriva** (5 min quieto, en
  frío y en caliente). Con ese dato se decide si hace falta recalibrar sola en las paradas
  (mejora anotada en `firmware/micro_ros/logica/imu.h`).
- [ ] Mergear `feature/firmware/imu` (sale de `refactor/firmware`, que tampoco está mergeada).
- [ ] Borrar el respaldo `~/micro_ros_espidf_component.respaldo` cuando la placa ande.
- ESP-IDF está en `~/.espressif/v5.5.5/esp-idf`.

### 3. Rehacer `maniobras.py` y `mover.py` desde cero  (HECHO 01/12: falta Gazebo) ← SEGUIR ACÁ

**`maniobras.py` HECHO (30/11)**, con tests (198 de navegación pasan). El `mover.py` viejo ya
NO anda con él (cambiaron los argumentos): la autonomía no arranca hasta tener el mover nuevo.
El problema de la competencia fueron los giros (sesgo de confirmación de 7 cm, el medio de la
puerta corrido 10 cm, patinaje del skid steer con 70 % de duty).

**Por qué fallaba (revisado el 30/11):**
- *Sesgo de 7,25 cm*: después de girar 90°, la pared que estaba adelante a F cm queda al
  costado a F + 14,25 − 7 = **F + 7,25** (el sensor de adelante está a 14,25 del centro y los
  de los costados a 7: de sensor a sensor hay 14 cm). El código viejo esperaba F: no confirmaba y giraba de más.
- *Puerta corrida 10 cm*: los costados ven la puerta 10,25 cm por delante del centro. El
  medio correcto (medido con el frente) es **(F0 + F1)/2 − 10,25**; el viejo no restaba.
  Puede quedar adelante o atrás: el mover tiene que poder ir para los dos lados.

**Diseño de `maniobras.py`** (ya implementado):
- Sigue en **radianes**, como ROS. El mover pasa la IMU (grados) a radianes al recibirla, y
  los valores del yaml en grados (`tolerancia_giro_grados`) al leerlos.
- Recibe todo como argumentos. Una `Geometria` con las medidas de `robot.yaml` (la arma el mover).
- Cuentas: `ancho_pasillo` (izq + der + 2 × 7), `frente_para_girar` (ancho/2 − 14,25),
  `frente_en_el_medio_de_la_puerta` (con −10,25), `costado_esperado` (F + 7,25),
  `cardinal_mas_cercano`, `rumbo_objetivo` (cardinal más cercano + giro: se endereza solo y
  los errores no se acumulan), `error_de_giro` (negativo si se pasó: corrige para atrás),
  `velocidad_de_giro`, `giro_terminado` (±5°), `desvio_de_cardinal`.
- Enderezarse después de ACERCARSE = `rumbo_objetivo` con giro 0.
- Quedan igual: `PosicionLaberinto`, `cubo_mas_cercano`, `orden_para_acercarse`.
- **La IMU manda en el giro; los ultrasonidos solo avisan** si no coinciden (no giran de
  más). Sin IMU (o no `LISTA`): respaldo con /odom o tiempo y confirmación con ultrasonidos
  de a pasos, como hoy pero con la geometría arreglada.
- El giro: frena → objetivo → gira proporcional (despacio al final, sin bajar del mínimo de
  las ruedas) → dentro de ±5° para → espera quieto y vuelve a mirar → si se pasó, corrige.
- No se pisa con el centrado del firmware: el centrado solo actúa avanzando, el giro es parado.
- Condición: "Poner en 0" en la largada con el robot derecho en el pasillo (los cardinales
  salen del 0 de la IMU).

**Duda abierta (decidir antes del mover):** avisar en el panel si la IMU quedó torcida
respecto de las paredes. Con el robot quieto los ultrasonidos no pueden medirlo (cono de
±15°, el ancho casi no cambia). Se podría promediar la IMU mientras avanza derecho con paredes
a los dos lados (el centrado lo deja paralelo) y avisar si está a más de 5° de un cardinal.
Solo LEE la IMU para avisar, no maneja con ella, pero es en recta: **confirmar con el equipo
si eso entra en la regla "la IMU solo para girar"**.

**A decidir en el mover:** qué hace cuando un giro (o el acercamiento al cubo) no sale. El
mover viejo dice "AYUDA: no pude girar ... Pasa a manual y giralo a mano" y "Acercalo a mano",
pero con la llave de una sola vía ya no se puede volver a manual. Idea: reintentar; si no
sale, BLOQUEADA + aviso en el panel sin pedir manual, y que Decisión/Exploración elijan otra
cosa (o terminar la partida si no queda nada).

**Acercarse al cubo (diseño 30/11, adaptativo):** la garra descansa al lado de la cámara,
5 cm a la izquierda (la cámara está en el centro, 9 cm adelante, detrás del ultrasonido).
- **Plan A (elegido):** desde que ve el cubo, lo lleva a la **línea de la garra** (no al centro
  de la imagen) mientras avanza: `maniobras.giro_para_la_garra` en cada imagen. Lejos casi no
  corrige; cerca deja el cubo justo en la línea. Corrige hasta la última imagen en que lo ve.
- **Cuando deja de verlo:** avanza derecho, a ciegas, solo lo que falta según la última
  posición vista (`maniobras.avance_hasta_la_garra`, encoders o tiempo). Así no hace falta
  saber la zona ciega ni la altura del cilindro (visión mide por el tamaño del cubo).
- Después: garra a mano (Listo / No pude) y se endereza al cardinal (`rumbo_objetivo` con ADELANTE).
- **OJO, el PID de centrado del firmware** podría torcer el robot en el acercamiento (corrige con
  los costados mientras avanza). Según `centrado.c` se apaga por debajo de 50 mm/s y el tramo
  final va a ~30 mm/s, pero hay que confirmarlo probando. **Plan B si molesta:** se acerca con el
  cubo centrado, frena y recién ahí gira el ángulo chiquito (giro parado, con la IMU) para
  dejarlo en la línea de la garra, verifica con la cámara si todavía lo ve y avanza a ciegas.
  Para eso vuelve a hacer falta una distancia para frenar (más lejos que la zona ciega).
- **Servo de la cámara:** por ahora NO hay (no tiene pin). Si algún día lo hay, la cámara puede
  seguir al cubo; visión ya descuenta el ángulo del servo, así que la lógica no cambia.
- `garra_al_costado_cm` 5 [medido, aprox]; `garra_adelante_cm` 18 y `garra_tolerancia_cm` 1,5
  siguen [provisorio] en robot.yaml.

Falta saber:
- [ ] Hasta dónde se estira el brazo: dónde tiene que quedar el cubo (cm adelante del centro) y
  con qué tolerancia. Preguntar al equipo del brazo.
- [ ] Alto del cilindro negro real (en Gazebo, 10 cm). Con 10 cm el cubo se ve hasta ~12 cm de
  la cámara (~21 del centro), como estimó Micaela.
- [ ] Si el cubo está pegado a una pared del lado de la garra: ¿qué se hace?

**Distancia avanzada (30/11):** manda la IMU en los giros (respaldo: encoders, después tiempo).
Para la distancia, falta decidir cómo combinar encoders y tiempo × velocidad (ver la charla
del 30/11: comparar lo mandado con lo medido para detectar encoders rotos o ruedas patinando).

**Diseño del `mover.py` nuevo (propuesto el 30/11, FALTA que Micaela lo apruebe):**
Solo ejecuta lo que piden Decisión / Exploración. Estados:
1. **AVANZANDO**: derecho, el firmware lo centra. Suma lo avanzado en `PosicionLaberinto`
   (encoders; si no, tiempo × velocidad) y publica `odom_laberinto`. Aprende el ancho del
   pasillo (mediana de las últimas lecturas con dos paredes estables). Frena solo si el frente
   mide menos de `distancia_parar_cm`.
2. **ESPERANDO**: el detector avisó un lugar; frena y espera un pedido.
3. **ACOMODANDO** (ex RETROCEDIENDO): pone el CENTRO en el punto de giro, avanzando o
   retrocediendo. Esquina/callejón: `frente_para_girar(ancho aprendido)`. Puerta:
   `frente_en_el_medio_de_la_puerta(F0, F1)`. ADELANTE: nada.
4. **GIRANDO**: `rumbo_objetivo`, proporcional, en ±5° frena, espera quieto, vuelve a mirar y
   corrige para cualquier lado. Mide con IMU → encoders → tiempo (sin IMU confirma de a pasos
   con ultrasonidos; con IMU los ultrasonidos solo avisan). Al terminar: cardinal en
   `PosicionLaberinto`, `salida_tomada`, `reiniciar_detector`, TERMINADA → AVANZANDO.
5. **ACERCANDO**: plan A del cubo (`giro_para_la_garra` en cada imagen, cada vez más lento).
6. **A_CIEGAS**: avanza `avance_hasta_la_garra` con la última posición vista, frena, TERMINADA.

**Si algo sale mal: se salva solo (acordado 01/12).** En la competencia nadie puede tocar el
robot: nunca se queda quieto esperando a alguien. Cada problema tiene una escalera de rescate,
con un presupuesto de intentos y tiempo en `partida.yaml` (para no gastar la partida en un lugar).
- **Giro con IMU que no coincide con los ultrasonidos:** NO es un bloqueo. Manda la IMU, solo avisa.
- **Escalera del giro:**
  1. Corregir normal: gira → frena → espera quieto → mira; si está fuera de ±5° gira lo que
     falta (una corrección). Hasta N correcciones.
  2. Si **oscila** (el error cambia de signo una y otra vez: +10, −8, +7...): más suave, bajando
     la ganancia y la velocidad máxima, y espera más quieto antes de mirar.
  3. Si **no se mueve** (manda girar y la IMU/encoders no cambian): despegarse de la pared (se
     aleja unos cm hacia donde los ultrasonidos ven más lugar) y reintenta. Intentos CORTOS que
     frenan enseguida. NADA de "más fuerza": contra una pared fuerza los motores y los puentes
     (el firmware ya gira con 70 % + 30 % de empujón).
  4. **Sacudirse:** gira un poco (~10-15°) para el lado contrario y vuelve a intentar, para
     soltar una rueda o una esquina enganchada. Pocas veces.
  5. **BLOQUEADA con el motivo** + aviso en el panel.
- **BLOQUEADA = ya intentó todo.** Exploración elige OTRA salida; si no queda ninguna (o ninguna
  alcanzable), **vuelve a la largada** por caminos conocidos (Dijkstra de la libreta). Solo si la
  vuelta también está bloqueada, termina. Si iba a un cubo, Decisión lo cuenta como No pude.
  REVISAR en exploracion.py que BLOQUEADA haga elegir otra salida y no reintentar la misma.
- **Pierde el cubo lejos:** retrocede unos cm, espera quieto, gira un poquito a cada lado para
  buscarlo; si no aparece, BLOQUEADA → No pude.
- **Atascado avanzando** (encoders y frente no cambian): retrocede, reintenta; si sigue,
  BLOQUEADA → otro camino.
- **Sin ultrasonidos:** frena y espera a que vuelvan (WiFi/micro-ROS reconectando), avisa en
  el panel y sigue solo.
- Cancelan → CANCELADA. Llave en TERMINADO → frena y no acepta pedidos.

Para decidir antes de escribirlo:
- [x] Punto de giro sin ancho aprendido (zona abierta, una sola pared): usa el ÚLTIMO ancho
  aprendido; si nunca aprendió ninguno, frena con el centro a la distancia mínima segura de la
  pared de adelante (centro → esquina más lejana del robot, ~16 cm, + un margen en
  `partida.yaml`). Decidido 01/12.
- [x] Después del cubo se endereza al cardinal GUARDADO antes de ACERCARSE (decidido 01/12; el
  "más cercano" falla si siguió al cubo más de 45°). Así la VUELTA de después (guardado + 180)
  lo devuelve por donde vino; el giro igual va por el lado más corto desde donde quedó.
- [x] `max_a_ciegas_cm`: 15 cm en `partida.yaml` (decidido 01/12).
- [x] Velocidad según el largo de la flecha (`length_class`): DESPUÉS (decidido 01/12).
Plan: primero la lógica pura con tests, después el nodo, por partes y mostrando cada una.
- [x] **Parte 1, el giro** (`giro.py` + `test/test_giro.py`, 01/12): escalera de rescate,
  manda la IMU (encoders y tiempo última opción), aprende la inercia y frena antes.
  Valores en `partida.yaml` (sección Giro). Límite físico: si a `giro_min` el robot sigue
  girando más que 2 × tolerancia al frenar, no hay software que lo arregle: lo arregla bajar
  el giro mínimo del firmware (TURN_MIN_DUTY 70 % + BOOST 30 %).
  Si no logra ±5° pero quedó a menos de `tolerancia_aceptable_grados` (15), lo ACEPTA y avisa
  "giro impreciso" en el panel (decidido 01/12): no abandona un camino bueno por unos grados.
  BLOQUEADA solo si quedó más lejos.
- [x] **Parte 2, acomodarse** (`acomodar.py` + `test/test_acomodar.py`, 01/12): se endereza
  primero (IMU), va al frente objetivo (mediana) o, en una puerta sin eco, usa la marca del
  costado + encoders (retrocede hasta que se abre, tramo corto chequeando que siga abierta; si
  se cierra antes mide el ancho real; sin ancho aprendido va de borde a borde). Vigila los
  costados y, si no hay lugar para girar, se recentra como estacionando. Aprende la velocidad
  mínima. Si no sale, acepta y avisa (nunca BLOQUEADA). Valores en `partida.yaml`.
  LÍMITE: si la puerta es más angosta que el ancho aprendido (pero más ancha que el tramo), el
  centro queda corrido la mitad de la diferencia (puerta de 30 con ancho 40: 5 cm). Si molesta,
  ir siempre de borde a borde (más preciso, más recorrido con encoders).
  Visto en los tests: torcido 5° (dentro de la tolerancia), en 50 cm se corre ~4 cm de costado.
  Los acomodos tienen que ser cortos; el detector tiene que avisar cerca del lugar.
- [x] **Parte 3, avanzar** (`avanzar.py` + `test/test_avanzar.py`, 01/12): frena de a poco
  desde un ancho de pasillo de la pared; aprende el ancho (mediana de lecturas estables); si el
  firmware no centra (falta una pared o un costado a más de `pared_max_firmware_cm`), el mover
  sigue la pared con los ultrasonidos (P + D); distancia con encoders y el frente como testigo;
  pared sin aviso → pide al detector `/navegacion/mirar_alrededor` (cambio hecho en
  `detector_lugares.py`); atascado → retrocede, se endereza y recentra, reintenta, y después de
  3 intentos avisa un CALLEJÓN (Exploración y la libreta lo toman como camino sin salida, sin
  tocarlos). Sin ultrasonidos: frena y espera.
  Para el equipo de firmware: `pared_max_firmware_cm` está copiado del Kconfig (tienen que
  coincidir). Mejor: que el firmware publique si está centrando (ver si se puede sacar algún
  publicador de la placa para hacer lugar). El firmware también tiene un ancho de pasillo fijo
  (PASILLO_ANCHO_MM = 400): va contra la regla de no usar medidas fijas de pista.
- [x] **Parte 4, acercarse al cubo** (`acercar.py` + `test/test_acercar.py`, 01/12), OPCIÓN B
  (elegida por Micaela, reemplaza al plan A): se acerca con el cubo centrado, frena a
  `distancia_para_alinear_cm` (30, provisorio), gira parado con la IMU para dejarlo en la línea
  de la garra (tolerancia sacada de la de la garra; usa la inercia aprendida en giros
  anteriores), verifica con la cámara y avanza derecho a ciegas (encoders; el frente es testigo
  solo si mide lo esperado hasta el cilindro). Parado y a < 50 mm/s el PID del firmware no
  interfiere. Busca de menos riesgo a más (quieto → girar hacia donde lo vio → enderezarse y
  retroceder por el pasillo vigilando costados → mirar); si no, BLOQUEADO → No pude.
  Sin tiempo total. Solo sigue el color pedido: `Mover.action` tiene `color` y
  `nodo_decision.py` lo llena con `color_actual` (AVISARLE A NATASHA).
  OJO: el cilindro queda DENTRO del ancho del robot (5 cm a la izquierda del centro): el cubo
  tiene que quedar adelante del frente (`garra_adelante_cm` > 13,5 + radio del cilindro +
  margen). El mover lo respeta; confirmarlo con el equipo del brazo. Medir el cilindro real.
- [ ] **Reloj de Decisión** (propuesto 01/12, falta OK de Micaela y avisar a Natasha): hoy
  `nodo_decision.py` corta el acercamiento a los 40 s (`tiempo_max_acercando_s`, escrito en el
  código y no en `partida.yaml`). Micaela: no debería cortar por tiempo (se pierde un cubo
  alcanzable). Propuesta: un "latido" (feedback de la acción /mover cada ~0,5 s); Decisión solo
  corta si deja de recibirlo (el mover se colgó), no porque tardó. Micaela lo habla con Natasha.
  HECHO mientras tanto (01/12): `tiempo_max_acercando_s: 40.0` pasó a `partida.yaml` (sin valor
  por defecto en el código, como `tiempo_max_brazo_s`). Verificado: el reloj solo se usa en el
  acercamiento y solo lo arranca `autonomia.launch.py`, que ya carga `partida.yaml`.
  ERROR ENCONTRADO (avisar a Natasha): cuando se cumple el reloj, Decisión hace
  `no_llegue_al_cubo()` y pide SEGUIR, pero NO cancela el pedido ACERCARSE que tiene el mover.
  El mover sigue acercándose y le llega un pedido nuevo encima. Debería cancelar el pedido
  antes (cancel_goal_async). El mover nuevo igual tiene que aguantar un pedido nuevo mientras
  trabaja (parte 5).
- [x] **Parte 5, el nodo** (01/12): `conductor.py` (la lógica que elige la pieza, con
  `test/test_conductor.py`) + `mover.py` reescrito (solo cables con ROS). Decidido: la media
  vuelta va hacia el costado con más lugar; un pedido nuevo cancela el anterior; ADELANTE se
  endereza; después del cubo se aleja del cilindro antes de girar. Feedback de /mover cada
  0,5 s (listo para el latido). Lee `partida.yaml` y `robot.yaml` (agregado al launch).
  Probado: los tests (356 con decisión) y que el nodo arranca. FALTA PROBARLO EN GAZEBO.
- [ ] **Probar una partida en Gazebo** con el mover nuevo (lo siguiente).
- [ ] **Recalibrar la IMU en las paradas** (idea de Micaela, 01/12): ADELANTE ya frena para
  enderezarse; frenar ~1 s ahí (y en otras paradas) para recalibrar la IMU con el robot quieto.
  Ver junto con la prueba de deriva (sección 2) y `firmware/micro_ros/logica/imu.h`.

El contrato con los demás:
- [ ] Acción `/mover`: IR_A_SALIDA (con salida), ACERCARSE, VUELTA, y SEGUIR (adelante en
  medio del pasillo). Resultados TERMINADA / BLOQUEADA / CANCELADA.
- [ ] Publicar `/navegacion/reiniciar_detector`, `/navegacion/salida_tomada` y `odom_laberinto`.
- [ ] **Conservar `/navegacion/poner_posicion`**: lo usa mapeo en la largada.
- [ ] Publicar en `cmd_vel_auto` (pasa por la llave).
- [ ] Usar la IMU solo mientras gira; corregir para los dos lados; tolerancia ±5°.
- [ ] Después de ACERCARSE, enderezarse al rumbo cardinal antes de volver (al acercarse al
  cubo queda mirando a cualquier ángulo).
- [ ] Usar la geometría de `robot.yaml`: sensor de adelante a 14,25 cm del centro; los de los
  costados a 7 cm al costado y 10,25 cm adelante; ancho del pasillo = izq + der + 14;
  punto de giro: frente = ancho/2 − 14,25. Skid steer de 4 ruedas: gira sobre el centro del
  rectángulo de las ruedas.
- [ ] La libreta debería avisar si la orientación queda a más de ~20° de un punto cardinal
  (con la IMU). Hoy `rumbo_de` redondea en silencio.

### 4. Después
- [ ] **Anotar cubos en la libreta**: el cubo confirmado (llegó a acercarse) se registra y se
  usa para decidir. Las falsas alarmas y los cubos vistos de paso se anotan solo para evaluar
  visión, SIN usarlos para decidir. Si visión se confunde poco, después se usan para navegar.
- [ ] **Visión nueva (la mejora otro equipo con IA)**: hoy visión solo avisa lo que ve en
  cada imagen y no se acuerda de nada de la partida (`huggin_vision/object_recognition.py:57-61`),
  por eso `/reiniciar` no la relanza. Cuando esté lista la versión nueva, revisar si guarda
  memoria entre imágenes (por ejemplo, seguir un cubo de una imagen a otra). Si guarda,
  agregarla a lo que relanza `/reiniciar`. Navegación usa solo sus topics
  (`/vision/detections`): no tocar su código.
- [ ] Detectar callejones con seguridad (opción 3) para marcar PROBADA antes.
- [ ] **Exploración "se vuelve loca"** cuando no sabe por dónde seguir (visto en la
  competencia). Hoy `exploracion.py` prueba las salidas sin probar en orden derecha →
  adelante → izquierda y, si no hay, vuelve al lugar conocido más cercano con pendientes.
  Sospecha: depende de que la libreta sepa dónde está el robot, y con los giros fallados se
  equivoca. Probar después del mover nuevo; si sigue, anotar cómo se ve (gira en el lugar,
  va y vuelve, repite salidas) y bajar el registro del panel. Idea: si la libreta no es
  confiable (giro sin confirmar, IMU PERDIDA), pasar a "mano derecha" pura.
- [ ] **Detector: puertas con la pared de enfrente cerca.** Para saber que es una puerta,
  hoy espera a que el costado se vuelva a cerrar (pasar todo el hueco); con la pared de
  enfrente cerca, el robot llega casi a chocarla (pasó en la competencia). Va en
  `lugares.py` / `detector_lugares.py`, después del mover.
- [ ] Firmware: publicar las 4 ruedas por separado (hoy `/velocidad_ruedas` manda el promedio
  por lado, `main.c:268-275`); en el panel cambiar solo `leerRuedas()`. Opcional: publicar
  fallas y esfuerzo de los puentes.
- [ ] ESP32-CAM: listar las MAC de los conectados (para saber cuáles son). WiFi de respaldo
  si falla el hotspot (toca los dos firmwares).
- [ ] Hardware, cuando haya batería: que giren las 4 ruedas, probar el centro de giro,
  revisar cables y cortos.

### Del robot real, 03/12/2026 (después de los arreglos de pausa, giro y red de seguridad)

- [ ] Firmware: **frenar activamente al recibir 0** (L9110S con las dos entradas en alto) en vez
  de soltar las ruedas (`lazo_rpm.c`, `limpiar`). Hoy sigue girando 25-40° después de frenar
  y tarda 0.6-0.8 s en arrancar (rampa + wifi). Es lo que más mejoraría los giros.
- [ ] Firmware: el robot gira a ~100°/s cuando se le piden 63°/s (1.1 rad/s). Revisar el lazo
  de giro con IMU.
- [ ] Hardware: reinicios de la ESP32 durante transitorios de motores (4 el 03/12 a la tarde,
  0 después de reconectar los motores). La fuente de la ESP32 baja a 4.9 V al girar: hay
  acople. Capacitor de 470-1000 µF en la entrada de 5 V, 1 µF en EN, tierras cortas.
- [ ] Hardware: el ultrasonido de frente da lecturas "clavadas" (30 o 61 cm) mientras el robot
  avanza. Revisar si apunta al piso o lo tapa una parte del robot. (El atascado ya no se
  engaña: le cree a las ruedas si suman 10 cm o más.)
- [ ] Revisar si las ruedas tienen cinta: con menos agarre resbala más al frenar.
- [ ] Decisión: el reloj de `tiempo_max_acercando_s` (40 s) no se pausa durante una
  desconexión con la ESP32 (el mover sí). Necesita que Decisión se entere de la pausa.
- [ ] Idea, si la red de seguridad no alcanza: **backup de la memoria lenta** (libreta, ancho,
  anticipo, cardinal guardado) en un archivo, para que un nodo que se cae y vuelve retome
  desde ahí. Hoy no hace falta: el mover ya no se cae por un error (`paso_seguro`).

---

## Para probar el panel

```
sudo apt install ros-jazzy-rosbridge-suite      # una sola vez
cd ros && colcon build && source install/setup.bash
ros2 launch my_robot_bringup panel.launch.py camara:=false joystick:=false
```

Con Gazebo (en dos terminales, con `source install/setup.bash` en cada una):

```
ros2 launch my_robot_bringup gazebo.launch.py world_name:=vision_testground joystick:=false
ros2 launch my_robot_bringup panel.launch.py ns:=/
```

y abrir http://localhost:8082. Teclas: flechas o W A S D para manejar (solo en MANUAL),
J L / I K / U O para el brazo, P para la pinza, E R para el servo de la cámara, F para la
cámara grande y espacio para PARAR.
