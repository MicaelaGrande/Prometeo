# Firmware de test de motores (`main_test_motores.c`)

Firmware alternativo para probar **los 4 motores y sus 4 encoders**. Se controla por micro-ROS con comandos de texto y publica su estado en JSON.

Archivo: `firmware/micro_ros/main/main_test_motores.c`. Reemplaza a `main.c` cuando se compila con `PROMETEO_BUILD_MOTOR_TEST=y`.

## ANTES DE EMPEZAR

- **Levantar las ruedas del piso** (el firmware lo avisa al arrancar). Con potencia, el robot sale andando.
- Si un motor tiene potencia y su encoder mide menos de 3 rpm por 1,5 s, el firmware **frena todo** y publica una alarma (ver "Protección").
- Para parar a mano: comando `pausa`. Si se pierde la comunicación, el failsafe de `motores.c` frena a los 300 ms sin órdenes.

## Para qué sirve

| Quiero... | Uso |
|---|---|
| Ver que cada motor gira para los dos lados | ciclo automático (`auto`) |
| Saber qué motor/cable es cuál | `set X duty` y mirar qué rueda gira |
| Saber qué encoder va con qué rueda | `set X duty` y mirar `rpm_med` |
| Comprobar que las 4 ruedas giran parejo | `setall` o `rpm all v` |
| Ajustar el control de velocidad (PI) | `rpm X v` + `pi kp ki` |
| Proteger los drivers de un motor trabado | protección (activa por defecto) |

Mapa de motores y encoders es igual que menuconfig.

## Puesta en marcha

1. **Activar el firmware de test**: en `idf.py menuconfig` → *Prometeo - Test de motores* → `PROMETEO_BUILD_MOTOR_TEST = y`. (Para volver al firmware normal, desactivarlo y recompilar.)
2. **Opciones del ciclo automático** (mismo menú):

   | Opción | Defecto | Qué hace |
   |---|---|---|
   | `PROMETEO_TEST_AUTOSTART` | no | arranca solo el ciclo unos segundos después de encender; si no, espera el comando `auto` |
   | `PROMETEO_TEST_AUTOSTART_DELAY_S` | 10 | espera antes de arrancar solo (tiempo para levantar las ruedas) |
   | `PROMETEO_TEST_DUTY_MAX_PCT` | 60 | potencia máxima de la rampa |
   | `PROMETEO_TEST_RAMP_MS` | 1500 | duración de la subida de potencia |
   | `PROMETEO_TEST_HOLD_MS` | 800 | tiempo a potencia máxima |
   | `PROMETEO_TEST_PAUSE_MS` | 700 | pausa entre pasos |

3. **Red**: la PC tiene que estar en el WiFi `prometeo` y el firmware tiene que conocer la IP de la PC.
4. **Compilar y grabar**:
   ```bash
   source ~/.espressif/tools/activate_idf_v5.5.4.sh
   cd firmware/micro_ros
   idf.py build flash monitor
   ```
5. **Levantar el agente** y conectar la PC a prometeo: `firmware/scripts/agente.sh`.
6. En otra terminal, con ROS 2 cargado, comprobar que llega el estado (o abrir el panel web, ver más abajo):
   ```bash
   ros2 topic echo /prometeo/motores_test/estado
   ```

## Interfaz micro-ROS

Nodo `motor_test`, namespace `prometeo`.

| Topic | Tipo | Dirección |
|---|---|---|
| `/prometeo/motores_test/estado` | `std_msgs/String` (JSON) | publica, cada 250 ms |
| `/prometeo/motores_test/cmd` | `std_msgs/String` (texto) | recibe comandos |

Enviar un comando:
```bash
ros2 topic pub --once /prometeo/motores_test/cmd std_msgs/msg/String "{data: 'auto'}"
```

## Panel web

En el workspace de ROS (`ros/src/my_robot_bringup`) hay un panel para manejar este firmware desde el navegador, sin escribir comandos a mano. Archivos: `web/test_motores.html` y `launch/test_motores.launch.py`.

**Levantarlo** (con el agente andando y el ESP32 conectado):
```bash
cd ros
colcon build --packages-select my_robot_bringup   # solo la primera vez o si cambia el panel
source install/setup.bash
ros2 launch my_robot_bringup test_motores.launch.py
```
Abrir `http://localhost:8081/test_motores.html` (desde otra máquina, `http://<ip-de-la-pc>:8081/`; la raíz redirige al panel). Argumentos: `web_port` (def. 8081) y `ws_port` (def. 9091).

- El launch arranca un `rosbridge` en el puerto 9091 y un servidor web en el 8081. **No choca** con el dashboard (8080/9090) ni con `panel.launch.py` (8082/9092/8083).
- El rosbridge **solo** deja pasar `/prometeo/motores_test/estado` y `/prometeo/motores_test/cmd`: desde esta página no se puede publicar `/cmd_vel` ni llamar servicios o parámetros.
- Parámetros opcionales en la URL: `?ws=9091&host=<ip>&ns=prometeo`.

**Qué muestra**

| Zona | Contenido |
|---|---|
| Cabecera | tres indicadores: `rosbridge` (conexión del navegador), `ESP32` (llegan datos de estado) y `failsafe` ("motores frenados" / "motores activos") |
| Estado | modo actual (`pausa`/`auto`/`manual`/`rpm`), detalle del paso y el botón **PARAR** (también la **barra espaciadora**) |
| Alarma | cartel rojo con el texto de la protección (rueda quieta, cables cruzados) mientras `alarma` no sea `null` |
| Encoders · identificar cables | una caja por rueda con su rpm medida (`rpm_med`); se ilumina cuando esa rueda mide 2 rpm o más. Con los motores quietos, girar cada rueda a mano: tiene que iluminarse la caja de **esa** rueda (si se ilumina otra, los cables de encoder no coinciden con menuconfig) |
| Motores (A–D) | por tarjeta: resultado (`ok`/`fallo`/…), barra de duty con sentido, `rpm` medida vs. objetivo (verde cerca, rojo lejos), manual con slider y ▲/▼, botones de rpm (▲ rpm / ▼ rpm / ■), slider de máximo del ciclo auto y botones **✔ ok** / **✘ fallo** |
| Controles | ver abajo |
| Registro | historial de comandos enviados y alarmas |

**Controles y su comando equivalente**

| Control del panel | Comando |
|---|---|
| ▶ Auto / ⏭ Siguiente motor / ⟲ Reiniciar | `auto` / `siguiente` / `reset` |
| Máx. del ciclo, los 4 motores → Aplicar | `vmax v` (y `vmax X v` desde cada tarjeta) |
| Manual de los 4 (sliders, duración) → ▲ Adelante todos / ▼ Atrás todos | `setall a b c d [ms]` |
| Giro en el lugar (izq/der, por duty o "en lazo cerrado" a rpm) | `setall` con signos opuestos por lado, o `rpm` |
| Velocidad en lazo cerrado → ▲/▼ todos | `rpm all v [ms]` |
| kp / ki → Aplicar PI | `pi kp ki` |
| Interruptor de protección (muestra un aviso si se apaga) | `proteccion on\|off` |
| Caja de texto (Enter envía) | cualquier comando de la tabla de abajo, p. ej. `set B 0.5 1500` |
| PARAR / barra espaciadora | `pausa` |

En el giro en el lugar las ruedas izquierdas (A, B) van para un lado y las derechas (C, D) para el otro; si gira al revés hay un motor con los cables invertidos.

**Otro script relacionado:** `ros2 run my_robot_bringup motor_test.py` no es de este firmware: publica una rutina de `Twist` (adelante, atrás, izquierda, derecha con velocidad creciente) en `/prometeo/cmd_vel` y sirve para el firmware normal.

## Comandos

`X` = `A|B|C|D` (o `all` donde se indica). `duty` va de -1 a 1 (signo = sentido).

| Comando | Qué hace |
|---|---|
| `auto` | arranca o continúa el ciclo automático desde el motor actual |
| `reset` | borra los resultados y arranca desde el motor A |
| `pausa` / `parar` / `stop` | frena todo y queda en pausa |
| `siguiente` | salta al siguiente motor (en auto) |
| `liberar` | suelta las fallas latcheadas de `motores.c` (atasco / sobreesfuerzo) |
| `set X duty [ms]` | manual: motor X (o `all`) a ese duty por `ms` (def. 2000, máx. 10000) |
| `setall a b c d [ms]` | manual: los 4 motores a la vez, cada uno con su duty (orden A B C D) |
| `vmax v` / `vmax X v` | potencia máxima (0,1 a 1,0) del ciclo automático: de los 4 o solo del motor X |
| `ok X` / `fallo X` | marca el resultado del motor X (lo decide quien mira el robot) |
| `rpm X v [ms]` | lazo cerrado: motor X (o `all`) a `v` rpm (signo = sentido, \|v\| ≤ 200) por `ms` (def. 10000, máx. 30000) |
| `pi kp ki` | ganancias del control de rpm (defecto 0,003 y 0,02) |
| `proteccion on\|off` | corte por rueda quieta con potencia (arranca en `on`) |

## Estado (JSON)

| Campo | Significado |
|---|---|
| `modo` | `pausa`, `auto`, `manual` o `rpm` |
| `motor`, `accion`, `duty` | motor en prueba (`null` si ninguno o varios), `adelante`/`atras`/`detenido` y su potencia |
| `duties` | duty aplicado a cada motor `[A,B,C,D]` |
| `vmax` | potencia máxima del ciclo auto de cada motor |
| `ciclo` | número de ciclos completos |
| `resultados` | por motor: `pendiente`, `probando`, `probado`, `ok`, `fallo` |
| `rpm_obj`, `rpm_med` | rpm pedidas y medidas por el encoder de cada rueda `[A,B,C,D]` (signo = sentido del duty) |
| `pi` | ganancias `kp`, `ki` en uso |
| `proteccion`, `alarma` | protección activa y texto de la alarma (`null` si no hay) |
| `failsafe` | `true` si `motores.c` está frenado por falta de órdenes |

## Procedimientos típicos

**1. Chequeo de motores (primera vez o después de recablear)**
1. Ruedas levantadas, `auto`.
2. Mirar cada motor: debe girar adelante y atrás.
3. Marcar el resultado con `ok X` o `fallo X`. Al terminar los 4 el ciclo se pausa.
4. Un motor que gira al revés se corrige con `invertido[]` en `motores.c` (no recableando).

**2. Identificar encoders y cables**
1. `set A 0.5 3000` y mirar qué rueda gira.
2. En `estado`, el `rpm_med` de **esa** rueda debe subir. Si sube el de otra, los cables de encoder están cruzados (la protección también lo detecta, ver abajo).
3. Una vuelta a mano de una rueda son `2 × ENC_PPR = 40` cuentas (ambos flancos), pero este firmware ya no muestra cuentas: se verifica con la librería sola o mirando que la rpm tenga sentido.

**3. Medir y ajustar el control de velocidad**
1. `rpm all 60 10000` y mirar `rpm_med`. Las 4 ruedas deberían converger al mismo valor.
2. La medición se actualiza cada 100 ms como mínimo y con un paso de 15 rpm por cuenta, así que el valor es escalonado. Si oscila, bajar `kp`/`ki` con `pi 0.002 0.01`; si tarda en llegar, subirlos. La primera lectura tras un rato parada puede salir baja (la ventana incluye el tiempo parada).
3. Con la zona muerta hay una velocidad mínima real: si se pide menos, el motor queda en esa mínima. En modo rpm la potencia se limita a un duty de 0,40.

## Protección

Activa en todos los modos. Si un motor tiene potencia y su encoder mide menos de 3 rpm (`RPM_QUIETO`) por 1,5 s, se **frena todo** y `alarma` explica la causa probable:
- rueda trabada,
- encoder desconectado,
- cables de encoder cruzados (se detecta cuando el encoder de **otra** rueda sin potencia mide ≥ 5 rpm, `RPM_CRUCE`).

Un comando de movimiento nuevo borra la alarma. Sólo conviene `proteccion off` para probar un motor sin encoder, y siempre vigilándolo a mano (un driver que empuja un motor trabado se recalienta).

## Problemas frecuentes

| Síntoma | Causa probable |
|---|---|
| No llega `estado` | PC fuera de la red `prometeo`, agente caído, o IP del agente distinta (correr `set_net_config.sh` y regrabar) |
| Alarma "rueda quieta" con la rueda girando | encoder desconectado o mal pin (ver `Kconfig` de encoders) |
| Motor gira pero `rpm_med` = 0 | encoder del lado equivocado (cables cruzados) |
| Todo frenado y `failsafe: true` | sin comandos por 300 ms; mandar de nuevo el comando |
| Falla latcheada tras un atasco | `liberar` (si es sobreesfuerzo, esperar a que se enfríe el puente) |


---

## Firmware de test del driver nuevo (selftest)

`main_test_motores.c` ahora prueba `drivers/motores` (LEDC + rampa). Sin puerto serie: todo sale por micro-ROS.

**Topics** (`/prometeo/motores_test/`): `estado` (JSON 250 ms, con claves nuevas `falla`, `pedido`, `sentido`, `pwm`, `ramp_ms`, `fase`, `t_ok`, `t_fallo`), `rpm` (Float32MultiArray 50 ms), `resultados` (un test por mensaje, en ciclo cada 200 ms), `cmd`.

**Comandos**: `set X duty [ms]`, `setall a b c d [ms]`, `pausa`, `unlock`, `rpm X|all v [ms]`, `pid X|all kp ki kd [kff]`, `proteccion on|off`, `selftest`, `selftest abort`.

**Selftest** (levantar las ruedas; dura ~1,5 min). Lee el duty real de cada pin con `motores_get_pwm()`:

| Test | Criterio |
|---|---|
| T01 | bloqueado: pines en 0, `falla=true`, ignora ordenes |
| T02 | `motores_unlock()`: sin falla, pines en 0 |
| T03 | por motor: adelante IA>0/IB=0, atras IB>0/IA=0, los otros motores quietos; el detalle trae rpm propia/mayor ajena (si la ajena es mayor, cables de encoder cruzados) |
| T04 | nunca IA e IB a la vez ni duty sobre `MOTORES_PWM_MAX` (se evalua al final, cubre todo el selftest) |
| T05 | subida monotona, paso <= `ACCEL_STEP`, llega exacto; mide `ramp_ms` |
| T06 | bajada monotona, paso <= `DECEL_STEP`, no queda en (0, `MOTORES_MIN_PWM`) |
| T07 | inversion: exactamente un tick en 0 y sin salto de signo |
| T08 | `motores_get_sentido` conserva el ultimo sentido al frenar; `motores_get_duty` es float |
| T09 | `motores_lock()` en plena rampa: pines en 0 al instante y rechaza ordenes |
| T10 | +-1.5 se limita a `MOTORES_PWM_MAX`; NaN -> 0 |
| T11 | los 4 a la vez; desvio del periodo del lazo < 15 ms |
| M01 | (medida) menor duty con que arranca cada rueda: sirve para fijar `MOTORES_MIN_PWM` |
| M02 | (medida) rpm a 30/50/70/100 %; `!` marca no monotono (>10 % de caida) |
| M03 | (medida) rpm y signo al frenar tras adelante y tras atras |

Ver resultados: `ros2 topic echo /prometeo/motores_test/resultados` o la tabla del panel (`ros2 launch my_robot_bringup test_motores.launch.py`).

**Notas**
- El driver no tiene failsafe ni proteccion de atasco: los comandos manuales vencen solos (`ms`), EXT vence a los 300 ms y si se pierde el agente se frena.
- La rampa avanza un paso por llamada: el firmware llama cada 20 ms (`RAMP_PERIOD_MS`). En el lazo de rpm la rampa agrega un retardo al PID (con `MOTORES_MIN_PWM` en 0, 0->50 % tarda ~240 ms): tenerlo en cuenta al sintonizar.
- El panel ya no tiene los controles del firmware anterior (ciclo auto, rpm, PI, protección, ok/fallo): quedan manual por motor, giro en el lugar, comando de texto y selftest.

### Filtro pasa-bajos de los encoders

`encoder_get_rpm()` devuelve las rpm filtradas (primer orden, constante `PROMETEO_ENC_FILTRO_TAU_MS`, default 300 ms, 0 = sin filtro). `encoder_get_rpm_raw()` devuelve la medida cruda de la ventana. El filtro suaviza el escalon de una cuenta por ventana (15 rpm en 100 ms) pero atrasa: llega al 63 % en tau y despues de frenar baja de 3 rpm a las ~3,5 tau (a los 3 s sin cuentas se pone en 0 de golpe).

En el firmware de test: `rpm_med` = filtrada, `rpm_raw` = cruda (JSON, topic `/rpm` posiciones 10-13, serie `rpm_raw/{A..D}` en PlotJuggler). El selftest (T03, M01-M03) usa la cruda; el PID usa la filtrada.

### Calcular el trim de los motores (`firmware/scripts/calcular_trim.py`)

Usa el resultado M02 del selftest (rpm de cada rueda a 30/50/70/100 % de duty), ajusta una recta `rpm = a·duty + b` por motor y calcula `trim = a_ref / a_motor` (referencia por defecto: el motor más lento, así todos los trim son ≤ 1 y ninguno necesita más del 100 % de duty). Imprime la tabla, la diferencia de rpm entre motores antes/después, avisos y las líneas para `motors[]` en `motores.c`.

```
# en vivo (dentro del contenedor, mismo ROS_DOMAIN_ID): espera 3 corridas del selftest y promedia
python3 firmware/scripts/calcular_trim.py --vivo --corridas 3
# o con la línea M02 copiada del panel / de `ros2 topic echo /prometeo/motores_test/resultados`
python3 firmware/scripts/calcular_trim.py --texto "A:90/140/190/230 B:80/120/170/210 C:95/145/195/240 D:85/130/180/220"
```

Conviene promediar 3 o más corridas: cada rpm sale de una ventana de 100 ms (una cuenta del encoder ≈ 15 rpm). Opciones: `--ref min|mediana|A..D`, `--archivo`, `--niveles`. Un trim muy bajo (< 0,7) o un encoder en 0 suelen ser un problema mecánico o de cableado, no algo para compensar por software. Un solo `trim` escala el duty y no corrige el offset (zona muerta) distinto entre motores.


### Lazo de rpm: un PID por rueda

`lazo_rpm.c` (en `drivers/motores`, con el PID genérico de `pid.c`) toma la rpm pedida y la rpm **filtrada** del encoder de cada rueda y calcula el duty de ese motor. Cada motor tiene su propio PID y sus propias ganancias.

- **Comandos**: `rpm all 60 [ms]` (todas a 60 rpm), `rpm A -40` (solo A, hacia atrás), `rpm all 0` (parar), `pid all 0.002 0.008 0 0` (kp ki kd [kff] de las 4), `pid B 0.003 0.01 0` (solo B), `proteccion on|off`. El signo de la rpm es el sentido; el encoder mide solo magnitud. Sin comandos nuevos, el lazo se corta solo a los `ms` (def. 10 s, máx. 30 s).
- **Unidades**: kp [duty/rpm], ki [duty/(rpm·s)], kd [duty·s/rpm], kff [duty/rpm] (prealimentación: ~1/(rpm por unidad de duty), con la pendiente de M02 ≈ 0,004). Valores iniciales en menuconfig, "Prometeo - Lazo de rpm".
- **Algoritmo**: salida = kff·objetivo + P + I + D, limitada a [0, duty máx. (65 %)]. Anti-windup por integración condicional (no integra si ya satura hacia el mismo lado) y tope de la integral. La D es sobre la medida (sin golpe al cambiar el objetivo) y filtrada.
- **Frecuencia**: los PID corren cada ventana del encoder, `PROMETEO_ENC_RPM_HZ` (menuconfig "Prometeo - Encoders", 2-25 Hz, def. 10 Hz = 100 ms). Más Hz = rpm más fresca pero más gruesa (una cuenta = 60 / (40 · ventana) rpm: 15 rpm a 10 Hz, 37,5 rpm a 25 Hz). La constante del filtro del encoder (`PROMETEO_ENC_FILTRO_TAU_MS`) agrega atraso al lazo: conviene 2-3 ventanas o más.
- **Protección**: si una rueda con objetivo mide < 3 rpm durante `PROMETEO_LAZO_TRABADA_MS` (1,5 s) se frenan los 4 motores y `estado.alarma` dice cuál (rueda trabada, encoder sin señal o cables cruzados). Un `rpm`/`set` nuevo la borra.
- **Sintonía**: `ros2 launch my_robot_bringup test_motores.launch.py`, en PlotJuggler graficar `pid/meas/A` contra `pid/obj/A` y los términos `pid/p`, `pid/i`, `pid/d`, `pid/out`. Empezar con kp solo (ki = kd = 0) hasta que siga al objetivo sin oscilar, subir ki para eliminar el error permanente, kd al final y solo si hace falta. Si oscila, bajar kp/ki o la frecuencia del encoder.
- **Rumbo (ruedas en el piso)**: con `PROMETEO_LAZO_SOLO_ENC_TRASEROS` cada lado mide con su encoder trasero (los delanteros cuentan de más con carga). Con `PROMETEO_LAZO_MODO` = por lado, en vez de 4 PID hay uno de velocidad media y uno de **sincronía** sobre la diferencia de rpm der − izq, que suma +u/2 a un lado y −u/2 al otro (prioridad al rumbo si un lado satura). Su integral es el rumbo medido con los encoders. Ganancias: `pidw kp ki` (def. 0,01 / 0,04). Si un lado no tiene objetivo o está frenando, vuelve a 4 PID.
- **Rampa y arranque**: el objetivo sube a `PROMETEO_LAZO_RAMPA_RPM_S` (def. 150 rpm/s; frenar es inmediato). Con la rueda quieta la salida es al menos `PROMETEO_LAZO_ARRANQUE_x_PCT` (M01 del selftest: A 30, B 5, C 20, D 5) para que las 4 arranquen juntas. Mientras la rueda siga quieta la patada sube `PROMETEO_LAZO_ARRANQUE_SUBE_PCT_S` (def. 100 %/s) y cuando se mueve baja igual de rapido: en el piso hace falta mas que el M01 (medido en el aire).
- **Corrección por lado**: `corr izq der` (%, ±20): cada lado persigue |rpm|·(1 + corr/100). Con la sincronía casi no hace falta.
- **Telemetría**: topic `/prometeo/motores_test/pid` (100 ms, `[obj, med, out, P, I, D, FF] × A..D`); `estado` trae `rpm_obj`, `pid.{kp,ki,kd,kff}`, `proteccion` y `alarma`.
