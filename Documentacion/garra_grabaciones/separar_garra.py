# PROVISORIO (10/12/2026): separa de una grabacion los datos de la garra.
# Uso: python3 separar_garra.py grabacion_HHMMSS.txt
# Escribe garra_HHMMSS.json al lado de la grabacion, y muestra un resumen.
# Carpeta: ~/Documentos/Robotica/grabar (afuera del repo, se puede borrar entera)
#
# Por cada pedido de la garra (/garra/pedido: agarrar o soltar) guarda:
#   - cuando empezo y cuando termino, que pedia (accion, color, lado de la bandeja)
#   - donde estaba el robot (/prometeo/odom_laberinto) y que median los ultrasonidos
#   - donde vio la vision el cubo de ese color (/vision/detections, en metros desde
#     el robot: x adelante, y a la izquierda, z arriba): la ultima vez antes del
#     pedido y la primera durante el pedido
#   - los movimientos del brazo (/prometeo/brazo/cmd: base, hombro, codo, pinza en
#     grados) con el tiempo desde que empezo el pedido
#   - 11/12: como termino (/garra/respuesta): 'listo', 'no_pude' o 'sin respuesta', y a
#     que hora se apreto. accion 'agarrar' = agarrar el cubo, 'soltar' = depositarlo
#   - 11/12 (pedido del equipo de la garra):
#     posicion REAL del brazo (/prometeo/servos/estado, los servos van a ~45 grados/s);
#     el cubo despues del pedido (hasta 3 s despues de terminar); el angulo del servo de
#     la camara en cada deteccion (/prometeo/camara/cmd, 90 = derecha); si el robot se
#     movio (cmd_vel distinto de cero); en cuantas imagenes se vio el cubo del color
#     pedido. La grabacion completa NO se borra: queda al lado del json
import json, math, os, re, sys


def seg(linea):
    h, m, s = linea[:12].split(':')
    return int(h) * 3600 + int(m) * 60 + float(s)


def hora(t):
    return f'{int(t // 3600):02d}:{int(t % 3600 // 60):02d}:{t % 60:06.3f}'


def numeros(texto):
    return [float(x) for x in texto.split(',') if x.strip()]


def cerrar(pedido, t):
    pedido['cubo_visto'] = f'{len(vistas)} de {len(imagenes)} imagenes'
    pedido['_t_fin'] = t
    cerrados.append(pedido)


vistas, imagenes = set(), set()
archivo = sys.argv[1]
pedidos = []          # los pedidos de la garra, en orden
actual = None         # el pedido que esta abierto
pos = None            # (x, y, rumbo en grados)
distancias = None     # [izq, der, frente] en cm
cubos = {}            # color -> (t, deteccion) la ultima vez que la vision lo vio
por_id = {}           # id -> pedido (para anotar la respuesta)
servo_camara = None   # ultimo angulo pedido al servo de la camara
DESPUES_S = 3.0       # cuanto despues de terminar se sigue mirando el cubo
cerrados = []         # pedidos que terminaron hace menos de DESPUES_S

for linea in open(archivo, errors='ignore'):
    if len(linea) < 14 or linea[12:14] != '  ':
        continue
    t = seg(linea)
    resto = linea[14:]
    cerrados[:] = [c for c in cerrados if t - c['_t_fin'] <= DESPUES_S]
    if resto.startswith('/prometeo/odom_laberinto {'):
        m = re.search(r"'x': ([-0-9.e]+), 'y': ([-0-9.e]+)", resto)
        q = re.search(r"'z': ([-0-9.e]+), 'w': ([-0-9.e]+)", resto.split('orientation')[1])
        rumbo = math.degrees(2 * math.atan2(float(q.group(1)), float(q.group(2))))
        pos = (round(float(m.group(1)), 3), round(float(m.group(2)), 3), round(rumbo, 1))
    elif resto.startswith('/prometeo/distancias {'):
        distancias = numeros(re.search(r"'data': \[([^\]]*)\]", resto).group(1))[:3]
    elif resto.startswith('/vision/detections {'):
        for d in re.finditer(r"'kind': 'cube', 'color': '(\w+)', 'pose': OrderedDict\(\{'position': "
                             r"OrderedDict\(\{'x': ([-0-9.e]+), 'y': ([-0-9.e]+), 'z': ([-0-9.e]+)\}\)"
                             r".*?'confidence': ([-0-9.e]+)", resto):
            color = d.group(1)
            det = {'hora': hora(t), 'x_m': round(float(d.group(2)), 3),
                   'y_m': round(float(d.group(3)), 3), 'z_m': round(float(d.group(4)), 3),
                   'confianza': round(float(d.group(5)), 2),
                   'servo_camara': servo_camara,
                   'camara_derecha': servo_camara is None or abs(servo_camara - 90) < 1}
            cubos[color] = (t, det)
            if actual is not None and actual['color'] == color:
                vistas.add(t)
                if (actual['cubo_durante'] is None
                        or det['confianza'] > actual['cubo_durante']['confianza']):
                    actual['cubo_durante'] = det  # la deteccion mas segura (solo ese color)
            for c in cerrados:
                if c['color'] == color and c['cubo_despues'] is None:
                    c['cubo_despues'] = det
        if actual is not None:
            imagenes.add(t)
    elif resto.startswith('/prometeo/camara/cmd {'):
        servo_camara = float(re.search(r"'data': ([-0-9.e]+)", resto).group(1))
    elif resto.startswith('/prometeo/servos/estado {') and actual is not None:
        a = numeros(re.search(r"'data': \[([^\]]*)\]", resto).group(1))
        if len(a) >= 5:
            real = {'t_s': round(t - actual['_t0'], 2), 'base': a[1], 'hombro': a[2],
                    'codo': a[3], 'pinza': a[4]}
            previo = actual['brazo_real'][-1] if actual['brazo_real'] else None
            if previo is None or any(previo[k] != real[k] for k in ('base', 'hombro', 'codo', 'pinza')):
                actual['brazo_real'].append(real)   # solo cuando cambia
    elif resto.startswith('/prometeo/cmd_vel {') and actual is not None:
        v = [float(x) for x in re.findall(r"'[xyz]': ([-0-9.e]+)", resto)]
        if any(abs(x) > 1e-3 for x in v):
            actual['robot_se_movio'] = True
    elif resto.startswith('/garra/pedido {'):
        p = json.loads(re.search(r"'data': '(.*)'\}", resto).group(1))
        if p.get('accion'):
            if actual is not None and actual['id'] != p['id']:
                # Llego otro pedido sin que se cerrara el anterior: nadie contesto a
                # tiempo (tiempo_max_brazo_s) y Decision volvio a pedir
                actual['fin'] = hora(t)
                actual['duracion_s'] = round(t - actual['_t0'], 1)
                actual['nota'] = 'se corto sin respuesta: Decision volvio a pedir'
                cerrar(actual, t)
                actual = None
            if actual is None:
                visto = cubos.get(p.get('color'))
                actual = {'id': p['id'], 'accion': p['accion'], 'color': p.get('color', ''),
                          'lado': p.get('lado', ''), 'texto': p.get('texto', ''),
                          'inicio': hora(t), '_t0': t, 'fin': None, 'duracion_s': None,
                          'robot_x_y_rumbo': pos,
                          'ultrasonidos_izq_der_frente_cm': distancias,
                          'cubo_antes': None if visto is None else
                          dict(visto[1], hace_s=round(t - visto[0], 1)),
                          'cubo_durante': None, 'cubo_despues': None,
                          'resultado': 'sin respuesta', 'respondido_a_las': None,
                          'robot_se_movio': False, 'movimientos': [], 'brazo_real': []}
                vistas, imagenes = set(), set()
                pedidos.append(actual)
                por_id[p['id']] = actual
        elif actual is not None:
            actual['fin'] = hora(t)
            actual['duracion_s'] = round(t - actual['_t0'], 1)
            cerrar(actual, t)
            actual = None
    elif resto.startswith('/garra/respuesta {'):
        r = re.search(r'"id":\s*(\d+).*?"resultado":\s*"(\w+)"', resto)
        if r and int(r.group(1)) in por_id:
            pedido = por_id[int(r.group(1))]
            if pedido['respondido_a_las'] is None:
                pedido['resultado'] = r.group(2)
                pedido['respondido_a_las'] = hora(t)
    elif resto.startswith('/prometeo/brazo/cmd {') and actual is not None:
        a = numeros(re.search(r"'data': \[([^\]]*)\]", resto).group(1))
        actual['movimientos'].append({'t_s': round(t - actual['_t0'], 2),
                                      'base': a[0], 'hombro': a[1], 'codo': a[2], 'pinza': a[3]})

for p in pedidos:
    del p['_t0']
    p.pop('_t_fin', None)
    p.setdefault('cubo_visto', f'{len(vistas)} de {len(imagenes)} imagenes')
salida = os.path.join(os.path.dirname(os.path.abspath(archivo)),
                      'garra_' + os.path.basename(archivo).replace('grabacion_', '').replace('.txt', '.json'))
json.dump(pedidos, open(salida, 'w'), indent=2, ensure_ascii=False)

print(f'{len(pedidos)} pedidos de la garra -> {salida}')
for p in pedidos:
    print(f"\n#{p['id']} {p['texto']}  ({p['inicio']} a {p['fin'] or 'sin terminar'}, "
          f"{p['duracion_s']} s) -> {p['resultado'].upper()}"
          + (f" a las {p['respondido_a_las']}" if p['respondido_a_las'] else '')
          + f" {p.get('nota', '')}")
    print(f"  robot en {p['robot_x_y_rumbo']}, ultrasonidos izq/der/frente "
          f"{p['ultrasonidos_izq_der_frente_cm']}")
    print(f"  robot se movio: {'SI (no sirve de ejemplo)' if p['robot_se_movio'] else 'no'};"
          f" cubo visto en {p['cubo_visto']}")
    for cual in ('cubo_antes', 'cubo_durante', 'cubo_despues'):
        c = p[cual]
        if c:
            print(f"  {cual}: x={c['x_m']} m adelante, y={c['y_m']} m a la izquierda, "
                  f"z={c['z_m']} m (confianza {c['confianza']}, {c['hora']}, "
                  f"servo camara {c['servo_camara']})")
        else:
            print(f'  {cual}: la vision no lo vio')
    print(f"  {len(p['movimientos'])} movimientos del brazo [base, hombro, codo, pinza]:")
    for mv in p['movimientos']:
        print(f"    {mv['t_s']:6.1f} s  [{mv['base']:.0f}, {mv['hombro']:.0f}, "
              f"{mv['codo']:.0f}, {mv['pinza']:.0f}]")
    print(f"  {len(p['brazo_real'])} cambios de la posicion real (servos/estado)")
