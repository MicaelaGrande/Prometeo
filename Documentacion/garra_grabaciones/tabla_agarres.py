#!/usr/bin/env python3
"""Arma la tabla de agarres a partir de los garra_*.json de esta carpeta.

Uso:
    python3 tabla_agarres.py                    # imprime la tabla
    python3 tabla_agarres.py --md TABLA_AGARRES.md   # ademas la guarda

Que hace:
- Junta en un "intento" los pedidos seguidos del mismo agarrar/soltar y color
  cuando el anterior se corto a los 60 s (Decision volvio a pedir lo mismo).
- Busca los cierres de la pinza (pasa de abierta a cerrada) con el brazo abajo.
- Deduce el resultado, porque la grabacion todavia no guarda Listo / No pude:
    * si en el mismo intento hubo otro cierre despues: fallo (se reintento)
    * si el ultimo cierre y despues Decision pidio soltar ese color: bueno
    * si despues pidio agarrar otro color: fallo (probable)
    * si no hay nada despues: desconocido
- Toma la ultima deteccion confiable del cubo del intento hasta el cierre
  (confianza >= 0.8 y altura de cubo en soporte), en base_footprint
  (x adelante, y izquierda, z arriba, metros).

Provisorio: solo lee los json, no usa ROS.
"""
import argparse
import glob
import json
import math
import os

PINZA_ABIERTA = 80   # pinza >= esto: abierta
PINZA_CERRADA = 50   # pinza <= esto: cerrada
HOMBRO_ABAJO = 70    # hombro >= esto: brazo bajado (cerca del cubo)
CONF_MIN = 0.8
Z_SOPORTE = (0.08, 0.16)  # centro del cubo sobre el soporte de 11 cm


def leer_pedidos(carpeta):
    pedidos = []
    for ruta in sorted(glob.glob(os.path.join(carpeta, 'garra_*.json'))):
        archivo = os.path.basename(ruta)[len('garra_'):-len('.json')]
        with open(ruta) as f:
            for p in json.load(f):
                p['archivo'] = archivo
                pedidos.append(p)
    return pedidos


def se_corto(p):
    return 'se corto' in (p.get('nota') or '').replace('ó', 'o')


def agrupar(pedidos):
    """Lista de intentos; cada intento es una lista de pedidos."""
    intentos = []
    for p in pedidos:
        if intentos:
            ant = intentos[-1][-1]
            if (ant['archivo'] == p['archivo'] and se_corto(ant)
                    and ant['accion'] == p['accion']
                    and ant['color'] == p['color']):
                intentos[-1].append(p)
                continue
        intentos.append([p])
    return intentos


def hora_mas(inicio, t_s):
    h, m, s = inicio.split(':')
    total = int(h) * 3600 + int(m) * 60 + float(s) + t_s
    return '%02d:%02d:%02d' % (total // 3600, total % 3600 // 60, total % 60)


def cierres(intento):
    """(pedido, movimiento) de cada cierre de la pinza con el brazo abajo."""
    out = []
    pinza_ant = None
    for p in intento:
        for m in p['movimientos']:
            if (pinza_ant is not None and pinza_ant >= PINZA_ABIERTA
                    and m['pinza'] <= PINZA_CERRADA
                    and m['hombro'] >= HOMBRO_ABAJO):
                out.append((p, m))
            pinza_ant = m['pinza']
    return out


def cubo_confiable(intento, hasta_pedido):
    """Ultima deteccion confiable del cubo en el intento hasta ese pedido."""
    mejor = None
    for p in intento:
        for clave in ('cubo_antes', 'cubo_durante'):
            c = p.get(clave)
            if not c:
                continue
            if clave == 'cubo_antes' and (c.get('hace_s') or 0) > 5:
                continue
            if (c['confianza'] >= CONF_MIN
                    and Z_SOPORTE[0] <= c['z_m'] <= Z_SOPORTE[1]):
                mejor = c
        if p is hasta_pedido:
            break
    return mejor


def resultado(intento, siguiente, es_ultimo):
    if not es_ultimo:
        return 'falló (reintentó)'
    if siguiente is None:
        return 'desconocido'
    color = intento[0]['color']
    if siguiente[0]['accion'] == 'soltar' and siguiente[0]['color'] == color:
        return 'bueno (después pidió soltar)'
    if siguiente[0]['accion'] == 'agarrar' and siguiente[0]['color'] != color:
        return 'falló (probable: pasó a otro color)'
    return 'desconocido'


def filas(pedidos):
    intentos = agrupar(pedidos)
    out = []
    for i, intento in enumerate(intentos):
        sig = intentos[i + 1] if i + 1 < len(intentos) else None
        if sig is not None and sig[0]['archivo'] != intento[0]['archivo']:
            sig = None
        p0 = intento[0]
        ids = ','.join(str(p['id']) for p in intento)
        base = {
            'archivo': p0['archivo'], 'pedidos': ids, 'accion': p0['accion'],
            'color': p0['color'],
            'frente_cm': p0['ultrasonidos_izq_der_frente_cm'][2],
        }
        cs = cierres(intento)
        if p0['accion'] == 'soltar':
            abre = [m for p in intento for m in p['movimientos']
                    if m['pinza'] >= PINZA_ABIERTA and m['hombro'] >= HOMBRO_ABAJO]
            m = abre[0] if abre else None
            out.append(dict(base, hora=p0['inicio'][:8], cubo=None, mov=m,
                            res='abrió abajo' if m else 'sin abrir abajo'))
            continue
        if not cs:
            n = sum(len(p['movimientos']) for p in intento)
            out.append(dict(base, hora=p0['inicio'][:8], cubo=None, mov=None,
                            res='sin movimientos' if n == 0 else 'no cerró la pinza'))
            continue
        for k, (p, m) in enumerate(cs):
            out.append(dict(base, hora=hora_mas(p['inicio'], m['t_s']),
                            cubo=cubo_confiable(intento, p), mov=m,
                            res=resultado(intento, sig, k == len(cs) - 1)))
    return out


def tabla_md(fs):
    lineas = [
        '| Archivo | Pedidos | Acción | Color | Hora | Frente (cm) '
        '| Cubo x / y / z (m) | Conf. | Ángulo al cubo | Base | Hombro | Codo '
        '| Pinza | Resultado |',
        '|' + '---|' * 14,
    ]
    for f in fs:
        c, m = f['cubo'], f['mov']
        if c:
            cubo = '%.3f / %+.3f / %.3f' % (c['x_m'], c['y_m'], c['z_m'])
            conf = '%.2f' % c['confianza']
            ang = '%+.0f°' % math.degrees(math.atan2(c['y_m'], c['x_m']))
        else:
            cubo, conf, ang = 'sin dato confiable', '', ''
        if f['accion'] == 'soltar':
            cubo, conf, ang = '', '', ''
        ang_m = ('%d' % m['base'], '%d' % m['hombro'], '%d' % m['codo'],
                 '%d' % m['pinza']) if m else ('', '', '', '')
        lineas.append('| %s | %s | %s | %s | %s | %.0f | %s | %s | %s | %s | %s | %s | %s | %s |' % (
            f['archivo'], f['pedidos'], f['accion'], f['color'], f['hora'],
            f['frente_cm'], cubo, conf, ang, *ang_m, f['res']))
    return '\n'.join(lineas)


def resumen_md(fs):
    buenos = [f for f in fs if f['res'].startswith('bueno')]
    cierres_ = [f for f in fs if f['accion'] == 'agarrar' and f['mov']]
    lin = ['', 'Agarres buenos: %d de %d cierres de la pinza.' % (len(buenos), len(cierres_))]
    if buenos:
        prom = lambda k: sum(f['mov'][k] for f in buenos) / len(buenos)
        lin.append('Promedio de los buenos: base %.0f, hombro %.0f, codo %.0f.'
                   % (prom('base'), prom('hombro'), prom('codo')))
    lin.append('')
    lin.append('Base contra ángulo al cubo (solo cierres con dato confiable):')
    lin.append('')
    for f in cierres_:
        c = f['cubo']
        if not c:
            continue
        ang = math.degrees(math.atan2(c['y_m'], c['x_m']))
        lin.append('- %s %s: ángulo %+.0f°, base − 100 = %+d → %s' % (
            f['archivo'], f['hora'], ang, f['mov']['base'] - 100, f['res']))
    return '\n'.join(lin)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--carpeta', default=os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument('--md', help='guardar la tabla en este archivo markdown')
    args = ap.parse_args()
    fs = filas(leer_pedidos(args.carpeta))
    texto = tabla_md(fs) + '\n' + resumen_md(fs) + '\n'
    print(texto)
    if args.md:
        with open(args.md, 'w') as f:
            f.write('# Tabla de agarres\n\n'
                    'Generada con `python3 tabla_agarres.py --md TABLA_AGARRES.md`. '
                    'No editar a mano: volver a correr el script cuando lleguen '
                    'grabaciones nuevas.\n\n'
                    'El resultado es **deducido** (la grabación todavía no guarda '
                    'Listo / No pude). Ángulos `[base, hombro, codo, pinza]` en grados; '
                    'cubo en `base_footprint` (x adelante, y izquierda, z arriba).\n\n'
                    + texto)


if __name__ == '__main__':
    main()
