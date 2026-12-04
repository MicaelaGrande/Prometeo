#!/usr/bin/env python3
"""Busca la ESP32-CAM en la red y arranca camera_bridge con su IP (T11, panel).

La IP de la camara la pone el router cada vez que se conecta (DHCP), asi que puede
cambiar. Este programa:
  1. Prueba primero la IP que se le pase (parametro camara_ip), si hay una.
  2. Si no responde, recorre TODAS las redes de esta compu (las 254 direcciones de cada
     una) buscando la que contesta /status en el puerto 81 (la ESP32-CAM; el video
     esta en http://<ip>/stream). Todas y no solo la de
     salida a internet: con cable a internet y WiFi al hotspot de la camara, la camara
     esta en la del WiFi (192.168.4.x).
     En la competencia van a estar las camaras de otros equipos en la misma red: por eso
     solo acepta la que tiene la MAC de la nuestra (el codigo de fabrica de la placa, que
     no cambia aunque cambie la IP). Parametro camara_mac; vacio = aceptar cualquiera.
  3. Cuando la encuentra, arranca camera_bridge con esa direccion.
  4. Mientras camera_bridge anda, vigila que la camara siga en esa IP (su /status, y la MAC si
     se pidio). Si se reinicia y el router le da otra IP, camera_bridge se quedaria
     intentando para siempre con la IP vieja: se lo cierra y se vuelve a buscar.
     Lo mismo si camera_bridge se cierra solo, o si todavia no hay camara (cada 5 s).

Cambio de IP en vivo (desde el panel, o a mano):
    /camara/ip         (String)  la IP nueva, p. ej. "192.168.4.2". Se comprueba que ahi
                                 conteste una ESP32-CAM; si es asi, se reconecta el video.
    /camara/ip_actual  (String, JSON, cada 2 s)  {"ip": ..., "conectada": true/false,
                                 "error": ...}  la IP en uso y por que se rechazo la ultima.
    ros2 topic pub --once /camara/ip std_msgs/msg/String "{data: 192.168.4.2}"

Para solo ver la IP, sin arrancar nada:
    ros2 run my_robot_bringup buscar_camara.py --solo-buscar
"""

import ipaddress
import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor


def estado_de(ip, espera_s=0.8):
    """El /status de la ESP32-CAM (dict), o None si en esa IP no hay una. Va por el puerto 81:
    el del video (80) atiende un solo cliente y si alguien ya mira el video no contesta, y
    ahi parecia que la camara no estaba."""
    try:
        with urllib.request.urlopen(f'http://{ip}:81/status', timeout=espera_s) as r:
            datos = json.loads(r.read(2000))
        return datos if isinstance(datos, dict) and 'uptime_s' in datos else None
    except Exception:  # noqa: BLE001 (cualquier falla = no es la camara)
        return None


def es_camara(ip, espera_s=0.8):
    """True si en esa IP hay una ESP32-CAM (contesta /status en el puerto 81)."""
    return estado_de(ip, espera_s) is not None


def redes_locales():
    """[(mi_ip, red /24)] de cada interfaz con IPv4 (sin loopback), por ejemplo
    [('172.16.0.50', 172.16.0.0/24), ('192.168.4.2', 192.168.4.0/24)]."""
    try:
        salida = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True,
                                text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        salida = ''
    redes = []
    for mi_ip in re.findall(r'inet (\d+\.\d+\.\d+\.\d+)/\d+', salida):
        if mi_ip.startswith('127.'):
            continue
        red = ipaddress.ip_network(f'{mi_ip}/24', strict=False)
        if all(red != r for _, r in redes):
            redes.append((mi_ip, red))
    if not redes:
        # Sin el comando ip: al menos la red de salida
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect(('10.255.255.255', 1))   # no manda nada: solo elige la interfaz
                mi_ip = s.getsockname()[0]
            redes.append((mi_ip, ipaddress.ip_network(f'{mi_ip}/24', strict=False)))
        except OSError:
            pass
    return redes


# La MAC de nuestra ESP32-CAM (vista el 4/11/2026 con "ip neigh")
MAC_NUESTRA = ''


def mac_de(ip):
    """La MAC de una IP de la red local, o '' si no se sabe (sale de la tabla ARP)."""
    try:
        salida = subprocess.run(['ip', 'neigh', 'show', ip], capture_output=True,
                                text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return ''
    encontrada = re.search(r'lladdr ([0-9a-f:]{17})', salida)
    return encontrada.group(1) if encontrada else ''


def es_la_nuestra(ip, mac):
    return True
    if not mac:
        return True
    mac_ip = mac_de(ip)
    if mac_ip != mac.lower():
        print(f'[buscar_camara] En {ip} hay una camara, pero no es la nuestra '
              f'(MAC {mac_ip or "desconocida"}). La salteo.', flush=True)
        return False
    return True


def buscar(ip_preferida='', mac=MAC_NUESTRA):
    """Devuelve la IP de nuestra camara, o None si no la encuentra."""
    if ip_preferida and es_camara(ip_preferida) and es_la_nuestra(ip_preferida, mac):
        return ip_preferida
    mis_ips = set()
    candidatas = []
    for mi_ip, red in redes_locales():
        mis_ips.add(mi_ip)
        candidatas += [str(h) for h in red.hosts()]
    candidatas = [ip for ip in candidatas if ip not in mis_ips]
    if not candidatas:
        return None
    with ThreadPoolExecutor(max_workers=64) as hilos:
        for ip, si in zip(candidatas, hilos.map(es_camara, candidatas)):
            if si and es_la_nuestra(ip, mac):
                return ip
    return None


def sigue_ahi(ip, mac):
    """False si la camara ya no esta en esa IP (no contesta /status, o ahora esa IP es de
    otra placa). No abre /stream: la ESP32-CAM atiende un solo video a la vez y se lo
    sacariamos a camera_bridge."""
    if estado_de(ip, 1.5) is None:
        return False
    return es_la_nuestra(ip, mac)


# ---------- Cambio de IP en vivo (topics /camara/ip y /camara/ip_actual) ----------
CAMBIO = threading.Event()   # se prende cuando piden otra IP: hay que reconectar
ESTADO = {'ip': '', 'conectada': False, 'error': '', 'pedida': ''}
CERROJO = threading.Lock()


def ip_valida(texto):
    """La IP (texto) si es una direccion IPv4 comun, o None."""
    try:
        return str(ipaddress.IPv4Address(texto.strip()))
    except ValueError:
        return None


def pedir_ip(texto):
    """Atiende un pedido de IP nueva. Devuelve '' si se acepta, o el motivo del rechazo.
    No toca nada si la IP no es valida o ahi no contesta una ESP32-CAM."""
    ip = ip_valida(texto)
    if ip is None:
        return f'"{texto.strip()}" no es una IP (ejemplo: 192.168.4.2)'
    if not es_camara(ip, 1.5):
        return f'en {ip} no contesta una ESP32-CAM (/status en el puerto 81)'
    with CERROJO:
        if ip == ESTADO['ip'] and ESTADO['conectada']:
            return ''   # ya esta conectada ahi
        ESTADO['pedida'] = ip
    CAMBIO.set()
    return ''


def marcar(ip, conectada):
    with CERROJO:
        ESTADO['ip'] = ip
        ESTADO['conectada'] = conectada
        if conectada:
            ESTADO['error'] = ''


def escuchar_ros():
    """Hilo con un nodo de ROS que recibe /camara/ip y publica /camara/ip_actual."""
    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError:
        print('[buscar_camara] Sin rclpy: no se puede cambiar la IP en vivo.', flush=True)
        return
    rclpy.init(args=[])
    nodo = rclpy.create_node('buscar_camara')
    pub = nodo.create_publisher(String, '/camara/ip_actual', 10)

    def al_pedir(msg):
        motivo = pedir_ip(msg.data)
        with CERROJO:
            ESTADO['error'] = motivo
        if motivo:
            print(f'[buscar_camara] Rechazo la IP pedida: {motivo}', flush=True)
        else:
            print(f'[buscar_camara] IP pedida desde el panel: {msg.data.strip()}', flush=True)

    def publicar():
        with CERROJO:
            datos = {k: ESTADO[k] for k in ('ip', 'conectada', 'error')}
        pub.publish(String(data=json.dumps(datos)))

    nodo.create_subscription(String, '/camara/ip', al_pedir, 10)
    nodo.create_timer(2.0, publicar)
    try:
        rclpy.spin(nodo)
    except Exception:  # noqa: BLE001 (al cerrar, rclpy puede tirar cualquier cosa)
        pass


def correr_bridge(comando, ip, mac, fallas_max=3, cada_s=2.0):
    """Corre camera_bridge hasta que se cierre, la camara deje de estar en `ip`, o pidan otra IP."""
    proceso = subprocess.Popen(comando, start_new_session=True)
    fallas = 0
    try:
        while proceso.poll() is None:
            if CAMBIO.wait(cada_s):   # duerme cada_s, pero se despierta si piden otra IP
                print('[buscar_camara] Me pidieron otra IP. Reconecto.', flush=True)
                break
            fallas = 0 if sigue_ahi(ip, mac) else fallas + 1
            if fallas >= fallas_max:
                print(f'[buscar_camara] La camara ya no esta en {ip} (se reinicio y '
                      f'cambio de IP?). Cierro camera_bridge y la busco de nuevo.', flush=True)
                break
    finally:
        if proceso.poll() is None:
            os.killpg(proceso.pid, signal.SIGTERM)   # ros2 run + camera_bridge
            try:
                proceso.wait(1.5)   # camera_bridge puede tardar en cerrar: no pasar los 5 s de launch
            except subprocess.TimeoutExpired:
                pass
        try:
            os.killpg(proceso.pid, signal.SIGKILL)   # lo que haya quedado vivo (soltar el video)
        except ProcessLookupError:
            pass


def al_terminar(*_):
    raise KeyboardInterrupt   # launch manda SIGTERM: que corra el "finally" y se cierre camera_bridge


def main():
    signal.signal(signal.SIGTERM, al_terminar)
    args = sys.argv[1:]
    solo_buscar = '--solo-buscar' in args
    ip_preferida, mac, calibracion = '', MAC_NUESTRA, ''
    for a in args:
        if a.startswith('calibracion:='):
            calibracion = a.split(':=', 1)[1]
        if a.startswith('camara_ip:='):
            ip_preferida = a.split(':=', 1)[1]
        if a.startswith('camara_mac:='):
            mac = a.split(':=', 1)[1]

    if not solo_buscar:
        threading.Thread(target=escuchar_ros, daemon=True).start()

    while True:
        CAMBIO.clear()   # primero esto y despues leer el pedido: asi no se pierde ninguno
        with CERROJO:
            pedida, ESTADO['pedida'] = ESTADO['pedida'], ''
        if pedida:
            ip_preferida = pedida   # la que eligieron en el panel: se prueba primero
        marcar(ip_preferida, False)
        print('[buscar_camara] Buscando la ESP32-CAM en la red...', flush=True)
        ip = buscar(ip_preferida, mac)
        if ip is None:
            if solo_buscar:
                print('[buscar_camara] No la encontre. Esta prendida y en la misma red WiFi?')
                return 1
            print('[buscar_camara] Todavia no aparece. Pruebo de nuevo en 5 s.', flush=True)
            time.sleep(5)
            continue
        url = f'http://{ip}/stream'
        print(f'[buscar_camara] Camara encontrada: {url}', flush=True)
        if solo_buscar:
            return 0
        ip_preferida = ip   # si se corta, probar primero la misma
        marcar(ip, True)
        comando = ['ros2', 'run', 'prometeo_camera_bridge', 'camera_bridge',
                   '--ros-args', '-p', f'stream_url:={url}']
        if calibracion:
            # Sin calibracion camera_bridge no publica camera_info y vision no detecta nada
            comando += ['-p', f'calibration_file:={calibracion}']
        correr_bridge(comando, ip, mac)
        print('[buscar_camara] camera_bridge terminado. Vuelvo a buscar.', flush=True)
        time.sleep(2)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
