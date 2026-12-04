#!/usr/bin/env python3
"""Sirve la carpeta web/ del panel (sin internet, sin dependencias).

    servidor_web.py <puerto> <carpeta> <ws> <ns> <cam> <pagina> <unidades>

La raiz ("/") redirige a <pagina> con lo que el panel necesita saber: el puerto de
rosbridge (ws), el namespace (ns), el puerto del video (cam) y las unidades que
arrancaron (u=nav,camara,...): asi el panel sabe que pestanas tienen algo andando.
Ademas, "/v1" abre panel.html y "/v2" abre panel_v2.html con esos mismos datos: los dos
paneles se pueden abrir desde cualquier compu de la red (http://<ip>:<puerto>/v2).
No escribe nada en la terminal por cada pedido: es lo mas liviano posible.
"""

import functools
import http.server
import sys


class Manejador(http.server.SimpleHTTPRequestHandler):
    redireccion = '/'
    atajos = {}   # '/v1' -> '/panel.html?ws=...'

    def do_GET(self):
        ruta = self.path.split('?')[0]
        destino = self.redireccion if ruta in ('', '/', '/index.html') else self.atajos.get(ruta.rstrip('/'))
        if destino:
            self.send_response(302)
            self.send_header('Location', destino)
            self.end_headers()
        else:
            super().do_GET()

    def end_headers(self):
        # El panel cambia seguido: que el navegador no use una copia vieja
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def log_message(self, *args):
        pass


def main():
    if len(sys.argv) < 7:
        sys.exit(__doc__)
    puerto, carpeta, ws, ns, cam, pagina = sys.argv[1:7]
    unidades = sys.argv[7] if len(sys.argv) > 7 else ''
    datos = f'ws={ws}&ns={ns}&cam={cam}&u={unidades}'
    Manejador.redireccion = f'/{pagina}?{datos}'
    Manejador.atajos = {'/v1': f'/panel.html?{datos}', '/v2': f'/panel_v2.html?{datos}'}
    try:
        http.server.ThreadingHTTPServer(
            ('', int(puerto)), functools.partial(Manejador, directory=carpeta)).serve_forever()
    except OSError as e:
        print(f'[web] No pude usar el puerto {puerto} ({e}). Hay otro panel andando? '
              'Cerrarlo, o usar web_port:=<otro>.', flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
