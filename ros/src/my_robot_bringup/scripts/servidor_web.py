#!/usr/bin/env python3
"""Sirve la carpeta web/ del panel (sin internet, sin dependencias).

    servidor_web.py <puerto> <carpeta> <ws> <ns> <cam> <pagina> <unidades>

La raiz ("/") redirige a <pagina> con lo que el panel necesita saber: el puerto de
rosbridge (ws), el namespace (ns), el puerto del video (cam) y las unidades que
arrancaron (u=nav,camara,...): asi el panel sabe que pestanas tienen algo andando.
No escribe nada en la terminal por cada pedido: es lo mas liviano posible.
"""

import functools
import http.server
import sys


class Manejador(http.server.SimpleHTTPRequestHandler):
    redireccion = '/'

    def do_GET(self):
        if self.path.split('?')[0] in ('', '/', '/index.html'):
            self.send_response(302)
            self.send_header('Location', self.redireccion)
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
    Manejador.redireccion = f'/{pagina}?ws={ws}&ns={ns}&cam={cam}&u={unidades}'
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
