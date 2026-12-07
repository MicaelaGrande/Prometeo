# El vigia de la conexion con la ESP32 (robot real 03/12/2026: el wifi se corto
# 20 s y el mover tomo la desconexion como sensores rotos).
#
# Separa dos cosas que hay que tratar distinto:
# - Se desconecto: no llega NINGUN dato de la ESP32 (ni ultrasonidos, ni IMU, ni
#   encoders). La ESP32 tampoco recibe ordenes y frena sola: el conductor pausa la
#   maniobra y la retoma igual cuando vuelve.
# - Falla un sensor: unos llegan y otros no. No es la conexion: el conductor usa lo
#   que haya, como siempre (por ejemplo, giro sin IMU con encoders).
#
# Es Python comun, sin ROS: se prueba sin robot (test/test_conexion.py).


class VigiaConexion:
    """Dice si la ESP32 esta desconectada. El nodo le avisa cada dato que llega
    (llego) y en cada vuelta del reloj le pregunta (mirar).

    Se desconecto: hace mas de espera_s que no llega ningun dato.
    Volvio: llegan datos (de cualquier sensor) sin huecos mayores que hueco_max_s
    durante parejo_s seguidos. Un dato suelto no alcanza: con el wifi malo llegan de
    a uno con huecos de segundos, y retomar con cada uno seria arrancar y frenar a
    los tirones. Cualquier sensor y no solo los ultrasonidos: si vuelve la conexion
    con un sensor roto, no tiene que quedar pausado para siempre (el sensor roto lo
    maneja la maniobra, como siempre).
    """

    def __init__(self, espera_s, hueco_max_s, parejo_s):
        self.espera_s = espera_s
        self.hueco_max_s = hueco_max_s
        self.parejo_s = parejo_s
        self.desconectada = False
        self._ultimo = None          # hora del ultimo dato (de cualquier sensor)
        self._parejo_desde = None    # desde cuando llegan sin huecos
        # Cuanto estuvo desconectada en total (07/12): Mapeo lo resta del tiempo de cada
        # tramo, porque el robot estuvo frenado y el reloj siguio. Cuenta desde el
        # ultimo dato (la ESP32 frena sola a los 300 ms) hasta que vuelve.
        self.segundos_desconectada = 0.0
        self._mirado = None          # hora del mirar anterior

    def llego(self, hora):
        """Llego un dato de la ESP32 (cualquiera) a esta hora."""
        if self._ultimo is None or hora - self._ultimo > self.hueco_max_s:
            self._parejo_desde = hora        # hubo un hueco: la racha empieza de nuevo
        self._ultimo = hora

    def mirar(self, ahora):
        """True si esta desconectada. Antes del primer dato no cuenta como
        desconexion: al arrancar todavia no llego nada."""
        if self._ultimo is None:
            return False
        if not self.desconectada:
            self.desconectada = ahora - self._ultimo > self.espera_s
            if self.desconectada:
                self.segundos_desconectada += ahora - self._ultimo
        else:
            self.segundos_desconectada += ahora - self._mirado
            if (ahora - self._ultimo <= self.hueco_max_s
                    and ahora - self._parejo_desde >= self.parejo_s):
                self.desconectada = False
        self._mirado = ahora
        return self.desconectada


def _normalizar_grados(a):
    return (a + 180.0) % 360.0 - 180.0


class AnguloTrasReinicio:
    """Corrige el angulo de la IMU cuando la ESP32 se reinicia (robot real 03/12 16:13:
    hueco de 7 s y el angulo volvio de -178.9 a 0.0: la brujula quedo dada vuelta).

    La IMU arranca en 0 al bootear (firmware imu.c). Durante el corte la ESP32 frena
    sola, asi que el robot no giro: el angulo de verdad es el de antes del corte. Se
    guarda la diferencia (correccion) y se suma a todo lo que llegue despues.

    - Reinicio: despues de un hueco de mas de hueco_s llega un angulo a menos de
      cero_grados de 0, y antes no estaba cerca de 0.
    - Calibrar / poner a cero a proposito: el angulo salta a ~0 SIN hueco. Ahi la
      correccion se borra (el cero nuevo es el que se quiso).
    """

    def __init__(self, hueco_s, cero_grados=1.0, salto_grados=20.0):
        self.hueco_s = hueco_s
        self.cero_grados = cero_grados
        self.salto_grados = salto_grados
        self.correccion = 0.0
        self.reinicios = 0
        self._crudo = None            # (angulo crudo, hora) del ultimo dato
        self._corregido = None

    def llego(self, crudo, hora):
        """Devuelve el angulo corregido (grados) y si recien detecto un reinicio."""
        reinicio = False
        if self._crudo is not None:
            crudo_antes, hora_antes = self._crudo
            cerca_de_cero = abs(crudo) <= self.cero_grados
            salto = abs(_normalizar_grados(crudo - crudo_antes)) >= self.salto_grados
            if hora - hora_antes > self.hueco_s:
                if cerca_de_cero and abs(self._corregido) > self.cero_grados:
                    self.correccion = _normalizar_grados(self._corregido - crudo)
                    self.reinicios += 1
                    reinicio = True
            elif cerca_de_cero and salto:
                self.correccion = 0.0     # lo pusieron a cero a proposito
        self._crudo = (crudo, hora)
        self._corregido = _normalizar_grados(crudo + self.correccion)
        return self._corregido, reinicio
