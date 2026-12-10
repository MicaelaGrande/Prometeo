# Deteccion de lugares: darse cuenta de que el robot llego a una curva, una
# bifurcacion o un callejon, mirando los ultrasonidos.
#
# El diseno esta en Documentacion/ARQUITECTURA.md, seccion 6, detector_lugares.
#
# Son solo cuentas, sin ROS: reciben numeros y devuelven numeros, asi se pueden
# probar sin robot y sin simulador. Las distancias van en cm.
# None significa "el sensor no tiene dato".
# De ROS solo usa las constantes de Lugar (los textos que entiende Decision).

import math

from prometeo_interfaces.msg import Lugar


# Lo que manda la ESP32 (y hcsr04_sim en Gazebo) en /distancias, en cm.
# Igual que en firmware/micro_ros/logica/sensores.h y prometeo_sensores/distancias_a_range.py.
DIST_LEJOS_CM = 400.0   # esto o mas = no hubo eco (no hay nada adelante)


def distancia_a_lectura(cm):
    """Pasa un valor de /distancias a lo que entiende el detector.

    Negativo = el sensor fallo -> None (no se sabe).
    DIST_LEJOS_CM o mas = sin eco -> inf (lejos, abierto).
    Si no, el mismo numero en cm.
    """
    if cm is None or math.isnan(cm) or cm < 0:
        return None
    if cm >= DIST_LEJOS_CM:
        return math.inf
    return float(cm)


def costado_abierto(medida_cm, promedio_cm, salto_cm):
    """True si este costado mide mucho mas que el promedio del pasillo, False si no.

    None si no hay dato: no se sabe. inf (sin eco, nada cerca) cuenta como abierto,
    y no necesita un caso aparte: infinito menos el promedio sigue siendo infinito.
    """
    if medida_cm is None:
        return None
    return medida_cm - promedio_cm >= salto_cm


def lectura_vigente(medida_cm, hora_s, ahora_s, edad_maxima_s):
    """La medida si es reciente; None si nunca llego o es mas vieja que edad_maxima_s.

    Cada ultrasonido manda su lectura por separado. Si uno deja de mandar (por ejemplo,
    se corta el WiFi de la ESP32), el nodo no tiene que seguir confiando en la ultima:
    pasa a ser "no se sabe".
    """
    if hora_s is None or ahora_s - hora_s > edad_maxima_s:
        return None
    return medida_cm



def frente_muy_cerca(frente_cm, distancia_cm):
    """True si el frente esta mas cerca que distancia_cm. None si no hay dato.

    Sirve para confirmar un costado abierto sin esperar las N lecturas: si el
    robot esperara, podria llegar a la pared antes de terminar de contar.
    Un "no se sabe" (None) no saltea la espera.
    """
    if frente_cm is None:
        return None
    return frente_cm <= distancia_cm

class Confirmador:
    """Confirma que un costado esta abierto cuando lo ve N veces seguidas.

    Cada costado tiene su propio Confirmador, asi no comparten la cuenta.
    Abierto suma 1, cerrado vuelve a 0 y "no se sabe" (None) deja la cuenta igual.
    """

    def __init__(self, lecturas_necesarias):
        self.lecturas_necesarias = lecturas_necesarias
        self.cuenta = 0

    def agregar(self, abierto):
        """Recibe True, False o None. Devuelve True si ya esta confirmado."""
        if abierto is True:
            self.cuenta += 1
        elif abierto is False:
            self.cuenta = 0
        # None (no se sabe): la cuenta queda igual
        return self.cuenta >= self.lecturas_necesarias



class Promedio:
    """Va sumando las lecturas de un costado y dice su promedio.

    Hay uno para cada costado: el robot no siempre va justo en el medio, y asi
    cada costado se compara contra lo que venia midiendo el mismo.
    """

    def __init__(self):
        self.suma = 0.0
        self.cantidad = 0

    def agregar(self, medida_cm):
        """Suma una lectura. Ignora None (sin dato) e inf (sin eco): no son una pared."""
        if medida_cm is None or math.isinf(medida_cm):
            return
        self.suma += medida_cm
        self.cantidad += 1

    def reiniciar(self):
        """Borra todo y arranca de cero (se usa cuando aparece una pared nueva)."""
        self.suma = 0.0
        self.cantidad = 0

    def valor(self):
        """El promedio, o None si todavia no sumo ninguna lectura."""
        if self.cantidad == 0:
            return None
        return self.suma / self.cantidad


def armar_lugar(izquierda_abierta, adelante_abierto, derecha_abierta):
    """Con lo que quedo abierto, arma (tipo, salidas) para avisarle a Decision.

    Es el traductor entre el detector y Decision: recibe tres si/no y devuelve
    lo que va en /navegacion/lugar. El tipo sale de contar las salidas:
    0 = callejon, 1 = curva, 2 o mas = bifurcacion.
    Las salidas van siempre en el mismo orden: izquierda, adelante, derecha.
    Los textos son las constantes de Lugar.msg, escritos una sola vez para
    navegacion y Decision.
    """
    salidas = [nombre for nombre, abierta in (
        (Lugar.IZQUIERDA, izquierda_abierta),
        (Lugar.ADELANTE, adelante_abierto),
        (Lugar.DERECHA, derecha_abierta)) if abierta]
    if len(salidas) == 0:
        return Lugar.CALLEJON, salidas
    if len(salidas) == 1:
        return Lugar.CURVA, salidas
    return Lugar.BIFURCACION, salidas


# ===================== Maquina de estados =====================
# Se acuerda de en que etapa esta el robot, para avisar una sola vez por lugar
# (como tocar el timbre una vez y esperar, en vez de tocarlo sin parar).

# Las etapas del detector. Constantes, igual que PENDIENTE y PROBADA en libreta.py.
EN_PASILLO = 'en_pasillo'          # mirando los costados, cada uno con su promedio
MIDIENDO_LUGAR = 'midiendo_lugar'  # vio un costado abierto, decide que lugar es
AVISADO = 'avisado'                # ya aviso, espera a Decision (el timbre ya se toco)
MIRANDO_ALREDEDOR = 'mirando_alrededor'  # sin historia: mira si arranco en un lugar


class DetectorDeLugares:
    """Se acuerda de en que etapa esta el robot, para avisar una sola vez por lugar.

    Cada costado tiene su Promedio y su Confirmador. Con el mismo salto_cm:
    - si un costado sube de golpe respecto de su promedio, se abrio una salida;
    - si baja de golpe (bajon), aparecio una pared nueva: su promedio se borra y
      arranca de cero. Asi, despues de girar, el lado que miraba al pasillo de donde
      venia se arregla solo cuando aparece la pared.
    """

    def __init__(self, salto_cm, lecturas_necesarias, distancia_frente_cm,
                 ancho_pasillo_cm=40.0, fraccion_esquina=0.5, frente_esquina_max_cm=math.inf,
                 ancho_puerta_min_cm=0.0):
        self.salto_cm = salto_cm
        # Esquina: el frente llego a F0 * fraccion_esquina. Mas cerca de 1 = la
        # reconoce antes (el robot frena con mas distancia a la pared).
        self.fraccion_esquina = fraccion_esquina
        # Y nunca mas lejos que esto. Con la pared de adelante lejos (F0 ~80) adelante
        # sigue el pasillo: es una bifurcacion, y hay que darle tiempo a que el costado
        # se vuelva a cerrar (la puerta). Con F0 * fraccion (52) se rendia antes de
        # pasar la abertura y avisaba una curva: el mismo lugar salia curva o
        # bifurcacion segun la vuelta, y el robot doblaba contra la pared.
        self.frente_esquina_max_cm = frente_esquina_max_cm
        # Una puerta mas angosta que esto (F0 - F1) no existe: es un costado que parpadeo
        # (abierto y cerrado en 1 o 2 cm). Se ignora el cierre y sigue midiendo.
        self.ancho_puerta_min_cm = ancho_puerta_min_cm
        self.lecturas_necesarias = lecturas_necesarias
        self.distancia_frente_cm = distancia_frente_cm
        self.ancho_pasillo_cm = ancho_pasillo_cm  # solo para MIRANDO_ALREDEDOR
        self.reiniciar()

    def mirar_alrededor(self):
        """Se olvida de todo y pasa a MIRANDO_ALREDEDOR.

        Lo llama el nodo cuando no hay historia de los costados: al arrancar y al
        volver de manual. El robot puede estar parado en el medio de un lugar, y ahi
        el salto no sirve: no hay promedio contra el cual comparar. Despues de un giro
        automatico no hace falta (se usa reiniciar(), y lo arregla el bajon).
        """
        self.reiniciar()
        self.etapa = MIRANDO_ALREDEDOR
        n = self.lecturas_necesarias
        # Cada lado tiene dos cuentas: lecturas "abierto" seguidas y "cerrado" seguidas
        self.alrededor = {lado: (Confirmador(n), Confirmador(n))
                          for lado in (Lugar.IZQUIERDA, Lugar.ADELANTE, Lugar.DERECHA)}

    def reiniciar(self):
        """Vuelve a EN_PASILLO y se olvida de todo, como recien creado.

        Lo llama el nodo cuando el robot termino de salir del lugar (termino de
        girar o de pasar de largo), para buscar el siguiente.
        Tambien borra los promedios: despues de girar, los costados miran paredes
        nuevas. El lado que mira al pasillo de donde vino arranca su promedio con
        esa medida, y se arregla solo con el bajon cuando aparece la pared.
        """
        self.etapa = EN_PASILLO
        self.promedio_izquierda = Promedio()
        self.promedio_derecha = Promedio()
        self.confirmador_izquierda = Confirmador(self.lecturas_necesarias)
        self.confirmador_derecha = Confirmador(self.lecturas_necesarias)
        # Para el callejon: cuenta las lecturas con el frente muy cerca
        self.confirmador_frente = Confirmador(self.lecturas_necesarias)
        # Para la puerta: cuentan las lecturas "cerrado" de un costado que estaba abierto
        self.cierre_izquierda = Confirmador(self.lecturas_necesarias)
        self.cierre_derecha = Confirmador(self.lecturas_necesarias)
        self.puerta_confirmada = False
        self.frente_inicial_cm = None  # F0: el frente cuando se confirmo el costado abierto
        self.frente_final_cm = None    # F1: el frente cuando se confirmo la puerta
        # Donde estaba el robot (x, y en m, de las ruedas) cuando se abrio el costado, y
        # cuanto anduvo hasta que se cerro (la puerta, en cm). Ver _avance_cm.
        self.posicion_inicial = None
        self.avance_puerta_cm = None
        self.f0_previo = None   # ver _volver_a_buscar
        # Que costados quedaron abiertos en este lugar (se anotan al pasar a MIDIENDO_LUGAR)
        self.izquierda_abierta = False
        self.derecha_abierta = False

    def actualizar(self, izquierda_cm, derecha_cm, frente_cm, posicion=None):
        """Recibe las lecturas de los tres ultrasonidos y cambia de etapa si corresponde.

        posicion: (x, y) del robot en metros, de las ruedas (/odom), o None si no hay.
        Sirve para medir cuanto anduvo con el costado abierto (ver _avance_cm).
        Devuelve (tipo, salidas) la UNICA vez que avisa un lugar (como lo arma
        armar_lugar). El resto del tiempo devuelve None.
        """
        if self.etapa == MIRANDO_ALREDEDOR:
            return self._mirar_alrededor(izquierda_cm, derecha_cm, frente_cm)
        if self.etapa == MIDIENDO_LUGAR:
            return self._medir_lugar(izquierda_cm, derecha_cm, frente_cm, posicion)
        if self.etapa == EN_PASILLO:
            izquierda = self._mirar_costado(izquierda_cm, self.promedio_izquierda,
                                            self.confirmador_izquierda, frente_cm)
            derecha = self._mirar_costado(derecha_cm, self.promedio_derecha,
                                          self.confirmador_derecha, frente_cm)
            # F0 tiene que ser un numero de verdad: con None no se sabe, y con inf
            # F0 / 2 tambien seria infinito y creeria llegar a la esquina enseguida.
            # Si no lo es, sigue esperando aca con el costado ya confirmado.
            frente_sirve = frente_cm is not None and math.isfinite(frente_cm)
            if (izquierda or derecha) and frente_sirve:
                self.frente_inicial_cm = frente_cm
                if self.f0_previo is not None:
                    f0, donde = self.f0_previo
                    if donde is None or posicion is None or math.hypot(
                            posicion[0] - donde[0], posicion[1] - donde[1]) < 0.30:
                        self.frente_inicial_cm = max(f0, frente_cm)
                    self.f0_previo = None
                self.posicion_inicial = posicion
                self.izquierda_abierta = izquierda
                self.derecha_abierta = derecha
                self.etapa = MIDIENDO_LUGAR
                return None

            # Callejon: ningun costado abierto y el frente muy cerca, N lecturas
            # seguidas (una lectura mala no lo inventa). Si hay un cubo adelante, el
            # frente es su cilindro: igual avisa, y Decision, que esta acercandose
            # al cubo, no le hace caso.
            if not (izquierda or derecha):
                cerca = frente_muy_cerca(frente_cm, self.distancia_frente_cm)
                if self.confirmador_frente.agregar(cerca):
                    self.etapa = AVISADO
                    return armar_lugar(False, False, False)
        return None

    def _volver_a_buscar(self):
        """De MIDIENDO_LUGAR a EN_PASILLO: lo que midio no era un lugar. Los promedios
        de los costados se quedan (son las paredes del pasillo por el que va)."""
        # Si enseguida se vuelve a abrir un costado (a menos de 30 cm), sigue siendo el
        # mismo lugar: usa el F0 de antes (la curva 2 de Gazebo: parpadea y se reabre)
        self.f0_previo = (self.frente_inicial_cm, self.posicion_inicial)
        self.etapa = EN_PASILLO
        self.confirmador_izquierda = Confirmador(self.lecturas_necesarias)
        self.confirmador_derecha = Confirmador(self.lecturas_necesarias)
        self.confirmador_frente = Confirmador(self.lecturas_necesarias)
        self.cierre_izquierda = Confirmador(self.lecturas_necesarias)
        self.cierre_derecha = Confirmador(self.lecturas_necesarias)
        self.puerta_confirmada = False
        self.frente_inicial_cm = None
        self.posicion_inicial = None
        self.izquierda_abierta = False
        self.derecha_abierta = False

    def _avance_cm(self, posicion, frente_cm):
        """Cuanto anduvo el robot desde que se abrio el costado (cm), o None si no se sabe.

        Con las ruedas (/odom) si hay posicion al abrirse y ahora. Si no, como antes:
        F0 - frente. 10/12 12:15:57: al abrirse el costado el frente midio 57 cm (la
        pared real estaba a mas de 1,5 m); al cerrarse, 116: 57 - 116 = -59, "parpadeo",
        y descarto una puerta de verdad (fundio dos lugares). Con las ruedas: 60 cm.
        """
        if posicion is not None and self.posicion_inicial is not None:
            return 100.0 * math.hypot(posicion[0] - self.posicion_inicial[0],
                                      posicion[1] - self.posicion_inicial[1])
        if frente_cm is not None and math.isfinite(frente_cm):
            return self.frente_inicial_cm - frente_cm
        return None

    def _medir_lugar(self, izquierda_cm, derecha_cm, frente_cm, posicion=None):
        """MIDIENDO_LUGAR: sigue avanzando hasta saber que lugar es.

        Puerta: un costado que se habia abierto se vuelve a cerrar antes de la
        esquina. El pasillo sigue derecho: adelante abierto. Se anota F1.
        Esquina: el frente llega a F0 * fraccion_esquina (0.5 = F0 / 2). Adelante hay pared, y el robot quedo en
        el medio de la salida, listo para girar.
        Primero se mira la puerta: si el costado se cerro, ya no es una esquina.
        """
        # Si el otro costado se abre recien ahora, tambien cuenta: es una T.
        if not self.izquierda_abierta:
            self.izquierda_abierta = self._mirar_costado(
                izquierda_cm, self.promedio_izquierda, self.confirmador_izquierda, frente_cm)
        if not self.derecha_abierta:
            self.derecha_abierta = self._mirar_costado(
                derecha_cm, self.promedio_derecha, self.confirmador_derecha, frente_cm)

        # Puerta: confirmada con N lecturas "cerrado", igual que al abrirse, para que
        # una lectura mala no la invente.
        cerro_izquierda = self.izquierda_abierta and self._se_cerro(
            izquierda_cm, self.promedio_izquierda, self.cierre_izquierda)
        cerro_derecha = self.derecha_abierta and self._se_cerro(
            derecha_cm, self.promedio_derecha, self.cierre_derecha)
        if cerro_izquierda or cerro_derecha:
            self.puerta_confirmada = True

        avance = self._avance_cm(posicion, frente_cm) if self.puerta_confirmada else None
        if avance is not None and avance < self.ancho_puerta_min_cm:
            # Se cerro demasiado pronto: ese costado no era una puerta (un parpadeo, o el
            # cruce que deja visto al salir). Ese costado deja de contar como abierto (si
            # se vuelve a abrir, cuenta de nuevo, con el F0 de antes: la curva 2 de
            # Gazebo). Si no queda ningun costado abierto, no era un lugar: vuelve a
            # buscar. 10/12: antes solo se olvidaba del cierre y seguia midiendo; el
            # costado, ya cerrado, volvia a confirmar la puerta unos cm mas adelante, y
            # asi hasta que el avance pasaba el minimo: la falsa salia igual (30-35 cm).
            self.puerta_confirmada = False
            if cerro_izquierda:
                self.izquierda_abierta = False
                self.confirmador_izquierda = Confirmador(self.lecturas_necesarias)
            if cerro_derecha:
                self.derecha_abierta = False
                self.confirmador_derecha = Confirmador(self.lecturas_necesarias)
            self.cierre_izquierda = Confirmador(self.lecturas_necesarias)
            self.cierre_derecha = Confirmador(self.lecturas_necesarias)
            if not (self.izquierda_abierta or self.derecha_abierta):
                self._volver_a_buscar()
                return None

        if self.puerta_confirmada:
            # F1 tiene que ser un numero, como F0: sin dato o sin eco, espera aca.
            if frente_cm is not None and math.isfinite(frente_cm):
                self.frente_final_cm = frente_cm
                self.avance_puerta_cm = avance
                self.etapa = AVISADO
                return armar_lugar(self.izquierda_abierta, True, self.derecha_abierta)
            return None

        # Esquina: el frente llego a F0 * fraccion_esquina. Sin dato (None) espera, y sin
        # eco (inf) nunca es menor: adelante esta libre, no es una esquina.
        esquina_cm = min(self.frente_inicial_cm * self.fraccion_esquina, self.frente_esquina_max_cm)
        if frente_cm is not None and frente_cm <= esquina_cm:
            self.etapa = AVISADO
            return armar_lugar(self.izquierda_abierta, False, self.derecha_abierta)
        return None

    def _mirar_alrededor(self, izquierda_cm, derecha_cm, frente_cm):
        """MIRANDO_ALREDEDOR: sin promedio, compara cada lado contra el ancho del pasillo.

        Si los dos costados estan cerrados: con el frente tambien cerrado (menos que
        ancho_pasillo_cm) es un callejon y avisa; con el frente abierto arranco en un
        pasillo y pasa a EN_PASILLO. Si alguno esta abierto, arranco en un lugar:
        espera a saber tambien el frente, avisa una vez y pasa a AVISADO.
        Mientras algun lado no este confirmado (N lecturas seguidas), sigue mirando.
        """
        izquierda = self._lado_alrededor(izquierda_cm, *self.alrededor[Lugar.IZQUIERDA])
        derecha = self._lado_alrededor(derecha_cm, *self.alrededor[Lugar.DERECHA])
        adelante = self._lado_alrededor(frente_cm, *self.alrededor[Lugar.ADELANTE])
        if izquierda is None or derecha is None:
            return None                         # todavia no se sabe
        if not (izquierda or derecha):
            if adelante is None:
                return None                     # falta saber el frente
            if adelante is False:
                # Costados y frente cerrados: callejon. 08/12: el mover frena a ~20 cm
                # del frente (parar_avance_cm) y pide mirar; antes de esto pasaba a
                # EN_PASILLO, que avisa el callejon recien a distancia_frente_cm (15):
                # con el robot quieto a 17 no llegaba nunca y quedaba esperando.
                self.etapa = AVISADO
                return armar_lugar(False, False, False)
            self.etapa = EN_PASILLO             # arranco en un pasillo
            return None
        if adelante is None:
            return None                         # hay salida al costado: falta el frente
        self.etapa = AVISADO
        return armar_lugar(izquierda, adelante, derecha)

    def _lado_alrededor(self, medida_cm, abierto, cerrado):
        """True/False si este lado quedo confirmado abierto/cerrado; None si no se sabe.

        Abierto = mide el ancho del pasillo o mas (inf, sin eco, tambien cuenta).
        Sin dato (None) deja las dos cuentas igual.
        """
        if medida_cm is None:
            return None
        es_abierto = medida_cm >= self.ancho_pasillo_cm
        if abierto.agregar(es_abierto):
            return True
        if cerrado.agregar(not es_abierto):
            return False
        return None

    def _se_cerro(self, medida_cm, promedio, cierre):
        """True si un costado abierto quedo confirmado como cerrado otra vez (volvio la pared).

        Compara con el promedio del pasillo, que no cambio mientras estaba abierto
        (solo se suma cuando esta cerrado). Sin dato deja la cuenta igual.
        """
        abierto = None if medida_cm is None else costado_abierto(
            medida_cm, promedio.valor(), self.salto_cm)
        cerrado = None if abierto is None else not abierto
        return cierre.agregar(cerrado)

    def _mirar_costado(self, medida_cm, promedio, confirmador, frente_cm):
        """True si este costado quedo confirmado como abierto."""
        valor = promedio.valor()
        if medida_cm is None:
            abierto = None                      # sin dato: no se sabe
        elif valor is None:
            promedio.agregar(medida_cm)         # primera pared de este lado
            abierto = None                      # sin promedio todavia: no se sabe
        elif valor - medida_cm >= self.salto_cm:
            promedio.reiniciar()                # bajon: aparecio una pared nueva
            promedio.agregar(medida_cm)
            abierto = False
        else:
            abierto = costado_abierto(medida_cm, valor, self.salto_cm)
            if abierto is False:
                promedio.agregar(medida_cm)     # solo se suma cuando esta cerrado
        confirmado = confirmador.agregar(abierto)
        if abierto is True and frente_muy_cerca(frente_cm, self.distancia_frente_cm):
            confirmado = True                   # frente cerca: no espera las N lecturas
        return confirmado
