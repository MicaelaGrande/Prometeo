# Decision avisa donde ve la parte de la bandeja de deposito que corresponde al
# cubo que lleva (topic /decision/bandeja). Navegacion lo usa para acomodar el
# robot frente a esa parte, y despues los operadores sueltan el cubo con la garra.
#
# Hay una sola bandeja, en el punto de partida, pintada de 3 colores. Vista de
# frente: azul a la izquierda, verde en el medio y rojo a la derecha.
#
# Se publica mientras Decision vuelve con un cubo y mientras espera que lo suelten,
# en cada imagen en que la camara ve esa parte (repetida en varias imagenes).

# En que parte de la bandeja esta ese color (fijo para cada color)
string IZQUIERDA="izquierda"   # azul
string MEDIO="medio"           # verde
string DERECHA="derecha"       # rojo

std_msgs/Header header   # stamp y frame de x, y (los de /vision/detections)
string color             # red, green o blue: el del cubo que lleva
string lado              # IZQUIERDA, MEDIO o DERECHA
float64 x                # donde se ve esa parte: metros hacia adelante del robot...
float64 y                # ...y hacia la izquierda (negativo = a la derecha)
float32 confianza        # 0 a 1, la de la camara
