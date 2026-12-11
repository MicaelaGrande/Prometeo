# Tabla de agarres

Generada con `python3 tabla_agarres.py --md TABLA_AGARRES.md`. No editar a mano: volver a correr el script cuando lleguen grabaciones nuevas.

El resultado es **deducido** (la grabación todavía no guarda Listo / No pude). Ángulos `[base, hombro, codo, pinza]` en grados; cubo en `base_footprint` (x adelante, y izquierda, z arriba).

| Archivo | Pedidos | Acción | Color | Hora | Frente (cm) | Cubo x / y / z (m) | Conf. | Ángulo al cubo | Base | Hombro | Codo | Pinza | Resultado |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 140916 | 1,2,3 | agarrar | blue | 14:11:04 | 17 | 0.243 / +0.013 / 0.097 | 0.86 | +3° | 100 | 102 | 44 | 40 | falló (reintentó) |
| 140916 | 1,2,3 | agarrar | blue | 14:12:17 | 17 | 0.170 / +0.003 / 0.124 | 0.82 | +1° | 100 | 86 | 52 | 40 | falló (reintentó) |
| 140916 | 1,2,3 | agarrar | blue | 14:12:26 | 17 | 0.170 / +0.003 / 0.124 | 0.82 | +1° | 100 | 86 | 52 | 40 | bueno (después pidió soltar) |
| 140916 | 4,5 | soltar | blue | 14:14:18 | 7 |  |  |  | 132 | 114 | 16 | 90 | abrió abajo |
| 140916 | 6 | agarrar | red | 14:17:33 | 12 | sin dato confiable |  |  |  |  |  |  | no cerró la pinza |
| 152453 | 1,2,3 | agarrar | red | 15:28:42 | 6 | 0.137 / -0.049 / 0.113 | 0.94 | -20° | 72 | 82 | 52 | 40 | falló (probable: pasó a otro color) |
| 152453 | 4 | agarrar | green | 15:30:19 | 4 | sin dato confiable |  |  |  |  |  |  | sin movimientos |
| 153117 | 5,6 | agarrar | green | 15:31:21 | 27 | sin dato confiable |  |  |  |  |  |  | sin movimientos |
| 171601 | 1 | agarrar | red | 17:21:12 | 21 | sin dato confiable |  |  |  |  |  |  | no cerró la pinza |
| 171601 | 2,3 | agarrar | red | 17:22:52 | 5 | 0.214 / +0.009 / 0.109 | 0.92 | +2° | 100 | 119 | 30 | 45 | desconocido |
| 184230 | 1,2,3 | agarrar | red | 18:44:29 | 6 | sin dato confiable |  |  | 115 | 90 | 45 | 45 | falló (reintentó) |
| 184230 | 1,2,3 | agarrar | red | 18:45:39 | 6 | sin dato confiable |  |  | 120 | 85 | 50 | 45 | bueno (después pidió soltar) |
| 184230 | 4 | soltar | red | 18:47:01 | 162 |  |  |  |  |  |  |  | sin abrir abajo |
| 191902 | 1 | agarrar | red | 19:20:48 | 400 | sin dato confiable |  |  |  |  |  |  | sin movimientos |
| 212427 | 1,2,3 | agarrar | red | 21:26:56 | 5 | 0.152 / +0.090 / 0.110 | 0.92 | +31° | 125 | 85 | 50 | 45 | bueno (después pidió soltar) |
| 212427 | 4,5 | soltar | red | 21:28:45 | 71 |  |  |  |  |  |  |  | sin abrir abajo |

Agarres buenos: 3 de 8 cierres de la pinza.
Promedio de los buenos: base 115, hombro 85, codo 51.

Base contra ángulo al cubo (solo cierres con dato confiable):

- 140916 14:11:04: ángulo +3°, base − 100 = +0 → falló (reintentó)
- 140916 14:12:17: ángulo +1°, base − 100 = +0 → falló (reintentó)
- 140916 14:12:26: ángulo +1°, base − 100 = +0 → bueno (después pidió soltar)
- 152453 15:28:42: ángulo -20°, base − 100 = -28 → falló (probable: pasó a otro color)
- 171601 17:22:52: ángulo +2°, base − 100 = +0 → desconocido
- 212427 21:26:56: ángulo +31°, base − 100 = +25 → bueno (después pidió soltar)
