# Giroscopio: conducción relativa a la cancha

Dos programas con el sensor inercial: el joystick mueve el robot hacia el frente de la cancha sin importar hacia dónde mire, y el robot lleva su posición (X, Y en cm) y su ángulo desde donde terminó de calibrar.

| Carpeta | Robot | Sensor inercial |
|---|---|---|
| `mecanum-brazo/` | Mecanum con brazo de 4 motores | Se busca solo en cualquier puerto |
| `holonomico-x/` | Holonómico en X | Puerto 10 |

Al encender, el robot no se mueve unos 2 s mientras el sensor calibra (el control dice `CALIBRANDO NO MOVER` y vibra al terminar).

## mecanum-brazo

| Puerto | Motor |
|---|---|
| 19, 12, 9, 2 | Ruedas DI, DD, TI, TD |
| 10 | Brazo, primera mitad |
| 11 | Brazo, segunda mitad |
| 13 | Garra: abrir y cerrar |
| 14 | Garra: rotar |

| Control | Acción |
|---|---|
| Joystick izquierdo | Moverse relativo a la cancha |
| Joystick derecho | Girar derrapando |
| R1 / L1 | De lado, relativo al robot |
| Cruceta arriba / abajo | Primera mitad del brazo |
| Cruceta derecha / izquierda | Segunda mitad del brazo |
| R2 / L2 | Cerrar / abrir garra |
| A / Y | Rotar garra derecha / izquierda |
| X | Nuevo origen (0, 0) y nuevo frente de la cancha |
| B | Cancha o robot |

## holonomico-x

| Control | Acción |
|---|---|
| Joystick izquierdo | Moverse relativo a la cancha |
| Joystick derecho | Girar |
| R1, R2 / L1, L2 | De lado, relativo al robot |
| X / Y | Modo empuje / modo drift |
| Cruceta arriba / abajo, derecha / izquierda | Motores 6 y 7 |
| A | Nuevo origen (0, 0) y nuevo frente de la cancha |
| B | Cancha o robot |

## Pruebas en la PC

```
g++ -std=c++17 giroscopio/mecanum-brazo/prueba-campo.cpp -o /tmp/p && /tmp/p
g++ -std=c++17 giroscopio/holonomico-x/prueba-campo.cpp -o /tmp/p && /tmp/p
```

## Por medir en el robot

- `diametro_rueda_cm`: diámetro real de las ruedas.
- `escala_giro`: girar el robot a mano 10 vueltas exactas y poner 3600 / lo que marque la pantalla.
