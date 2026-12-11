# Robot 3: tanque con brazo

Tanque de 6 ruedas omni de 3" (14.5" × 13.5"): 4 motores de tren, 2 por lado, y las 2 ruedas de en medio sin
motor. Brazo de 4 barras en la torre y garra de pinza. Es el mismo robot del simulador web (Override, robot
"Tanque 6 ruedas · brazo") y se maneja igual: `include/manejo.h` tiene las mismas fórmulas que la web.

## Controles

| Control | Acción |
|---|---|
| Palanca izquierda | Adelante/atrás; hacia un lado, dobla |
| Palanca derecha | Girar en su sitio |
| L1 / R1 | Subir / bajar el brazo (suelto, se queda fijo) |
| A | Abrir o cerrar la garra |

Los dos lados del tren van en control de velocidad (rpm) y suben o bajan con la misma rampa que la web:
de 0 a fondo en 0.24 s. Lados iguales avanza, distintos dobla, opuestos gira en su sitio.

## Antes de usarlo

1. **Puertos** en `include/configuracion.h`: tren 1, 2 (izquierda) y 10, 9 (derecha), brazo 8, garra 5. La
   pantalla del Brain muestra cada motor y `SIN CONEXION` si no está en ese puerto.
2. **Sentidos:** con la palanca adelante las 4 ruedas deben avanzar; L1 debe subir el brazo; al cerrar, la
   garra debe juntar las mordazas. Si no, cambia el `invertir_...` correspondiente.
3. **Encender con el brazo abajo y la garra abierta:** esas posiciones son el cero.
4. **Engranes del brazo** (`vueltas_motor_por_vuelta_brazo`, ahora 7): el brazo se frena solo entre abajo y
   69.5° más arriba, igual que la web. Si se frena antes o se pasa, ajusta esa relación. La pantalla del Brain
   muestra los grados del brazo.
5. **Sensores de distancia** (puertos 13 frente y 14 lado, sin confirmar, en `include/configuracion.h`): el control
   muestra uno debajo del otro `Frente: 123.4 cm` y `Lado: 45.6 cm` (`nada` = no ve objeto o está a más de 2 m,
   `SIN CONEX` = no hay sensor en ese puerto). La pantalla del Brain muestra lo mismo en la última línea. Al
   instalarlos, mide su posición, ángulo y altura respecto al centro del robot y ponlos en `include/navegador.h`
   (`sensor_frente`, `sensor_lado`).

## Pruebas en la PC

```
g++ -std=c++11 -Iinclude pruebas/prueba_manejo.cpp -o /tmp/m && /tmp/m
```

## Autónomo por coordenadas

La ruta incluida viene de `override-ruta-tatamis-2026-12-09T21-17-02.json`.
La cancha interior mide **373.38 × 373.38 cm** (147 × 147 pulgadas), con 6 tatamis
de 24.5 pulgadas por lado. La grabación arranca en (186.69, 18.82) cm, rumbo 90°,
desde la pared del público. El frente apunta hacia el centro y la espalda queda
aproximadamente a 4 mm de la pared.

1. En el simulador Override elige **Tanque 6 ruedas · brazo**, graba la ruta y guarda el JSON.
2. Conviértela en coordenadas y compila:
   ```
   python3 herramientas/traducir_a_cancha.py ~/Descargas/override-ruta-....json include/ruta_cancha.h
   ```
3. **Antes de jugar, elige la pared de inicio** con la cruceta ← → o tocando la pantalla del Brain. Funciona aunque
   el robot esté deshabilitado. El control muestra `Inicio: ...`.
4. **Coloca el robot al centro de esa pared, con la espalda a unos 4 mm de ella y mirando al centro.**
   El Inertial V5 está configurado en el **Smart Port 12**. Al encender, deja el robot quieto durante
   la calibración. La ruta y la prueba de 1 m requieren un IMU conectado y calibrado.
5. **Probar sin campo:** con las palancas al centro, mantén **B** 1 s. Mover una palanca lo cancela.

### Cómo funciona

- **Ruta:** el traductor parte la grabación en tramos: adelante o atrás por puntos (x, y en cm, con la velocidad
  grabada), giros en su sitio a un ángulo de la cancha, y pausas. Cada tramo lleva también el brazo y la garra.
  La ruta por puntos pasa a menos de 1 cm de lo grabado.
- **Cualquier pared:** la ruta se gira 90°, 180° o 270° alrededor del centro de la cancha y toma la orientación
  física de arranque como referencia.
- **Posición:** los encoders estiman el avance. El IMU mide el giro continuo con `rotation()`. Se invierte
  el signo de VEX para usar ángulos positivos antihorarios como en la cancha. Si el sensor se desconecta,
  el tren se detiene.
- **Seguir la ruta:** el robot apunta a un punto unos 14 cm más adelante. El IMU corrige la velocidad
  de giro en curvas tanto hacia delante como en reversa. El patinaje puede afectar la distancia estimada.
- **Velocidad:** el tope es 45 cm/s. Frena en curvas cerradas y al acercarse al final de cada tramo.
- **Atascos:** si pide avanzar y las ruedas no giran durante 0.3 s, está atascado. Entonces retrocede (12, 24 y
  36 cm), esquiva girando 15°, 30° o 45° alternando el lado, y vuelve a la ruta por el punto más cercano. Si se
  atasca otra vez, repite con más retroceso, hasta 3 veces. Si no puede, deja ese tramo y sigue con el
  siguiente: como todo es por coordenadas, se reubica solo.

### Diseño

`include/navegador.h` no usa VEX: habla con el robot por una interfaz `plataforma` (inversión de dependencias).
`src/autonomo.cpp` la implementa con los motores y el inercial, y `pruebas/prueba_navegacion.cpp` con un
tanque simulado. Así las pruebas corren el mismo código que el Brain.

Cada tramo es una orden y la recuperación vuelve a la ruta desde el punto posterior al obstáculo.

### Pruebas en la PC (ejecutadas)

```
g++ -std=c++11 -O1 -Iinclude pruebas/prueba_navegacion.cpp -o /tmp/n && /tmp/n
```

El tanque simulado tiene motores con 50 ms de retraso y ruedas que patinan 30 % al girar.

| Caso | Resultado |
|---|---|
| Las 4 paredes | Desvío y error final menores de 4 cm en el tanque simulado |
| Obstáculo fijo | Rodea el obstáculo y vuelve a la ruta |
| IMU ausente, lectura inválida o desconexión | Cancela y frena el tren |

### Calibrar

1. **Distancia:** con las palancas al centro, mantén **Y** 1 s. El robot avanza 1 m según los encoders. Mide con
   cinta lo real y ajusta `vueltas_motor_por_vuelta_rueda` en `include/configuracion.h`.
2. **Velocidad:** si es demasiado explosivo, baja `velocidad_maxima_cm_s` o `velocidad_ruta`.
3. **Ajustes finos:** persecución, aceleraciones y recuperación están en `ajustes` de `include/navegador.h`.
