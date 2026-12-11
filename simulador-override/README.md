# Simulador VEX Override

Página web 3D de la cancha oficial para grabar recorridos y convertirlos en autónomos. Es la misma que se publica
en vexoverride.campusconnet.com.mx.

- `Simulador-3D.html`: el simulador. Tiene el robot X-drive con DR4B y el **robot tanque de 6 ruedas con brazo**
  (Robot 3), que se elige en **Controles → Robot**. La velocidad del robot se escribe en m/s y se guarda en el JSON
  de cada grabación.
- `modelos-robot-tanque/robot_tanque.py`: modela el tanque en Blender con sus medidas reales (14.5" × 13.5", ruedas
  de 3", torre a 15.5", garra hasta 18.5"). Genera `robot-tanque.glb`.
- `modelos-robot-tanque/integrar_en_web.py`: mete el modelo y los cambios en la web. Siempre parte del original
  guardado en `respaldo/`, así se puede volver a correr:

  ```
  blender -b --python modelos-robot-tanque/robot_tanque.py -- $PWD/modelos-robot-tanque/robot-tanque.glb
  python3 modelos-robot-tanque/integrar_en_web.py
  ```

Las grabaciones del tanque se convierten en el autónomo de `robot3-tanque/` con
`herramientas/traducir_a_cancha.py`.
