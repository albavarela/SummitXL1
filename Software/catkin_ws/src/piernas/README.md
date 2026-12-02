# Seguimiento de personas

`roslaunch piernas follow.launch` utiliza el detector 2D. El seguimiento
requiere una transformacion TF valida entre `robot_odom` y `robot_base_link`.
Los frames se pueden cambiar con `tracking_frame:=...` y `base_frame:=...`.

El adaptador recibe las personas detectadas por `leg_detector` en
`/people_tracker_measurements`. Solo se usan detecciones que alcanzan el
umbral de fiabilidad del adaptador para adquirir un objetivo nuevo (0,05 en
los launches de seguimiento y diagnostico), y se descartan mediciones con
fiabilidad superior a 0,5. Una vez bloqueado, conserva el objetivo con
fiabilidad >= -0,1 en `follow.launch` y >= 0,0 en `perception_debug.launch`.
El detector puede confundir objetos o
piernas de personas diferentes con una persona. Ambos launches descartan
clusters con centro a mas de 6 m del origen del laser. Esto no filtra el topic
`/scan`. Se puede cambiar con `max_detect_distance:=...` al ejecutar el launch.

El adaptador adquiere objetivos nuevos a una distancia de hasta 3 m, sin minimo,
y dentro de ±25 grados delante del robot (`robot_base_link`). Requiere que la
deteccion este presente durante 1 s. Una vez bloqueado, conserva el objetivo a
cualquier angulo mientras siga dentro de 6 m y visible para el sensor; el
alcance del detector tambien esta configurado a 6 m. Si queda detras, el robot
gira sin avanzar hasta orientarse hacia delante. `/datos_piernas_2d`
publica tambien `person_id` (el `object_id` del detector, o `name` si falta)
y `reliability` de la medicion seleccionada. El ID del detector puede cambiar
si este vuelve a emparejar las piernas; `reliability` no es una probabilidad.

Durante el seguimiento, el avance lineal se desactiva al superar el angulo
configurado por `forward_angle_enter` (30 grados por defecto) y se permite de
nuevo al entrar en `forward_angle_exit` (20 grados). El robot conserva el
objetivo y corrige el giro mientras no avanza.

`follow.launch` limita el avance a 0,20 m/s y el giro a 0,6 rad/s. Al perder la
deteccion, conserva la ultima posicion durante las primeras siete detecciones
consecutivas sin persona confiable; con la octava pasa a `SEARCHING`. Con
`search_on_loss:=true` (por defecto), espera 5 s parado antes de girar en el
sitio para buscarla. Estos valores se pueden cambiar con `max_linear_speed`,
`max_yaw`, `search_on_loss` y `search_delay`.

Cuando la persona esta a 1 m o menos, el robot gira para orientarse hacia ella.
Si una nueva deteccion confirma que se acerca (reduccion de distancia superior
a 2 cm entre detecciones, dentro de 1 s) y esta delante, retrocede con control
proporcional: cuanto mas cerca esta (por debajo de 1 m), mas rapido retrocede,
hasta el limite de `max_linear_speed` (0,20 m/s por defecto). Si no se acerca,
mantiene velocidad lineal cero. La correccion angular empieza a partir de 10
grados y termina al volver a 5 grados, limitada por `max_yaw`.

Despejar la zona y tener disponible la parada de emergencia antes de ejecutar
el launch. Este nodo no implementa evitacion de obstaculos. Al salir de cada
estado se publica una orden de velocidad cero.

El emparejamiento permite conservar una segunda pierna hasta 3 segundos
mediante `max_second_leg_age`; puede modificarse al lanzar el nodo.

## Diagnostico del sensor

Para comprobar la salida del detector y del adaptador sin arrancar la maquina
de estados ni enviar comandos de movimiento:

```bash
roslaunch piernas perception_debug.launch
```

RViz muestra el LiDAR en amarillo, las detecciones individuales de piernas en
naranja, las personas emparejadas por `leg_detector` en azul y la salida
`/datos_piernas_2d` del adaptador en rojo. La terminal imprime cada segundo
las IDs, fiabilidades, posiciones y frames de los topics
`/leg_tracker_measurements`, `/people_tracker_measurements` y
`/datos_piernas_2d`. Los markers temporales desaparecen si dejan de llegar
mensajes.

Este launch no inicia `state_machine.py`; no controla el robot. No lo ejecutes
a la vez que `follow.launch`, porque ambos iniciarían otra instancia del
detector y del adaptador.

## Validacion de piernas con profundidad RGB-D

`leg_vision_debug.launch` ejecuta `leg_detector` y un validador de solo
diagnostico. Para cada candidato de piernas, busca retornos RGB-D en la misma
zona horizontal, dentro de una banda baja sobre el suelo, y compara la
distancia con la del LiDAR 2D:

```bash
roslaunch piernas leg_vision_debug.launch
```

El estado por candidato se publica en
`/leg_vision_validator/diagnostics` como `diagnostic_msgs/DiagnosticArray` y
se imprime por consola. `corroborada` exige puntos suficientes, diferencia de
distancia dentro de `distance_tolerance` (0.40 m por defecto). Solo se
consideran puntos entre `min_leg_height` (0.03 m) y `max_leg_height` (0.75 m)
por encima de `ground_height` (0.0 m por defecto en
`robot_base_footprint`). Se exigen al menos tres puntos muestreados por nube
(`min_match_points`), con `point_stride` 4 por defecto. Ademas, publica
`corroborada` solo cuando hay coincidencia en al menos dos de las ultimas tres
comprobaciones (`confirmation_min_hits` / `confirmation_window`). Cada
comprobacion usa un mensaje LiDAR nuevo y una nube RGB-D nueva; no cuenta varias
nubes de camara contra la misma medicion LiDAR. Asocia candidatos entre
comprobaciones por proximidad espacial (`temporal_match_radius`).
`confirmando` indica evidencia actual pero insuficientes comprobaciones.
`sin_dato` significa que hay menos puntos que el minimo configurado;
`distancia_no_coincide` indica que la profundidad de esa zona esta a otra
distancia. Esto corrobora profundidad en la zona de piernas, no identifica
semantica ni altura completa de una persona.

RViz muestra la nube de profundidad, el LiDAR, la region de asociacion y los
puntos RGB-D que entraron en ella. Verde significa corroborada, naranja
confirmando, rojo discrepancia de distancia y gris falta de datos. El topic de
markers es `/leg_vision_validator/markers`; se puede desactivar RViz con
`start_rviz:=false`.

El validador no cambia las detecciones, no inicia la maquina de estados y no
publica en `/cmd_vel`. Usa la TF mas reciente, por lo que la prueba debe
hacerse con el robot parado. Para evitar otra instancia del detector, no lo
ejecutes a la vez que `follow.launch` o `perception_debug.launch`.
`association_radius` (0.30 m), `point_stride` (4), `min_match_points` (3) y
los limites de la banda de piernas se pueden ajustar al lanzar el nodo. Los
umbrales son valores iniciales que deben verificarse con la persona y la
Astra en el robot.
