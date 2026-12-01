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
