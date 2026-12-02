#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import math
import rospy          
import smach        
import threading   
from movimiento import Movimiento
from piernas.msg import Alba  # Mensaje que contiene la información de la persona detectada por Alba
from geometry_msgs.msg import Twist   # Mensaje para enviar velocidades (lineal y angular) a los motores

# Edad maxima de una deteccion antes de considerarla obsoleta
T_OBSOLETO = 1   # segundos
# Limite que separa el estado de parada del estado de seguimiento
D_STOP = 1.0       # metros
# Sentido de giro al buscar: 1 = izquierda, -1 = derecha
SENTIDO_BUSQUEDA = 1

# La distancia deseada queda por debajo de D_STOP para frenar antes de acercarse demasiado
mv = None

    
class AlbaData(object):
    """
    Contenedor sincronizado para la deteccion 2D mas reciente
    """
    MAX_CONSECUTIVE_MISSES = 8

    def __init__(self):
        # Guarda el ultimo mensaje, su instante y la ultima deteccion valida
        self.msg_2d = None
        self.t_2d = None
        self.last_detected_msg = None
        self.last_detected_distance = None
        self.last_detected_time = None
        self.update_sequence = 0
        self.persona_acercandose = False
        # Cuenta mensajes consecutivos sin persona antes de perder el objetivo
        self.consecutive_misses = 0
        self._lock = threading.Lock()

    def update_2d(self, msg):
        # Actualiza el mensaje y su hora juntos para que la lectura sea coherente
        with self._lock:
            now = rospy.get_time()
            self.msg_2d = msg
            self.t_2d = now
            self.update_sequence += 1
            if msg.persona_detectada:
                distance = math.hypot(msg.x, msg.y)
                elapsed = (now - self.last_detected_time
                           if self.last_detected_time is not None else None)
                # Solo compara distancias si las dos detecciones son recientes
                recent = (elapsed is not None and
                          0.0 < elapsed <= T_OBSOLETO)
                # Detecta acercamiento frontal para decidir si hace falta retroceder
                self.persona_acercandose = bool(
                    distance <= D_STOP and
                    self.last_detected_distance is not None and
                    recent and
                    self.last_detected_distance - distance >= 0.02)
                if (self.last_detected_distance is None or not recent or
                        abs(distance - self.last_detected_distance) > 0.02):
                    self.last_detected_distance = distance
                self.last_detected_time = now
                self.last_detected_msg = msg
                self.consecutive_misses = 0
            else:
                self.persona_acercandose = False
                self.consecutive_misses += 1

    def lectura_vigente(self):
        with self._lock:
            # Ignora detecciones antiguas y mensajes que indican que no hay persona
            if (self.msg_2d is not None and
                    (rospy.get_time() - self.t_2d) <= T_OBSOLETO and
                    self.msg_2d.persona_detectada):
                return self.msg_2d
            return None

    def lectura_persona(self):
        return self.lectura_vigente()

    def lectura_seguimiento(self):
        return self.lectura_seguimiento_estado()[0]

    def lectura_seguimiento_estado(self):
        with self._lock:
            # Distingue entre dato actual, perdida tolerada y objetivo definitivamente perdido
            if (self.msg_2d is None or
                    (rospy.get_time() - self.t_2d) > T_OBSOLETO):
                return None, self.update_sequence, False, False
            if self.msg_2d.persona_detectada:
                return (self.msg_2d, self.update_sequence, True,
                        self.persona_acercandose)
            if self.consecutive_misses >= self.MAX_CONSECUTIVE_MISSES:
                return None, self.update_sequence, False, False
            return self.last_detected_msg, self.update_sequence, False, False

    def distancia_persona(self):
        msg = self.lectura_persona()
        if msg is None:
            return None
        return math.hypot(msg.x, msg.y)

    @property
    def persona_detectada(self):
        return self.lectura_persona() is not None

    @property
    def angulo(self):
        msg = self.lectura_persona()
        return None if msg is None else msg.angulo

class StopOnExitState(smach.State):
    def __init__(self, outcomes, pub):
        smach.State.__init__(self, outcomes=outcomes)
        self.pub = pub

    def execute(self, userdata):
        try:
            return self.execute_state(userdata)
        finally:
            # Detiene el robot en cualquier salida, incluso ante una excepcion
            self.pub.publish(Twist())


class Stop(StopOnExitState):

    """

    Estado en el que el robot permanece parado con una persona cerca.

    Mientras la persona esté a `D_STOP` metros o menos, gira para mantenerla
    centrada y retrocede si detecta que se acerca de frente. Sale del estado si
    la persona se aleja, si deja de detectarse o si se solicita la interrupción.

    Outcomes:
        
        persona_perdida: Alba no detecta persona (o sus datos están obsoletos).
        persona_lejos: La persona está a más de `D_STOP` metros del robot.
        preempted: Se solicitó la interrupción o se apagó el nodo.
    
    """

    def __init__(self, pub, data):

        """
        Inicializa el estado y guarda las referencias compartidas.

        Args:

            pub (rospy.Publisher): Publicador del topic `/cmd_vel` (mensajes Twist).
            data (AlbaData): Objeto compartido con los datos más recientes de alba.

        """
                
        StopOnExitState.__init__(
            self, ['persona_perdida', 'persona_lejos', 'preempted'], pub)

        self.data = data

    def execute_state(self, userdata):

        """
        Mantiene el robot parado mientras la persona esté cerca.

        Args:

            userdata: No se utiliza; los datos de alba llegan por `self.data`.

        Returns:

            str: Outcome del estado: 'persona_perdida', 'persona_lejos' o 'preempted'.

        """

        rospy.loginfo('STOP')

        # Twist empieza parado y se actualiza mientras la persona siga cerca
        move = Twist()
        rate = rospy.Rate(10)
  
        # Mantiene el estado hasta perder el objetivo, alejarse o recibir una interrupcion
        while not rospy.is_shutdown():

            # Lee una sola deteccion para que posicion y angulo correspondan al mismo mensaje
            msg, _, deteccion_actual, acercandose = (
                self.data.lectura_seguimiento_estado())

            # Atiende la interrupcion solicitada por SMACH
            if self.preempt_requested():
            
                self.service_preempt()
                return 'preempted'

            # Si no hay mensaje vigente, se da por perdida la persona
            if msg is None:

                rospy.loginfo("No se detecta persona")

                # Cambiamos de estado
                return 'persona_perdida'

            distancia = math.hypot(msg.x, msg.y)

            # Si supera D_STOP cambia a seguimiento
            if distancia > D_STOP:
                
                rospy.loginfo("Persona lejos")

                # Cambiamos de estado
                return 'persona_lejos'

            # Dentro de D_STOP el robot gira para orientarse y no avanza
            else:

                rospy.loginfo_throttle(2.0, 'Persona cerca')

                # Retrocede suavemente solo ante un acercamiento frontal confirmado
                retroceder = (
                    deteccion_actual and acercandose and
                    abs(msg.angulo) <= mv.forward_angle_exit)
                velocidad_lineal, velocidad_angular = mv.align(
                    msg.angulo,
                    linear_velocity=(mv.retreat(distancia, D_STOP)
                                     if retroceder else 0.0))
                move.linear.x = velocidad_lineal
                move.angular.z = velocidad_angular

                # Publica el giro o retroceso calculado para este ciclo
                self.pub.publish(move)

            # Mantiene la frecuencia de control sin saturar el topic
            rate.sleep()

        return 'preempted'
    
class Search(StopOnExitState):

    """
    Estado en el que el robot busca a una persona.

    Publica en cada ciclo la velocidad que devuelve `mv.search()` hasta que
    alba detecta a alguien. Según la distancia, pasa a seguir o a parar.

    Outcomes:
    
        persona_lejos: Persona detectada a más de `D_STOP` metros (ir a FOLLOWING).
        persona_cerca: Persona detectada a `D_STOP` metros o menos (ir a STOP).
        preempted: Se solicitó la interrupción o se apagó el nodo.
    
    """
    def __init__(self, pub, data, search_delay=5.0):

        """
        Inicializa el estado y guarda las referencias compartidas.

        Args:

            pub (rospy.Publisher): Publicador del topic `/cmd_vel` (mensajes Twist).
            data (AlbaData): Objeto compartido con los datos más recientes de alba.

        """
                
        StopOnExitState.__init__(
            self, ['preempted', 'persona_lejos', 'persona_cerca'], pub)
        if search_delay < 0.0:
            raise ValueError('search_delay must not be negative')
        self.search_delay = search_delay
        self.data = data
    
    def execute_state(self, userdata):

        """
        Busca a la persona hasta que alba la detecte.

        Args:

            userdata: No se utiliza; los datos de alba llegan por `self.data`.

        Returns:

            str: Outcome del estado: 'persona_lejos', 'persona_cerca' o 'preempted'.

        """

        rospy.loginfo('SEARCHING')

        move = Twist()
        rate = rospy.Rate(10)
        loss_started = None
  
        # Busca hasta detectar una persona o recibir una interrupcion
        while not rospy.is_shutdown():

            # Consulta la ultima distancia valida publicada por el adaptador
            distancia = self.data.distancia_persona()

            # Atiende la interrupcion solicitada por SMACH
            if self.preempt_requested():
            
                self.service_preempt()
                return 'preempted'

            # Espera antes de girar para evitar reaccionar a una perdida breve
            if distancia is None:
                now = rospy.get_time()
                if loss_started is None:
                    loss_started = now

                waiting = now - loss_started < self.search_delay
                if waiting:
                    rospy.loginfo_throttle(
                        2.0,
                        "Deteccion perdida; esperando %.1f s antes de buscar",
                        self.search_delay)
                    velocidades = mv.stop()
                else:
                    rospy.loginfo_throttle(2.0, "Buscando persona...")
                    # mv.search() devuelve velocidades lineal, lateral y angular
                    velocidades = mv.search(SENTIDO_BUSQUEDA)
                
                move.linear.x = velocidades[0]
                move.angular.z = velocidades[-1]
                
                self.pub.publish(move)
                
            # Una deteccion dentro del umbral cambia al estado de parada
            elif distancia <= D_STOP:
                
                rospy.loginfo("Persona cerca")

                # Cambiamos de estado
                return 'persona_cerca'

            # Una deteccion fuera del umbral cambia al estado de seguimiento
            else:

                rospy.loginfo("Persona lejos")

                # Cambiamos de estado
                return 'persona_lejos'
                
            # Mantiene la frecuencia de control sin saturar el topic
            rate.sleep()

        return 'preempted'

class Follow(StopOnExitState):

    """
    Estado en el que el robot sigue a una persona que está lejos.

    Publica en cada ciclo la velocidad que devuelve `mv.follow()`, que recibe
    la posición (x, y) de la persona respecto al robot y calcula por su cuenta
    la distancia y el rumbo. Sale del estado si la persona se acerca a `D_STOP`
    metros o menos, si deja de detectarse o si se solicita la interrupción de
    la máquina.

    Outcomes:

        persona_cerca: Persona a `D_STOP` metros o menos (ir a STOP).
        persona_perdida: Alba no detecta persona (ir a SEARCHING).
        preempted: Se solicitó la interrupción o se apagó el nodo.

    """

    def __init__(self, pub, data):

        """
        Inicializa el estado y guarda las referencias compartidas.

        Args:

            pub (rospy.Publisher): Publicador del topic `/cmd_vel` (mensajes Twist).
            data (AlbaData): Objeto compartido con los datos más recientes de alba.

        """
                
        StopOnExitState.__init__(
            self, ['persona_cerca', 'persona_perdida', 'preempted'], pub)
        
        self.data = data

    def execute_state(self, userdata):

        """
        Sigue a la persona hasta que se acerque o se pierda.

        Args:

            userdata: No se utiliza; los datos de alba llegan por `self.data`.

        Returns:

            str: Outcome del estado: 'persona_cerca', 'persona_perdida' o 'preempted'.

        """

        rospy.loginfo('FOLLOWING')

        move = Twist()
        rate = rospy.Rate(10)
  
        # Sigue al objetivo hasta que se acerque, se pierda o se interrumpa el estado
        while not rospy.is_shutdown():

            # Obtiene el ultimo objetivo valido o la ultima posicion tolerada
            msg = self.data.lectura_seguimiento()
            
            # Atiende la interrupcion solicitada por SMACH
            if self.preempt_requested():
            
                self.service_preempt()
                return 'preempted'

            # Si no hay dato vigente o posicion tolerada, pierde el objetivo
            if msg is None:

                rospy.loginfo("Persona perdida")

                # Cambiamos de estado
                return 'persona_perdida'

            # Calcula distancia solo despues de comprobar que existe un mensaje
            distancia = math.hypot(msg.x, msg.y)

            # Al entrar en el umbral pasa al estado STOP
            if distancia <= D_STOP:
                
                rospy.loginfo("Persona alcanzada")

                # Cambiamos de estado
                return 'persona_cerca'

            # Fuera del umbral calcula las velocidades de seguimiento
            else:

                rospy.loginfo_throttle(2.0, 'Siguiendo, distancia: %.2f m', distancia)

                # El adaptador entrega la posicion respecto al robot
                # mv.follow devuelve velocidad lineal y angular limitadas
                velocidad_lineal, velocidad_angular = mv.follow((msg.x, msg.y))

                move.linear.x = velocidad_lineal
                move.angular.z = velocidad_angular

                self.pub.publish(move)
                
            # Mantiene la frecuencia de control sin saturar el topic
            rate.sleep()

        return 'preempted'

# Crea el nodo antes de leer sus parametros privados
rospy.init_node('SummitXl')

# Pausa inicial y limites de velocidad configurables desde el launch
start_pause = float(rospy.get_param('~start_pause', 5.0))
max_yaw = float(rospy.get_param('~max_yaw', 0.6))
max_linear_speed = float(rospy.get_param('~max_linear_speed', 0.20))
search_on_loss = rospy.get_param('~search_on_loss', True)
search_delay = float(rospy.get_param('~search_delay', 5.0))
forward_angle_enter = float(rospy.get_param('~forward_angle_enter', 30.0))
forward_angle_exit = float(rospy.get_param('~forward_angle_exit', 20.0))
# Comparte una unica instancia para que el controlador conserve sus estados de histeresis
mv = Movimiento(
    dist_deseada=0.8,
    max_yaw=max_yaw,
    max_linear_speed=max_linear_speed,
    search_on_loss=search_on_loss,
    forward_angle_enter=forward_angle_enter,
    forward_angle_exit=forward_angle_exit)

# La maquina termina con abortado cuando un estado recibe preemption
machine = smach.StateMachine(outcomes=['abortado'])

# Comparte las detecciones entre la suscripcion y los estados SMACH
data = AlbaData()

rospy.Subscriber('/datos_piernas_2d', Alba, data.update_2d, queue_size=1)

# Permite cambiar el topic de mando sin modificar la maquina de estados
cmd_vel_topic = rospy.get_param('~cmd_vel_topic', '/robot/cmd_vel')
pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)

stop_state = Stop(pub, data)
searching_state = Search(pub, data, search_delay=search_delay)
following_state = Follow(pub, data)

# Conecta cada outcome con el siguiente estado
with machine:
    smach.StateMachine.add('STOP', stop_state, transitions={'persona_lejos':'FOLLOWING', 'persona_perdida':'SEARCHING', 'preempted':'abortado'})
    smach.StateMachine.add('SEARCHING', searching_state, transitions={'persona_lejos':'FOLLOWING', 'persona_cerca':'STOP', 'preempted':'abortado'})
    smach.StateMachine.add('FOLLOWING', following_state, transitions={'persona_cerca':'STOP', 'persona_perdida':'SEARCHING', 'preempted':'abortado'})

# Publica una parada antes de comenzar y espera a que el sistema quede estable
pub.publish(Twist())
rospy.loginfo("Arranque seguro: robot quieto durante %.1f s", start_pause)
rospy.sleep(max(0.0, start_pause))
machine.execute()
# Mantiene el robot parado al terminar la maquina de estados
pub.publish(Twist())