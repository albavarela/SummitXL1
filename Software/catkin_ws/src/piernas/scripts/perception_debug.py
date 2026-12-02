#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import rospy
from people_msgs.msg import PositionMeasurementArray
from piernas.msg import Alba
from visualization_msgs.msg import Marker, MarkerArray


class PerceptionDebug(object):
    """Muestra por separado las piernas, personas emparejadas y salida Alba."""

    def __init__(self):
        rospy.init_node('perception_debug')
        # Los datos del detector y Alba pueden expresarse en frames distintos
        self.tracking_frame = rospy.get_param('~tracking_frame', 'robot_odom')
        self.base_frame = rospy.get_param('~base_frame', 'robot_base_link')

        # Cada salida de RViz representa una fuente de percepcion diferente
        self.legs_pub = rospy.Publisher(
            '/piernas_debug/legs', MarkerArray, queue_size=1)
        self.people_pub = rospy.Publisher(
            '/piernas_debug/people', MarkerArray, queue_size=1)
        self.alba_pub = rospy.Publisher(
            '/piernas_debug/alba', MarkerArray, queue_size=1)

        # Permite remapear los tres topics desde el launch sin cambiar el codigo
        self.subscribers = [
            rospy.Subscriber(
                rospy.get_param(
                    '~leg_measurements_topic', '/leg_tracker_measurements'),
                PositionMeasurementArray,
                self.legs_callback,
                queue_size=1),
            rospy.Subscriber(
                rospy.get_param(
                    '~people_measurements_topic',
                    '/people_tracker_measurements'),
                PositionMeasurementArray,
                self.people_callback,
                queue_size=1),
            rospy.Subscriber(
                rospy.get_param('~alba_topic', '/datos_piernas_2d'),
                Alba,
                self.alba_callback,
                queue_size=1),
        ]

        rospy.loginfo(
            "Diagnostico de percepcion iniciado: legs=%s people=%s alba=%s",
            rospy.resolve_name(
                rospy.get_param(
                    '~leg_measurements_topic', '/leg_tracker_measurements')),
            rospy.resolve_name(
                rospy.get_param(
                    '~people_measurements_topic',
                    '/people_tracker_measurements')),
            rospy.resolve_name(
                rospy.get_param('~alba_topic', '/datos_piernas_2d')))

    def legs_callback(self, msg):
        # Las piernas se muestran en naranja y con marcadores pequeños
        self._measurements_callback(
            msg, self.legs_pub, 'legs', (1.0, 0.45, 0.0), 0.12)

    def people_callback(self, msg):
        # Las personas emparejadas se muestran en azul y con marcadores mayores
        self._measurements_callback(
            msg, self.people_pub, 'people', (0.0, 0.55, 1.0), 0.24)

    def _measurements_callback(self, msg, publisher, namespace, color, size):
        # Borra la imagen anterior para que el marcador refleje solo este mensaje
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        descriptions = []
        for index, measurement in enumerate(msg.people):
            # Usa el frame de cada deteccion y recurre al del array si falta
            frame_id = (measurement.header.frame_id
                        or msg.header.frame_id
                        or self.tracking_frame)
            label = (measurement.object_id or measurement.name
                     or str(index))
            position = measurement.pos
            descriptions.append(
                "%s r=%.2f (%.2f, %.2f, %.2f) [%s]" % (
                    label,
                    measurement.reliability,
                    position.x,
                    position.y,
                    position.z,
                    frame_id))

            # La esfera indica la posicion y su etiqueta muestra la identidad y reliability
            marker = Marker()
            marker.header.stamp = measurement.header.stamp
            marker.header.frame_id = frame_id
            marker.ns = namespace
            marker.id = index * 2
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = position
            marker.pose.orientation.w = 1.0
            marker.scale.x = size
            marker.scale.y = size
            marker.scale.z = size
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.0
            marker.lifetime = rospy.Duration(1.0)
            markers.markers.append(marker)

            text = Marker()
            text.header.stamp = marker.header.stamp
            text.header.frame_id = frame_id
            text.ns = namespace + '_labels'
            text.id = index * 2 + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = position.x
            text.pose.position.y = position.y
            text.pose.position.z = position.z + size
            text.pose.orientation.w = 1.0
            text.scale.z = 0.14
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 1.0
            text.text = "%s R=%.2f" % (label, measurement.reliability)
            text.lifetime = rospy.Duration(1.0)
            markers.markers.append(text)

        publisher.publish(markers)
        # El resumen facilita comparar el contenido del mensaje con RViz
        summary = ' | '.join(descriptions) if descriptions else 'sin detecciones'
        rospy.loginfo_throttle(
            1.0, "[debug %s] %d detecciones: %s",
            namespace, len(msg.people), summary)

    def alba_callback(self, msg):
        # Registra los valores que realmente entrega el adaptador al resto del sistema
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        distance = (msg.x * msg.x + msg.y * msg.y) ** 0.5
        rospy.loginfo_throttle(
            1.0,
            "[debug Alba] detectada=%s id=%s reliability=%.2f "
            "x=%.2f y=%.2f distancia=%.2f angulo=%.2f",
            msg.persona_detectada, msg.person_id, msg.reliability,
            msg.x, msg.y, distance, msg.angulo)

        if msg.persona_detectada:
            # Alba se publica en el frame base configurado para esta visualizacion
            marker = Marker()
            marker.header.stamp = rospy.Time.now()
            marker.header.frame_id = self.base_frame
            marker.ns = 'alba'
            marker.id = 0
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = msg.x
            marker.pose.position.y = msg.y
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.32
            marker.scale.y = 0.32
            marker.scale.z = 0.32
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            marker.lifetime = rospy.Duration(1.0)
            markers.markers.append(marker)

            # La etiqueta incluye la distancia, el identificador y la fiabilidad
            text = Marker()
            text.header = marker.header
            text.ns = 'alba_labels'
            text.id = 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = msg.x
            text.pose.position.y = msg.y
            text.pose.position.z = 0.4
            text.pose.orientation.w = 1.0
            text.scale.z = 0.16
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 1.0
            text.text = "Alba %s R=%.2f (%.2f, %.2f) m" % (
                msg.person_id, msg.reliability, msg.x, msg.y)
            text.lifetime = rospy.Duration(1.0)
            markers.markers.append(text)

        self.alba_pub.publish(markers)


if __name__ == '__main__':
    # Mantiene los suscriptores activos hasta el cierre ordenado de ROS
    try:
        PerceptionDebug()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
