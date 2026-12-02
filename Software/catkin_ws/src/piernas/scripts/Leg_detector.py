#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import math
from collections import namedtuple

import rospy
import tf
from geometry_msgs.msg import PointStamped, PoseStamped
from piernas.msg import Alba
from people_msgs.msg import PositionMeasurementArray
from visualization_msgs.msg import Marker, MarkerArray

# Una deteccion conserva sus coordenadas en odom y en el frame del robot
Detection = namedtuple(
    'Detection', 'fx fy bx by person_id reliability')


class Candidate(object):
    """Objeto seguido por proximidad en el frame fijo.

    No usa el object_id del leg_detector (cambia al reemparejar piernas).
    """
    _next_uid = 0

    def __init__(self, det, now):
        # Asigna una identidad interna que no depende del object_id del detector
        self.uid = Candidate._next_uid
        Candidate._next_uid += 1
        self.fx, self.fy, self.bx, self.by = det.fx, det.fy, det.bx, det.by
        self.person_id = det.person_id
        self.reliability = det.reliability
        self.first_seen = now
        self.last_seen = now

    def update(self, det, now):
        # Actualiza ambas referencias espaciales con la medicion mas reciente
        self.fx, self.fy, self.bx, self.by = det.fx, det.fy, det.bx, det.by
        self.person_id = det.person_id
        self.reliability = det.reliability
        self.last_seen = now


class PersonSelector(object):
    """Elige y sigue a una persona.

    1. Adquisición: solo en una zona estrecha delante del robot y tras
       ACQ_CONFIRM segundos de presencia estable; se elige la más cercana.
    2. Continuidad temporal: una vez bloqueado, el objetivo puede quedar en
       cualquier ángulo, mientras siga dentro del alcance y asociado por
       proximidad. Un falso positivo nuevo no puede robarle el bloqueo.
    """

    # Asociación por proximidad (m, m/s, s)
    ASSOC_RADIUS = 0.3      # salto máximo entre ciclos de un candidato normal
    TARGET_RADIUS = 0.5     # ídem para el objetivo (más permisivo)
    MAX_SPEED = 1.5         # amplía el radio si hubo huecos entre mediciones
    CAND_TIMEOUT = 2.0      # olvida un candidato no visto en este tiempo
    TARGET_TIMEOUT = 3.0    # ídem para el objetivo; al vencer se suelta

    # Adquisición (en frame base_link)
    ACQ_RANGE = 3.0
    TRACK_RANGE = 6.0
    ACQ_ANGLE = math.radians(25)
    ACQ_CONFIRM = 1.0       # presencia mínima antes de bloquear
    ACQ_RELIABILITY_THRESHOLD = 0.05

    def __init__(self):
        self.cands = []
        self.matched = set()
        self.target = None

    def update(self, detections, now):
        self._expire(now)
        self._associate(detections, now)
        if self.target is not None:
            # Conserva el bloqueo mientras el objetivo reaparezca dentro del alcance
            if self.target not in self.matched:
                return None
            if self._inside_tracking_range(self.target):
                return self.target
            self.target = None
        return self._acquire(now)

    def _expire(self, now):
        keep = []
        for cand in self.cands:
            timeout = (self.TARGET_TIMEOUT if cand is self.target
                       else self.CAND_TIMEOUT)
            # El primer termino tambien descarta saltos atras del reloj
            if 0.0 <= now - cand.last_seen <= timeout:
                keep.append(cand)
            elif cand is self.target:
                self.target = None
        self.cands = keep

    def _associate(self, detections, now):
        pairs = []
        for ci, cand in enumerate(self.cands):
            # Permite un radio mayor al objetivo y lo adapta al tiempo entre mensajes
            base = (self.TARGET_RADIUS if cand is self.target
                    else self.ASSOC_RADIUS)
            gap = min(now - cand.last_seen, 0.5)
            radius = base + self.MAX_SPEED * gap
            priority = 0 if cand is self.target else 1
            for di, det in enumerate(detections):
                dist = math.hypot(det.fx - cand.fx, det.fy - cand.fy)
                if dist < radius:
                    pairs.append((priority, dist, ci, di))
        # El objetivo elige primero; luego se favorece el par mas cercano
        pairs.sort()

        used_c, used_d = set(), set()
        self.matched = set()
        for _, _, ci, di in pairs:
            if ci in used_c or di in used_d:
                continue
            used_c.add(ci)
            used_d.add(di)
            cand = self.cands[ci]
            cand.update(detections[di], now)
            self.matched.add(cand)

        for di, det in enumerate(detections):
            if di not in used_d:
                cand = Candidate(det, now)
                self.cands.append(cand)
                self.matched.add(cand)

    def _acquire(self, now):
        best, best_range = None, None
        for cand in self.cands:
            # Requiere continuidad, calidad minima y presencia delante del robot
            if cand not in self.matched:
                continue
            if now - cand.first_seen < self.ACQ_CONFIRM:
                continue
            if cand.reliability < self.ACQ_RELIABILITY_THRESHOLD:
                continue
            if not self._inside_acquisition_zone(cand):
                continue
            rng = math.hypot(cand.bx, cand.by)
            if best is None or rng < best_range:
                best, best_range = cand, rng
        # Si ningun candidato cumple todas las condiciones, deja el selector sin objetivo
        self.target = best
        return best

    def _inside_acquisition_zone(self, cand):
        if math.hypot(cand.bx, cand.by) > self.ACQ_RANGE:
            return False
        angle = abs(math.atan2(cand.by, cand.bx))
        return angle <= self.ACQ_ANGLE

    def _inside_tracking_range(self, cand):
        return math.hypot(cand.bx, cand.by) <= self.TRACK_RANGE


class LectorLegDetector(object):
    """Adapta /people_tracker_measurements al seguimiento (mensaje Alba)."""

    def __init__(self):
        rospy.init_node('nodo_lector_leg_detector')

        # La reliability depende de la version del detector y sus umbrales son configurables
        self.reliability_threshold = rospy.get_param(
            '~reliability_threshold', -1e9)
        self.max_reliability_threshold = rospy.get_param(
            '~max_reliability_threshold', 0.5)
        if self.max_reliability_threshold < self.reliability_threshold:
            raise ValueError(
                '~max_reliability_threshold must not be lower than '
                '~reliability_threshold')
        default_target_threshold = min(self.reliability_threshold, 0.0)
        self.target_reliability_threshold = rospy.get_param(
            '~target_reliability_threshold', default_target_threshold)
        if self.target_reliability_threshold > self.reliability_threshold:
            raise ValueError(
                '~target_reliability_threshold must not exceed '
                '~reliability_threshold')
        self.target_frame = rospy.get_param('~target_frame', 'robot_base_link')
        self.fixed_frame = rospy.get_param('~fixed_frame', 'robot_odom')
        self.max_range = rospy.get_param('~max_range', 6.0)

        # Configura la adquisicion del objetivo sin alterar sus reglas de continuidad
        self.selector = PersonSelector()
        sel = self.selector
        sel.ACQ_RELIABILITY_THRESHOLD = self.reliability_threshold
        sel.ACQ_RANGE = rospy.get_param('~acq_range', sel.ACQ_RANGE)
        sel.ACQ_ANGLE = math.radians(
            rospy.get_param('~acq_angle_deg', math.degrees(sel.ACQ_ANGLE)))
        sel.ACQ_CONFIRM = rospy.get_param('~acq_confirm', sel.ACQ_CONFIRM)

        self.tf_listener = tf.TransformListener()

        # Publica la deteccion elegida, su pose y representaciones de depuracion
        self.marker_pub = rospy.Publisher(
            '/visualization_marker', Marker, queue_size=1)
        self.cand_pub = rospy.Publisher(
            '/piernas_debug/candidates', MarkerArray, queue_size=1)
        self.pose_pub = rospy.Publisher(
            '/person_pose', PoseStamped, queue_size=1)
        self.datos_pub = rospy.Publisher(
            rospy.get_param('~people_topic', '/datos_piernas_2d'),
            Alba, queue_size=1)
        self.sub = rospy.Subscriber(
            '/people_tracker_measurements', PositionMeasurementArray,
            self.callback, queue_size=1)

        rospy.loginfo(
            "Adaptador leg_detector iniciado: base=%s fijo=%s",
            self.target_frame, self.fixed_frame)

    def _transform(self, point, frame):
        if point.header.frame_id == frame:
            return point
        # Time(0) solicita la ultima TF disponible para evitar extrapolaciones al futuro
        latest = PointStamped()
        latest.header.frame_id = point.header.frame_id
        latest.header.stamp = rospy.Time(0)
        latest.point = point.point
        return self.tf_listener.transformPoint(frame, latest)

    def callback(self, msg):
        if rospy.is_shutdown():
            return

        # Filtra mediciones invalidas antes de transformarlas y asociarlas
        detections = []
        for person in msg.people:
            # Conserva puntuaciones bajas para el objetivo bloqueado y descarta valores extremos altos
            if (person.reliability < self.target_reliability_threshold or
                    person.reliability > self.max_reliability_threshold):
                continue
            # Cada medicion puede tener su propio frame o heredar el del array
            header = person.header if person.header.frame_id else msg.header
            if not header.frame_id:
                rospy.logwarn_throttle(
                    5.0, "Leg_detector: deteccion sin frame_id")
                continue
            point = PointStamped()
            point.header = header
            point.point.x = person.pos.x
            point.point.y = person.pos.y
            point.point.z = person.pos.z
            try:
                fixed = self._transform(point, self.fixed_frame)
                base = self._transform(point, self.target_frame)
            except (tf.LookupException, tf.ConnectivityException,
                    tf.ExtrapolationException) as exc:
                rospy.logwarn_throttle(
                    5.0, "Leg_detector: No se puede transformar %s: %s",
                    header.frame_id, exc)
                continue

            values = (fixed.point.x, fixed.point.y, base.point.x, base.point.y)
            if any(math.isnan(v) or math.isinf(v) for v in values):
                continue
            if math.hypot(base.point.x, base.point.y) > self.max_range:
                continue
            person_id = person.object_id or person.name
            detections.append(Detection(
                *(values + (person_id, person.reliability))))

        # El selector asocia candidatos y devuelve solo el objetivo elegido
        now = rospy.get_time()
        selected = self.selector.update(detections, now)
        detected = selected is not None
        x, y = (selected.bx, selected.by) if detected else (0.0, 0.0)
        person_id = selected.person_id if detected else ''
        reliability = selected.reliability if detected else 0.0

        self.publicar_resultado(
            detected, (x, y), self.target_frame, person_id, reliability)
        self.publish_visuals(x, y, self.target_frame, detected=detected)
        self.publish_candidates(now)

    def publicar_resultado(self, detectado, posicion, frame_id,
                           person_id='', reliability=0.0):
        # Calcula el rumbo desde la posicion relativa y prepara el mensaje Alba
        px, py = posicion
        angulo = math.atan2(py, px) if detectado else 0.0

        if detectado:
            rospy.loginfo_throttle(
                2.0,
                "2D Leg -> ID: %s | R: %.2f | X: %.2f, Y: %.2f | Angulo: %.2f",
                person_id, reliability, px, py, angulo)
        else:
            rospy.loginfo_throttle(
                2.0, "2D Leg -> No se detecta persona confiable.")

        resultado = Alba()
        resultado.persona_detectada = detectado
        resultado.x = px
        resultado.y = py
        resultado.angulo = angulo
        resultado.person_id = person_id
        resultado.reliability = reliability
        if not rospy.is_shutdown():
            self.datos_pub.publish(resultado)

        if detectado:
            # Publica tambien una pose ROS orientada hacia el objetivo
            pose = PoseStamped()
            pose.header.stamp = rospy.Time.now()
            pose.header.frame_id = frame_id
            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.orientation.z = math.sin(angulo / 2.0)
            pose.pose.orientation.w = math.cos(angulo / 2.0)
            if not rospy.is_shutdown():
                self.pose_pub.publish(pose)

    def publish_visuals(self, x, y, frame_id, detected):
        # Mantiene un unico marker para mostrar la salida seleccionada en RViz
        marker = Marker()
        marker.header.stamp = rospy.Time.now()
        marker.header.frame_id = frame_id
        marker.ns = "legs_2d"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD if detected else Marker.DELETE
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.2
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.3
        marker.color.g = 1.0
        marker.color.a = 1.0
        if not rospy.is_shutdown():
            self.marker_pub.publish(marker)

    def publish_candidates(self, now):
        """Depuración en el frame fijo: verde=objetivo, naranja=resto."""
        # Sustituye el conjunto anterior para que no queden candidatos desaparecidos
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        sel = self.selector
        for i, cand in enumerate(sel.cands):
            if cand not in sel.matched:
                continue
            # Verde identifica el bloqueo activo y naranja los candidatos disponibles
            if cand is sel.target:
                color = (0.0, 1.0, 0.0)
            else:
                color = (1.0, 0.5, 0.0)
            sphere = Marker()
            sphere.header.stamp = rospy.Time.now()
            sphere.header.frame_id = self.fixed_frame
            sphere.ns = 'cand'
            sphere.id = i * 2
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = cand.fx
            sphere.pose.position.y = cand.fy
            sphere.pose.position.z = 0.2
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.25
            sphere.color.r, sphere.color.g, sphere.color.b = color
            sphere.color.a = 1.0
            sphere.lifetime = rospy.Duration(1.0)
            markers.markers.append(sphere)

            text = Marker()
            text.header = sphere.header
            text.ns = 'cand_labels'
            text.id = i * 2 + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = cand.fx
            text.pose.position.y = cand.fy
            text.pose.position.z = 0.5
            text.pose.orientation.w = 1.0
            text.scale.z = 0.15
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = "#%d" % cand.uid
            text.lifetime = rospy.Duration(1.0)
            markers.markers.append(text)
        if not rospy.is_shutdown():
            self.cand_pub.publish(markers)


if __name__ == '__main__':
    # Mantiene activo el adaptador hasta que ROS solicite cerrar el nodo
    try:
        LectorLegDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
