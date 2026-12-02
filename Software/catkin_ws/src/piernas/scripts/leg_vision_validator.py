#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import math
import threading
import time

import numpy as np
import rospy
import tf
from geometry_msgs.msg import Point, PointStamped
from people_msgs.msg import PositionMeasurementArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray


def compare_candidate_depth(points_base, candidate_xyz,
                            association_radius=0.30,
                            min_leg_height=0.03,
                            max_leg_height=0.75,
                            min_match_points=3,
                            distance_tolerance=0.40,
                            ground_height=0.0):
    """Busca profundidad de la zona baja de la pierna cerca del candidato"""
    # La posicion del candidato aporta X e Y; la altura se mide desde el suelo
    candidate_x, candidate_y, _ = candidate_xyz
    matches = []
    for point_x, point_y, point_z in points_base:
        horizontal_distance = math.hypot(
            point_x - candidate_x, point_y - candidate_y)
        height = point_z - ground_height
        # Solo cuenta puntos cercanos al candidato y dentro de la banda de piernas
        if (horizontal_distance <= association_radius
                and min_leg_height <= height <= max_leg_height):
            matches.append((point_x, point_y, point_z))

    count = len(matches)
    # Sin suficientes puntos no hay evidencia para comparar distancias
    if count < min_match_points:
        return count, None, None, False, matches

    laser_distance = math.hypot(candidate_x, candidate_y)
    # La mediana reduce el efecto de puntos aislados de ruido o del fondo
    vision_distances = sorted(
        math.hypot(point[0], point[1]) for point in matches)
    middle = count // 2
    if count % 2:
        vision_distance = vision_distances[middle]
    else:
        vision_distance = (
            vision_distances[middle - 1] + vision_distances[middle]) / 2.0
    difference = abs(vision_distance - laser_distance)
    return (count, vision_distance, difference,
            difference <= distance_tolerance, matches)


def update_confirmation_history(history, corroborated,
                                window_size=3, min_hits=2):
    """Conserva una ventana corta y confirma tras suficientes coincidencias"""
    # Mantiene solo las observaciones mas recientes
    updated = (list(history) + [bool(corroborated)])[-window_size:]
    return updated, sum(updated) >= min_hits


class TemporalCorroborator(object):
    """Asocia candidatos entre comprobaciones y acumula evidencia temporal"""

    def __init__(self, window_size=3, min_hits=2, match_radius=0.45,
                 max_track_age=2.5):
        self.window_size = window_size
        self.min_hits = min_hits
        self.match_radius = match_radius
        self.max_track_age = max_track_age
        self.tracks = []
        self.next_track_id = 0

    def update(self, observations, now):
        # Elimina tracks que llevan demasiado tiempo sin verse
        self.tracks = [
            track for track in self.tracks
            if now - track['last_seen'] <= self.max_track_age]

        # Busca asociaciones espaciales entre tracks previos y candidatos nuevos
        pairs = []
        for track_index, track in enumerate(self.tracks):
            for observation_index, observation in enumerate(observations):
                distance = math.hypot(
                    track['x'] - observation[0],
                    track['y'] - observation[1])
                if distance <= self.match_radius:
                    pairs.append((distance, track_index, observation_index))
        pairs.sort()

        matched_tracks = set()
        matched_observations = set()
        observation_tracks = {}
        # Cada track y cada candidato se emparejan como maximo una vez
        for _, track_index, observation_index in pairs:
            if (track_index in matched_tracks
                    or observation_index in matched_observations):
                continue
            matched_tracks.add(track_index)
            matched_observations.add(observation_index)
            observation_tracks[observation_index] = track_index

        # Una observacion que desaparece cuenta como evidencia negativa
        for track_index, track in enumerate(self.tracks):
            if track_index not in matched_tracks:
                track['history'], _ = update_confirmation_history(
                    track['history'], False, self.window_size, self.min_hits)

        results = []
        for observation_index, observation in enumerate(observations):
            x, y, corroborated = observation
            if observation_index in observation_tracks:
                # Actualiza el track asociado y anade el resultado de este frame
                track = self.tracks[observation_tracks[observation_index]]
                track['x'] = x
                track['y'] = y
                track['last_seen'] = now
                track['history'], confirmed = update_confirmation_history(
                    track['history'], corroborated,
                    self.window_size, self.min_hits)
            else:
                # Un candidato nuevo empieza su historial con esta observacion
                track = {
                    'id': self.next_track_id,
                    'x': x,
                    'y': y,
                    'last_seen': now,
                    'history': [bool(corroborated)],
                }
                self.next_track_id += 1
                self.tracks.append(track)
                confirmed = sum(track['history']) >= self.min_hits
            results.append({
                'track_id': track['id'],
                'confirmed': confirmed,
                'hits': sum(track['history']),
            })
        return results


class LegVisionValidator(object):
    def __init__(self):
        # Este nodo compara LiDAR y profundidad solo para diagnostico
        rospy.init_node('leg_vision_validator')

        # Topics de LiDAR 2D y de la nube de profundidad RGB-D
        self.people_topic = rospy.get_param(
            '~people_topic', '/people_tracker_measurements')
        self.pointcloud_topic = rospy.get_param(
            '~pointcloud_topic',
            '/robot/front_rgbd_camera/depth_registered/points')
        self.base_frame = rospy.get_param(
            '~base_frame', 'robot_base_footprint')
        self.max_people_age = float(rospy.get_param('~max_people_age', 2.5))

        # Parametros geometricos para asociar puntos de profundidad a las piernas
        self.point_stride = int(rospy.get_param('~point_stride', 4))
        self.association_radius = float(
            rospy.get_param('~association_radius', 0.30))
        self.min_leg_height = float(
            rospy.get_param('~min_leg_height', 0.03))
        self.max_leg_height = float(
            rospy.get_param('~max_leg_height', 0.75))
        self.min_match_points = int(
            rospy.get_param('~min_match_points', 3))
        self.distance_tolerance = float(
            rospy.get_param('~distance_tolerance', 0.40))
        self.ground_height = float(rospy.get_param('~ground_height', 0.0))

        # La confirmacion exige varias comprobaciones y asocia candidatos por posicion
        self.confirmation_window = int(
            rospy.get_param('~confirmation_window', 3))
        self.confirmation_min_hits = int(
            rospy.get_param('~confirmation_min_hits', 2))
        self.temporal_match_radius = float(
            rospy.get_param('~temporal_match_radius', 0.45))

        # Rechaza parametros que harian imposible validar o confirmar candidatos
        if self.max_people_age <= 0.0:
            raise ValueError('~max_people_age must be positive')
        if self.point_stride < 1:
            raise ValueError('~point_stride must be at least 1')
        if self.association_radius <= 0.0:
            raise ValueError('~association_radius must be positive')
        if self.min_leg_height < 0.0:
            raise ValueError('~min_leg_height cannot be negative')
        if self.max_leg_height <= self.min_leg_height:
            raise ValueError(
                '~max_leg_height must exceed ~min_leg_height')
        if self.min_match_points < 1:
            raise ValueError('~min_match_points must be at least 1')
        if self.distance_tolerance < 0.0:
            raise ValueError('~distance_tolerance cannot be negative')
        if self.confirmation_window < 1:
            raise ValueError('~confirmation_window must be at least 1')
        if (self.confirmation_min_hits < 1
                or self.confirmation_min_hits > self.confirmation_window):
            raise ValueError(
                '~confirmation_min_hits must be within the confirmation window')
        if self.temporal_match_radius <= 0.0:
            raise ValueError('~temporal_match_radius must be positive')

        # El contador evita reutilizar una misma medicion LiDAR en varias nubes RGB-D
        self.lock = threading.Lock()
        self.latest_people = None
        self.latest_people_received = None
        self.people_generation = 0
        self.last_processed_people_generation = 0
        self.temporal_corroborator = TemporalCorroborator(
            window_size=self.confirmation_window,
            min_hits=self.confirmation_min_hits,
            match_radius=self.temporal_match_radius,
            max_track_age=self.max_people_age)
        self.tf_listener = tf.TransformListener()

        # Publica resultados estructurados y markers para inspeccion en RViz
        self.diagnostics_pub = rospy.Publisher(
            '~diagnostics', DiagnosticArray, queue_size=1)
        self.markers_pub = rospy.Publisher(
            '~markers', MarkerArray, queue_size=1)

        self.people_sub = rospy.Subscriber(
            self.people_topic, PositionMeasurementArray,
            self.people_callback, queue_size=1)
        self.pointcloud_sub = rospy.Subscriber(
            self.pointcloud_topic, PointCloud2,
            self.pointcloud_callback, queue_size=1)

        rospy.loginfo(
            "Corroboracion LiDAR 2D-RGBD: personas=%s nube=%s base=%s",
            self.people_topic, self.pointcloud_topic, self.base_frame)
        rospy.loginfo(
            "Modo diagnostico: no confirma personas para seguimiento "
            "ni publica comandos de movimiento")

    def people_callback(self, msg):
        # Conserva la ultima matriz LiDAR y marca que ha llegado una medicion nueva
        with self.lock:
            self.latest_people = msg
            self.latest_people_received = time.time()
            self.people_generation += 1

    def pointcloud_callback(self, cloud):
        # Copia de forma atomica la medicion LiDAR y su numero de generacion
        with self.lock:
            people_msg = self.latest_people
            received_at = self.latest_people_received
            people_generation = self.people_generation
            last_processed_generation = self.last_processed_people_generation

        if people_msg is None or received_at is None:
            rospy.logwarn_throttle(
                5.0, "Validacion RGBD: aun no hay mediciones del leg_detector")
            return
        # Ignora nubes nuevas si no ha llegado una medicion LiDAR nueva
        if people_generation <= last_processed_generation:
            return
        if time.time() - received_at > self.max_people_age:
            rospy.logwarn_throttle(
                5.0, "Validacion RGBD: mediciones LiDAR demasiado antiguas")
            if self.mark_people_generation_processed(people_generation):
                self.temporal_corroborator.update([], time.time())
                self.publish_diagnostics(cloud, [])
                self.publish_debug_markers(cloud, [], [], [])
            return
        if not people_msg.people:
            if not self.mark_people_generation_processed(people_generation):
                return
            rospy.loginfo_throttle(
                2.0, "[LiDAR+RGBD] el leg_detector no da candidatos")
            self.temporal_corroborator.update([], time.time())
            self.publish_diagnostics(cloud, [])
            self.publish_debug_markers(cloud, [], [], [])
            return
        # Este nodo usa UVs de una nube organizada, como la nube registrada de la Astra
        if not cloud.header.frame_id:
            rospy.logwarn_throttle(
                5.0, "Validacion RGBD: la nube no tiene frame_id")
            return
        if cloud.height <= 1:
            rospy.logwarn_throttle(
                5.0, "Validacion RGBD: se necesita una nube organizada")
            return

        # Reduce el coste tomando una rejilla de puntos cada point_stride pixeles
        uvs = [
            (u, v)
            for v in range(0, cloud.height, self.point_stride)
            for u in range(0, cloud.width, self.point_stride)
        ]
        sampled_points = list(point_cloud2.read_points(
            cloud,
            field_names=('x', 'y', 'z'),
            skip_nans=True,
            uvs=uvs))
        if not sampled_points:
            rospy.logwarn_throttle(
                5.0, "Validacion RGBD: la nube no contiene XYZ validos")
            return

        points_camera = np.asarray(sampled_points, dtype=np.float32)
        try:
            # Lleva toda la nube al frame cuyo origen vertical esta en el suelo
            translation, rotation = self.tf_listener.lookupTransform(
                self.base_frame, cloud.header.frame_id, rospy.Time(0))
        except tf.Exception as exc:
            rospy.logwarn_throttle(
                5.0, "Validacion RGBD: TF de %s a %s no disponible: %s",
                cloud.header.frame_id, self.base_frame, str(exc))
            return

        # Aplica la rotacion y traslacion para expresar la nube en el frame base
        rotation_matrix = tf.transformations.quaternion_matrix(rotation)[:3, :3]
        points_base = np.dot(points_camera, rotation_matrix.T)
        points_base += np.asarray(translation, dtype=np.float32)

        # Consume esta medicion LiDAR una sola vez aunque lleguen mas nubes de camara
        if not self.mark_people_generation_processed(people_generation):
            return

        candidate_results = []
        observations = []
        for person in people_msg.people:
            # Cada candidato puede declarar su frame o heredar el frame del array
            header = person.header
            if not header.frame_id:
                header = people_msg.header
            if not header.frame_id:
                rospy.logwarn_throttle(
                    5.0, "Validacion RGBD: candidato LiDAR sin frame_id")
                continue

            point = PointStamped()
            point.header.frame_id = header.frame_id
            # Usa la TF mas reciente; esta comparacion requiere el robot parado
            point.header.stamp = rospy.Time(0)
            point.point = person.pos
            try:
                candidate = self.tf_listener.transformPoint(
                    self.base_frame, point).point
            except tf.Exception as exc:
                rospy.logwarn_throttle(
                    5.0, "Validacion RGBD: no se transforma el candidato "
                    "%s a %s: %s",
                    header.frame_id, self.base_frame, str(exc))
                continue

            candidate_xyz = (candidate.x, candidate.y, candidate.z)
            # Comprueba puntos bajos cercanos y compara la distancia mediana con LiDAR
            (count, vision_distance, distance_difference, distance_matches,
             matched_points) = (
                compare_candidate_depth(
                    points_base,
                    candidate_xyz,
                    association_radius=self.association_radius,
                    min_leg_height=self.min_leg_height,
                    max_leg_height=self.max_leg_height,
                    min_match_points=self.min_match_points,
                    distance_tolerance=self.distance_tolerance,
                    ground_height=self.ground_height))

            person_id = person.object_id or person.name or 'unknown'
            laser_distance = float(np.hypot(candidate.x, candidate.y))
            if vision_distance is None:
                # Sin puntos suficientes la evidencia queda indeterminada
                raw_status = 'sin_dato'
            else:
                raw_status = (
                    'coincide' if distance_matches
                    else 'distancia_no_coincide')
            candidate_results.append({
                'person_id': person_id,
                'laser_distance': laser_distance,
                'vision_distance': vision_distance,
                'distance_difference': distance_difference,
                'point_count': count,
                'raw_status': raw_status,
                'candidate_xyz': candidate_xyz,
                'matched_points': matched_points,
            })
            observations.append((
                candidate.x, candidate.y, raw_status == 'coincide'))

        # Solo la coincidencia geometrica positiva cuenta como evidencia para confirmar
        # Conserva el orden de las observaciones para emparejar resultados y candidatos
        temporal_results = self.temporal_corroborator.update(
            observations, time.time())
        statuses = []
        marker_states = []
        for result, temporal in zip(candidate_results, temporal_results):
            # Separa una coincidencia aislada de una corroboracion temporal
            if temporal['confirmed']:
                status_message = 'corroborada'
            elif result['raw_status'] == 'coincide':
                status_message = 'confirmando'
            else:
                status_message = result['raw_status']
            rospy.loginfo(
                "[LiDAR+RGBD] id=%s lidar=%.2f m rgbd=%s delta=%s "
                "puntos_piernas=%d evidencia=%d/%d track=%d estado=%s",
                result['person_id'], result['laser_distance'],
                ('%.2f m' % result['vision_distance']
                 if result['vision_distance'] is not None else 'sin_dato'),
                ('%.2f m' % result['distance_difference']
                 if result['distance_difference'] is not None else 'n/a'),
                result['point_count'], temporal['hits'],
                self.confirmation_window, temporal['track_id'],
                status_message)
            marker_states.append(status_message)
            statuses.append(self.make_diagnostic_status(
                result['person_id'], status_message, result['laser_distance'],
                result['vision_distance'], result['distance_difference'],
                result['point_count'], result['raw_status'], temporal['hits'],
                temporal['track_id'], self.confirmation_window))

        self.publish_diagnostics(cloud, statuses)
        self.publish_debug_markers(
            cloud, candidate_results, temporal_results, marker_states)

    def publish_debug_markers(self, cloud, candidates, temporal_results,
                              status_messages):
        # Borra los markers anteriores antes de dibujar el estado actual
        marker_array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        marker_array.markers.append(clear)
        stamp = rospy.Time.now()

        colors = {
            'corroborada': (0.0, 1.0, 0.0),
            'confirmando': (1.0, 0.65, 0.0),
            'distancia_no_coincide': (1.0, 0.0, 0.0),
            'sin_dato': (0.5, 0.5, 0.5),
        }
        for result, temporal, status_message in zip(
                candidates, temporal_results, status_messages):
            # El mismo color identifica la ROI, sus puntos y su etiqueta
            track_id = temporal['track_id']
            red, green, blue = colors[status_message]
            candidate_x, candidate_y, _ = result['candidate_xyz']

            roi = Marker()
            roi.header.stamp = stamp
            roi.header.frame_id = self.base_frame
            roi.ns = 'leg_roi'
            roi.id = track_id
            roi.type = Marker.CUBE
            roi.action = Marker.ADD
            roi.pose.position.x = candidate_x
            roi.pose.position.y = candidate_y
            roi.pose.position.z = self.ground_height + (
                self.min_leg_height + self.max_leg_height) / 2.0
            roi.pose.orientation.w = 1.0
            roi.scale.x = roi.scale.y = 2.0 * self.association_radius
            roi.scale.z = self.max_leg_height - self.min_leg_height
            roi.color.r = red
            roi.color.g = green
            roi.color.b = blue
            roi.color.a = 0.18
            roi.lifetime = rospy.Duration(self.max_people_age)
            marker_array.markers.append(roi)

            points_marker = Marker()
            points_marker.header = roi.header
            points_marker.ns = 'rgbd_leg_points'
            points_marker.id = track_id
            points_marker.type = Marker.POINTS
            points_marker.action = Marker.ADD
            points_marker.pose.orientation.w = 1.0
            points_marker.scale.x = 0.035
            points_marker.scale.y = 0.035
            points_marker.color.r = red
            points_marker.color.g = green
            points_marker.color.b = blue
            points_marker.color.a = 1.0
            points_marker.lifetime = rospy.Duration(self.max_people_age)
            # Dibuja exactamente los puntos que uso la comparacion geometrica
            for point_x, point_y, point_z in result['matched_points']:
                point = Point()
                point.x = point_x
                point.y = point_y
                point.z = point_z
                points_marker.points.append(point)
            marker_array.markers.append(points_marker)

            label = Marker()
            label.header = roi.header
            label.ns = 'leg_corroboration_labels'
            label.id = track_id
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = candidate_x
            label.pose.position.y = candidate_y
            label.pose.position.z = self.ground_height + self.max_leg_height + 0.12
            label.pose.orientation.w = 1.0
            label.scale.z = 0.12
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0
            # Muestra el estado temporal, los aciertos y el numero de puntos
            label.text = "%s %d/%d pts=%d" % (
                status_message, temporal['hits'], self.confirmation_window,
                result['point_count'])
            label.lifetime = rospy.Duration(self.max_people_age)
            marker_array.markers.append(label)

        self.markers_pub.publish(marker_array)

    def mark_people_generation_processed(self, generation):
        # Protege frente a callbacks de nube que intenten procesar el mismo mensaje
        with self.lock:
            if generation <= self.last_processed_people_generation:
                return False
            self.last_processed_people_generation = generation
            return True

    @staticmethod
    def make_diagnostic_status(person_id, status_message, laser_distance,
                               vision_distance, distance_difference,
                               point_count, raw_status, temporal_hits,
                               temporal_track_id, confirmation_window):
        # Registra tanto la evidencia del frame como el resultado temporal
        # Solo una corroboracion temporal completa se publica como estado OK
        status = DiagnosticStatus()
        status.name = 'leg_vision_validator/track_%s' % temporal_track_id
        status.hardware_id = 'Astra RGB-D'
        status.level = (DiagnosticStatus.OK
                        if status_message == 'corroborada'
                        else DiagnosticStatus.WARN)
        status.message = status_message
        values = [
            ('person_id', person_id),
            ('temporal_track_id', str(temporal_track_id)),
            ('lidar_distance_m', '%.3f' % laser_distance),
            ('matched_points', str(point_count)),
            ('raw_evidence', raw_status),
            ('temporal_hits', str(temporal_hits)),
            ('confirmation_window', str(confirmation_window)),
        ]
        if vision_distance is not None:
            values.extend([
                ('rgbd_distance_m', '%.3f' % vision_distance),
                ('distance_difference_m', '%.3f' % distance_difference),
            ])
        status.values = [
            KeyValue(key=key, value=str(value)) for key, value in values]
        return status

    def publish_diagnostics(self, cloud, statuses):
        # Publica un estado por candidato usando el timestamp de la nube evaluada
        diagnostics = DiagnosticArray()
        diagnostics.header.stamp = cloud.header.stamp
        diagnostics.header.frame_id = self.base_frame
        diagnostics.status = statuses
        self.diagnostics_pub.publish(diagnostics)


if __name__ == '__main__':
    try:
        LegVisionValidator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
