#!/usr/bin/env python2
# -*- coding: utf-8 -*-
from __future__ import division
import numpy as np


class Movimiento(object):
    """Calcula velocidades acotadas para seguir, alinearse, retroceder o buscar"""

    def __init__(self, timeout=0.5, dist_deseada=1.0, kp_lin=0.5,
                 kp_ang=1.0, yaw_enter=10.0, yaw_exit=5.0,
                 max_yaw=0.6, forward_angle_enter=30.0,
                 forward_angle_exit=20.0, max_linear_speed=0.20,
                 search_on_loss=True):
        # La salida de la ventana frontal debe quedar dentro de la de entrada para crear histeresis
        if forward_angle_exit > forward_angle_enter:
            raise ValueError(
                'forward_angle_exit must not exceed forward_angle_enter')
        if not 0.0 <= max_linear_speed <= 1.0:
            raise ValueError('max_linear_speed must be between 0 and 1 m/s')
        self.timeout = timeout
        self.dist_deseada = dist_deseada
        self.kp_lin = kp_lin
        self.kp_ang = kp_ang
        # Los parametros angulares llegan en grados y el control trabaja en radianes
        self.yaw_enter = np.radians(yaw_enter)
        self.yaw_exit = np.radians(yaw_exit)
        self.max_yaw = max_yaw
        self.max_linear_speed = max_linear_speed
        self.search_on_loss = search_on_loss
        self.forward_angle_enter = np.radians(forward_angle_enter)
        self.forward_angle_exit = np.radians(forward_angle_exit)
        # Estos estados evitan alternar el giro y el avance cerca de los umbrales
        self._yaw_correction_active = False
        self._forward_motion_allowed = True
        self._objetivo = None   # (position, angle, t)

    # Devuelve velocidades cero en los tres ejes de movimiento
    def stop(self):
        return 0.0, 0.0,  0.0

    # Gira en el sentido indicado o se queda parado si la busqueda esta desactivada
    def search(self, sentido):
        if not self.search_on_loss:
            return self.stop()
        return 0.0, 0.0, float(np.clip(
            sentido * self.max_yaw, -self.max_yaw, self.max_yaw))

    def align(self, angle, linear_velocity=0.0):
        """Centra el objetivo y permite un avance lineal acotado."""
        # Limita el avance y corrige el rumbo mediante el control angular comun
        linear_velocity = float(np.clip(
            linear_velocity, -self.max_linear_speed, self.max_linear_speed))
        return linear_velocity, self._angular_correction(angle)

    def retreat(self, distance, distance_limit):
        """Calcula una velocidad de retroceso proporcional a la cercania."""
        if distance_limit <= 0.0:
            raise ValueError('distance_limit must be greater than zero')
        # La velocidad aumenta al acercarse y nunca supera el limite configurado
        proximity = np.clip(
            (distance_limit - distance) / distance_limit, 0.0, 1.0)
        return -float(self.max_linear_speed * proximity)

    def _angular_correction(self, angle):
        # Entra y sale de la correccion con umbrales distintos para evitar oscilaciones
        if abs(angle) >= self.yaw_enter:
            self._yaw_correction_active = True
        elif abs(angle) <= self.yaw_exit:
            self._yaw_correction_active = False

        angular_velocity = (self.kp_ang * angle
                            if self._yaw_correction_active else 0.0)
        # Acota el giro aunque el error angular sea grande
        return float(np.clip(
            angular_velocity, -self.max_yaw, self.max_yaw))
 
    def follow(self, position, angle=None):
        """Sigue position=(x, y) respecto al robot y mantiene dist_deseada.

        angle se conserva por compatibilidad, pero no se usa: la dirección se
        calcula desde la posición observada de la persona.
        """
        #if self.objetivo_caducado():
        #   return self.stop()

        # Calcula distancia y rumbo del objetivo en coordenadas relativas al robot
        distancia = np.hypot(position[0], position[1])
        rumbo = np.arctan2(position[1], position[0])
        error_distancia = distancia - self.dist_deseada

        # Aplica la misma correccion angular que usan los estados de alineacion
        angular_velocity = self._angular_correction(rumbo)

        # Detiene el avance fuera de la ventana frontal y lo reanuda con histeresis
        if abs(rumbo) >= self.forward_angle_enter:
            self._forward_motion_allowed = False
        elif abs(rumbo) <= self.forward_angle_exit:
            self._forward_motion_allowed = True

        vx = 0.0
        if self._forward_motion_allowed and error_distancia > 0.1:
            vx = self.kp_lin * error_distancia * max(0.0, np.cos(rumbo))

        # Limita la velocidad lineal y devuelve el giro ya limitado
        return (float(np.clip(vx, 0.0, self.max_linear_speed)),
                angular_velocity)
