# SummitXL1 — Comportamiento Social de Seguimiento de Personas

Proyecto desarrollado por tres alumnos del Grado en Robótica de la Universidad de Santiago de Compostela (USC), en el marco de la asignatura **Interacción Persona-Robot**. El objetivo es programar un comportamiento social para el robot **SummitXL** capaz de detectar, seguir y reaccionar de forma segura ante la presencia de una persona. 

## Índice
 
1. [Objetivos](#objetivos)
2. [Estructura del repositorio](#estructura-del-repositorio)
3. [Arquitectura del sistema](#arquitectura-del-sistema)
4. [Reparto de tareas](#reparto-de-tareas)
5. [Autores](#autores)

---
 
## Objetivos
 
**Objetivo general:**
Desarrollar un comportamiento social de seguimiento de personas ("person following") para el robot SummitXL, que le permita detectar, seguir y reaccionar de forma segura ante la presencia de un humano.
 
**Objetivos específicos:**
- Detectar y seguir a una persona en tiempo real usando los sensores del robot (LiDAR 2D, 3D y cámara RGB-D).
- Diseñar un controlador de movimiento que mantenga una distancia y orientación social adecuadas respecto a la persona.
- Implementar una máquina de estados robusta que gestione los distintos modos de comportamiento.
- Validar el sistema completo en simulación antes de probarlo en el robot real.
- Evaluar el comportamiento social del robot según criterios propios de la Interacción Persona-Robot.
---

## Estructura del repositorio

- `Simulador/`: Donde se encuentra el simulador del robot y como instalarlo.
- `Software/`: Donde se encuentra toda la programación del proyecto.
- `README.md`: Fichero explicativo de todo el proyecto.


---
## Arquitectura del sistema
 
El sistema se divide en tres módulos independientes que se comunican mediante topics de ROS:
 
```
                    ┌───────────────┐
                    │     STOP      │
                    │ Robot parado  │
                    └───────┬───────┘
                            │ persona lejos
                            ▼
                    ┌───────────────┐
                    │   FOLLOWING   │
                    │ Sigue persona │
                    └───────┬───────┘
         persona cerca      │ persona perdida
                ┌───────────┘
                ▼
        ┌───────────────┐
        │   SEARCHING   │
        │ Busca persona │
        └───────┬───────┘
                │ persona detectada lejos
                └──────────────────────▶ FOLLOWING

SEARCHING ── persona cerca ──▶ STOP
FOLLOWING ── persona cerca ──▶ STOP
STOP ── persona perdida ──▶ SEARCHING
```
---

## Reparto de tareas
 
| Integrante | Módulo(s) asignado(s) | Tareas principales |
|---|---|---|
| `Alba Varela` | Percepción | `Creación de código detector de piernas` |
| `Aarón Franco` | Control y movimiento | `Creación de código de movimiento e implementación de visión` |
| `Sofia Fernández` | Integración, simulación y pruebas | `Creación de máquina de estados` |
 
---

 
## Autores
 
- `Alba Varela` — Grado en Robótica, USC
- `Sofia Fernández` — Grado en Robótica, USC
- `Aarón Franco` — Grado en Robótica, USC
