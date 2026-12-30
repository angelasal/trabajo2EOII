"""
Nodo principal del ascensor simulado (Partes 2, 3 y 4).

Ofrece simultaneamente los tres mecanismos de comunicacion de ROS2:
- Topic    /elevator/state       (ElevatorState, 5 Hz)
- Servicio /elevator/set_door    (SetDoor)
- Accion   /elevator/go_to_floor (GoToFloor, con feedback y cancelacion en siguiente planta)

Referencias del material de la asignatura:
- practicasEOII/practica8/Practica8.pdf y min_pub.py (publicador periodico con timer).
- practicasEOII/practica9/Practica9-2.pdf (Ej. 1 parametros, Ej. 2 validacion en servicio,
  Ej. 3 y 4 accion con cancelacion, concurrencia y estado protegido).
- tema8/UT8.pdf (diap. 25 servicio con validacion) y service_member_function.py.
- tema9/UT9_V2.pdf y UT9_codigo.zip (robot_navigator.py y count_until_server.py).
"""
import threading  # Para usar Lock y proteger el estado compartido entre hilos/callbacks
import math  # Para ceil/floor al calcular la siguiente planta al cancelar
import time  # Para time.sleep y time.monotonic

import rclpy  # Libreria principal de ROS2 en Python (nodos, topics, servicios, etc.)
from rclpy.callback_groups import ReentrantCallbackGroup  # Permite ejecutar varios callbacks a la vez
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException  # Ejecutor con varios hilos para concurrencia real
from rclpy.node import Node  # Clase base para crear nodos en ROS2
from rclpy.action import ActionServer, CancelResponse, GoalResponse

# Importamos nuestras interfaces propias (creadas en la Parte 1)
from elevator_interfaces.msg import ElevatorState
from elevator_interfaces.srv import SetDoor
from elevator_interfaces.action import GoToFloor

CONTROL_PERIOD = 0.1   # s -> 10 feedbacks por seg 
GOAL_TOLERANCE = 1e-6  # tolerancia para evitar errores de redondeo en float

class ElevatorNode(Node):
    """Simula el estado del ascensor, lo publica a 5 Hz y ofrece puerta y accion de movimiento."""

    def __init__(self) -> None:

        super().__init__('elevator')

        # Declaramos los 3 parametros configurables al arrancar con sus valores por defecto (enunciado)
        self.declare_parameter('num_floors', 6)    
        self.declare_parameter('speed', 1.0)       
        self.declare_parameter('initial_floor', 0) 

        # Leemos el valor de cada parametro con get_parameter y lo convertimos al tipo adecuado
        self.num_floors = int(self.get_parameter('num_floors').value)
        self.speed = float(self.get_parameter('speed').value)
        initial_floor = int(self.get_parameter('initial_floor').value)

        # Comprobacion de que initial_floor esta dentro de [0, num_floors - 1]
        if initial_floor < 0 or initial_floor >= self.num_floors:
            self.get_logger().warn(
                f'initial_floor={initial_floor} fuera de [0, {self.num_floors - 1}]; '
                'se ajusta al rango valido.'
            )
            # Limita el valor entre 0 y num_floors - 1
            initial_floor = max(0, min(initial_floor, self.num_floors - 1))

        # Estado compartido protegido con un Lock para que el timer (5 Hz),
        # el servicio de puerta y la futura accion (Parte 4) no se pisen entre si
        self.state_lock = threading.Lock()
        self.position = float(initial_floor)  # Posicion continua 
        self.direction = 0                    # 1 subiendo, -1 bajando, 0 parado
        self.moving = False                   # True si hay un trayecto en curso
        self.door_open = False                # True si la puerta esta abierta
        self.goal_active = False              # Reserva el ascensor para un solo goal (incluso si target == planta actual, si piden ir a la misma planta donde ya estás, self.moving siga en False  y el monitor no cuente un trayecto falso, pero siga siendo imposible aceptar dos goals a la vez).

        # Grupo reentrante: permite que varios callbacks se ejecuten a la vez
        # (necesario para que el topic a 5 Hz y /elevator/set_door funcionen durante un trayecto)
        self.callback_group = ReentrantCallbackGroup()

        # Publicador del topic /elevator/state (cola de 10 mensajes)
        self.state_pub = self.create_publisher(
            ElevatorState,
            '/elevator/state',
            10,
            callback_group=self.callback_group,
        )

        # Servidor del servicio /elevator/set_door para abrir/cerrar la puerta
        self.set_door_srv = self.create_service(
            SetDoor,
            '/elevator/set_door',
            self.set_door_callback,
            callback_group=self.callback_group,
        )

        # Temporizador cada 0.2 s (5 Hz) que llama a publish_state sin interrumpirse nunca
        self.state_timer = self.create_timer(
            0.2,
            self.publish_state,
            callback_group=self.callback_group,
        )

        # Servidor de la accion /elevator/go_to_floor
        self.action_server = ActionServer(
            self,
            GoToFloor,
            '/elevator/go_to_floor',
            execute_callback=self.execute_callback,     # Solo se ejecuta si goal_callback devuelve ACCEPT
            goal_callback=self.goal_callback,           #Se acepta o rechaza el piso antes de ejecutarlo
            cancel_callback=self.cancel_callback,       #Se ejecuta cuando el cliente solicita cancelar, si no se rechazaría
            callback_group=self.callback_group,         #Permite que varios callbacks se ejecuten a la vez
        )

        # Log informativo al arrancar el nodo, get_logger es un metodo de la clase Node que permite obtener un logger para el nodo. Este logger se utiliza para mostrar mensajes en la consola.
        self.get_logger().info(
            f'Nodo elevator iniciado (num_floors={self.num_floors}, '
            f'speed={self.speed}, initial_floor={initial_floor})'
        )

    def build_state_msg(self) -> ElevatorState: #Esta funcion construye un mensaje ElevatorState a partir del estado actual del ascensor. Se utiliza para publicar el estado en el topic /elevator/state.
        """Construye un mensaje ElevatorState a partir del estado actual."""
        msg = ElevatorState()
        msg.current_floor = int(round(self.position))  # Planta mas cercana (redondeo de position)
        msg.position = float(self.position)
        msg.direction = int(self.direction)
        msg.moving = bool(self.moving)
        msg.door_open = bool(self.door_open)
        return msg

    def publish_state(self) -> None:
        """Se ejecuta 5 veces por segundo para publicar el estado en /elevator/state."""
        with self.state_lock:              # Leemos el estado de forma segura
            msg = self.build_state_msg()   # Creamos el mensaje con el helper
        self.state_pub.publish(msg)        # Publicamos fuera del lock

    def set_door_callback(
        self,
        request: SetDoor.Request, #.Request es la clase que representa la solicitud del servicio SetDoor.
        response: SetDoor.Response, #.Response es la clase que representa la respuesta del servicio SetDoor.
    ) -> SetDoor.Response:
        """Atiende las peticiones al servicio /elevator/set_door."""
        with self.state_lock:  # Protegemos lectura/escritura de moving y door_open
            if self.moving:
                # Si el ascensor esta en movimiento:
                if request.open:
                    # Prohibido abrir la puerta mientras se mueve: rechazamos la orden
                    response.success = False
                    response.door_open = self.door_open  # Seguira en False
                    response.message = (
                        'No se puede abrir la puerta mientras el ascensor esta en movimiento.'
                    )
                else:
                    # Si piden cerrarla mientras se mueve, ya esta cerrada: se acepta
                    self.door_open = False
                    response.success = True
                    response.door_open = False
                    response.message = 'La puerta sigue cerrada.'
            else:
                # Si el ascensor esta parado, aplicamos la orden pedida
                if request.open:
                    self.door_open = True
                    response.success = True
                    response.door_open = True
                    response.message = 'Puerta abierta.'
                else:
                    self.door_open = False
                    response.success = True
                    response.door_open = False
                    response.message = 'Puerta cerrada.'

        return response  # Devolvemos la respuesta al cliente que llamo al servicio


    def goal_callback(self, goal_request: GoToFloor.Goal) -> GoalResponse:
        """
        Se ejecuta AUTOMATICAMENTE cuando llega una peticion de ir a una planta.
        Es el 'portero': solo decide si se ACEPTA o se RECHAZA (debe ser rapido, sin sleep).
        - goal_request: contiene SOLO los datos del Goal de GoToFloor.action (target_floor).
        - Devuelve: GoalResponse.ACCEPT o GoalResponse.REJECT.
        """        
        
        # 1. Leemos la planta destino que pidio el cliente        
        target = int(goal_request.target_floor)

        # 2. Primera comprobacion (no necesita Lock porque num_floors no cambia nunca):
        #Con num_floors=6, las plantas validas son 0, 1, 2, 3, 4 y 5 -> [0, num_floors - 1]
        if target < 0 or target >= self.num_floors:
            self.get_logger().warn(
                f'Goal rechazado: planta {target} fuera de [0, {self.num_floors - 1}].'
            )
            return GoalResponse.REJECT

        # 3. Entramos en el Lock para consultar y reservar el estado de forma ATOMICA
        #(nadie puede abrir la puerta ni aceptar otro goal mientras estamos dentro)
        with self.state_lock:
            # Si la puerta esta abierta, el enunciado obliga a rechazar
            if self.door_open:
                self.get_logger().warn('Goal rechazado: la puerta esta abierta.')
                return GoalResponse.REJECT
            # Si ya hay un trayecto en marcha o reservado, rechazamos (solo 1 a la vez)
            if self.moving or self.goal_active:
                self.get_logger().warn('Goal rechazado: ya hay un trayecto en curso.')
                return GoalResponse.REJECT

            # 4. Reservamos dentro del Lock (marcamos el ascensor como ocupado)
            # para que dos goals casi simultaneos nunca puedan aceptarse a la vez.
            self.goal_active = True
            # Miramos en que planta estamos ahora
            current_floor = int(round(self.position))
            # Si el destino es DISTINTO a la planta actual, movemos el ascensor:
            if target != current_floor:
                self.moving = True
                self.direction = 1 if target > self.position else -1

        # 5. Si pasa todas las comprobaciones, devolvemos ACCEPT.
        # En cuanto devolvemos ACCEPT, ROS2 llamara automaticamente a execute_callback().
        self.get_logger().info(f'Goal aceptado: ir a la planta {target}.')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        """
        Se ejecuta AUTOMATICAMENTE cuando el cliente pide cancelar el trayecto en curso
        (por ejemplo, con Ctrl+C en terminal o desde call_elevator con tiempo de cancelacion).
        """
        # ROS2 nos pasa goal_handle, pero aqui no lo usamos porque segun el enunciado
        # la cancelacion se acepta SIEMPRE
        del goal_handle
        self.get_logger().info('Cancelacion solicitada: parando en la siguiente planta.')
        return CancelResponse.ACCEPT


    def execute_callback(self, goal_handle) -> GoToFloor.Result:
        """
        Se ejecuta AUTOMATICAMENTE justo despues de que goal_callback devuelva ACCEPT.
        Es el 'trabajador': mueve la cabina paso a paso, publica feedback cada 0.1 s,
        atiende una posible cancelacion parando en la siguiente planta entera,
        y siempre devuelve un GoToFloor.Result fijando el estado final del goal.
        """        

        # 1. Datos iniciales del trayecto:
        #    - goal_handle.request contiene el Goal que envio el cliente (target_floor).
        #    - step = plantas que avanza la cabina en cada vuelta del bucle (1.0 * 0.1 = 0.1 plantas).
        #    - time.monotonic() mide tiempo transcurrido en segundos sin verse afectado por cambios de hora.
        target_floor = int(goal_handle.request.target_floor)
        step = self.speed * CONTROL_PERIOD
        start_time = time.monotonic()

        # Guardamos la posicion de salida (con Lock) para calcular floors_travelled al final
        with self.state_lock:
            start_pos = float(self.position)

        # Creamos una sola vez los objetos de Feedback y Result
        feedback = GoToFloor.Feedback()
        result = GoToFloor.Result()

        # effective_target es la planta donde realmente vamos a parar:
        # - En un trayecto normal sera siempre target_floor (p. ej. 5.0).
        # - Si nos piden cancelar a mitad, lo cambiaremos a la siguiente planta entera (p. ej. 2.0).
        effective_target = float(target_floor)
        canceling = False

        try:
            # 2. Caso especial del enunciado:
            #    Si la planta destino es igual a la planta actual -> termina enseguida con exito, sin moverse            
            if abs(effective_target - start_pos) <= GOAL_TOLERANCE:
                goal_handle.succeed()
            else:
                # 3. Bucle de control del movimiento (una vuelta cada CONTROL_PERIOD = 0.1 s)
                while True:
                    # 3a. Comprobamos si cancel_callback activo goal_handle.is_cancel_requested.
                    #     El 'and not canceling' asegura que solo calculamos la planta de parada UNA vez.
                    if goal_handle.is_cancel_requested and not canceling:
                        canceling = True
                        with self.state_lock:
                            if self.direction > 0:
                                # Subiendo (ej. 1.3 -> ceil = 2). Restamos 1e-9 para que si ya estamos
                                # en 2.0000000000000004 no salte a la planta 3 por error de float.
                                # min(..., target_floor) evita pasarse del destino original.
                                stop_floor = min(math.ceil(self.position - 1e-9), target_floor)
                            else:
                                # Bajando (ej. 3.7 -> floor = 3). Sumamos 1e-9 por el mismo motivo
                                # (que 3.9999999999999996 pare en la 4) y max evita pasarse del destino.
                                stop_floor = max(math.floor(self.position + 1e-9), target_floor)
                        effective_target = float(stop_floor)
                        self.get_logger().info(
                            f'Cancelando: parada programada en la planta {stop_floor}.'
                        )
                    
                    # 3b. Calculamos cuantas plantas faltan hasta la planta de parada (effective_target)
                    with self.state_lock:
                        dist = abs(effective_target - self.position)

                    # 3c. Si ya hemos llegado a effective_target, fijamos el estado final y salimos del bucle
                    if dist <= GOAL_TOLERANCE:
                        if canceling:
                            # Veniamos de una cancelacion -> estado final CANCELED
                            goal_handle.canceled()
                            self.get_logger().info(
                                f'Trayecto CANCELADO en la planta {int(round(effective_target))}.'
                            )
                        else:
                            # Trayecto normal completado -> estado final SUCCEEDED
                            goal_handle.succeed()
                            self.get_logger().info(
                                f'Trayecto completado en la planta {target_floor}.'
                            )
                        break

                    # 3d. Si aun no hemos llegado, avanzamos un paso hacia effective_target
                    self._advance(effective_target, step)

                    # 3e. Construimos y enviamos el feedback (reutilizando build_state_msg())
                    with self.state_lock:
                        feedback.state = self.build_state_msg()
                        remaining = abs(effective_target - self.position)
                    feedback.remaining = float(remaining)
                    goal_handle.publish_feedback(feedback)

                    # 3f. Esperamos 0.1 s FUERA del Lock (clave de UT9 diap. 42: nunca un sleep dentro del Lock).
                    #     Mientras ESTE hilo duerme, los otros hilos del MultiThreadedExecutor siguen
                    #     publicando /elevator/state a 5 Hz y atendiendo /elevator/set_door o cancel_callback.
                    time.sleep(CONTROL_PERIOD)

        except Exception as exc:
            # Si ocurriera cualquier error inesperado -> estado final ABORTED
            self.get_logger().error(f'Error durante el trayecto: {exc}')
            goal_handle.abort()
        finally:
            # 4. BLOQUE FINALLY (se ejecuta SIEMPRE: exito, cancelacion o error):
            #    Garantiza que el ascensor queda parado en una planta entera, con direction=0
            #    y libre para aceptar el siguiente goal (Trabajo2.pdf pag. 9 y pag. 10 paso 4).
            with self.state_lock:
                self.position = float(round(self.position))
                self.moving = False
                self.direction = 0
                self.goal_active = False
                result.final_floor = int(round(self.position))
                result.floors_travelled = float(abs(self.position - start_pos))
            result.elapsed_time = float(time.monotonic() - start_time)

        # Obligatorio devolver el objeto Result al terminar execute_callback
        return result

    def _advance(self, target_pos: float, step: float) -> None:
        """
        Mueve la cabina una distancia 'step' hacia target_pos sin pasarse.
        Modifica self.position dentro del Lock porque publish_state (5 Hz) la lee en otro hilo.
        """        
        
        with self.state_lock:
            diff = target_pos - self.position   # Positivo si sube, negativo si baja
            if abs(diff) <= step:
                # Nos colocamos exactamente en target_pos para no pasarnos
                self.position = float(target_pos)
            else:
                # Avanzamos un paso en el sentido correcto
                self.position += step if diff > 0 else -step

def main(args=None) -> None:
    rclpy.init(args=args)                 # Inicia las comunicaciones de ROS2
    node = ElevatorNode()                 # Crea una instancia de nuestro nodo
    executor = MultiThreadedExecutor()    # Ejecutor multihilo (para atender varios callbacks a la vez)
    executor.add_node(node)               # Registra el nodo en el ejecutor
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()