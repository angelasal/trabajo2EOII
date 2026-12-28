import threading  # Para usar Lock y proteger el estado compartido entre hilos/callbacks

import rclpy  # Libreria principal de ROS2 en Python (nodos, topics, servicios, etc.)
from rclpy.callback_groups import ReentrantCallbackGroup  # Permite ejecutar varios callbacks a la vez
from rclpy.executors import MultiThreadedExecutor  # Ejecutor con varios hilos para concurrencia real
from rclpy.node import Node  # Clase base para crear nodos en ROS2

# Importamos nuestras interfaces propias (creadas en la Parte 1)
from elevator_interfaces.msg import ElevatorState
from elevator_interfaces.srv import SetDoor


class ElevatorNode(Node):
    """Simula el estado del ascensor, lo publica a 5 Hz y ofrece el servicio de puerta."""

    def __init__(self) -> None:

        super().__init__('elevator')

        # Declaramos los 3 parametros configurables al arrancar con sus valores por defecto (nos los da el enunciado)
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


def main(args=None) -> None:
    rclpy.init(args=args)                 # Inicia las comunicaciones de ROS2
    node = ElevatorNode()                 # Crea una instancia de nuestro nodo
    executor = MultiThreadedExecutor()    # Ejecutor multihilo (para atender varios callbacks a la vez)
    executor.add_node(node)               # Registra el nodo en el ejecutor
    try:
        executor.spin()                   # Mantiene el nodo vivo ejecutando callbacks en paralelo
    except KeyboardInterrupt:            
        pass
    finally:
        node.destroy_node()               # Destruye el nodo al cerrar
        if rclpy.ok():
            rclpy.shutdown()              # Cierra ROS2 ordenadamente


if __name__ == '__main__':
    main()