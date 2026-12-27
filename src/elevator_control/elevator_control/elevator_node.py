import threading

import rclpy #Esta libreria es la que permite crear nodos, publicar y suscribirse a topicos, crear servicios y clientes, entre otras funcionalidades de ROS2.
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from elevator_interfaces.msg import ElevatorState #Es imprescindible importar los mensajes y servicios que se van a utilizar en el nodo. En este caso, se importa el mensaje ElevatorState y el servicio SetDoor.
from elevator_interfaces.srv import SetDoor


class ElevatorNode(Node):
    """Simula el estado del ascensor, lo publica a 5 Hz y ofrece el servicio de puerta."""

    def __init__(self) -> None:
        super().__init__('elevator')

        self.declare_parameter('num_floors', 6) #declare_parameter es un metodo de la clase Node que permite declarar un parametro para el nodo.
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('initial_floor', 0)

        self.num_floors = int(self.get_parameter('num_floors').value) #get_parameter es un metodo de la clase Node que permite obtener el valor de un parametro declarado previamente. 
        self.speed = float(self.get_parameter('speed').value)
        initial_floor = int(self.get_parameter('initial_floor').value)

        if initial_floor < 0 or initial_floor >= self.num_floors: #Comprobacion de que el parametro initial_floor esta dentro del rango valido. Si no lo esta, se ajusta al rango valido y se muestra un mensaje de advertencia en el log del nodo.
            self.get_logger().warn(
                f'initial_floor={initial_floor} fuera de [0, {self.num_floors - 1}]; '
                'se ajusta al rango valido.'
            )
            initial_floor = max(0, min(initial_floor, self.num_floors - 1)) #Esto asegura que initial_floor sea al menos 0 y como maximo num_floors - 1.

        #Estado compartido protegido con un Lock para que el servidor de accion de la Parte 4
        #pueda ejecutarse a la vez que el publicador a 5 Hz y el servicio de puerta.
        self.state_lock = threading.Lock()
        self.position = float(initial_floor)
        self.direction = 0
        self.moving = False
        self.door_open = False

        self.callback_group = ReentrantCallbackGroup() #Esta funcion permite crear un grupo de callbacks reentrante, lo que significa que los callbacks pueden ser ejecutados de manera concurrente. Esto es importante para permitir que el publicador y el servicio de puerta puedan ejecutarse al mismo tiempo sin bloquearse entre sí.

        self.state_pub = self.create_publisher(
            ElevatorState,
            '/elevator/state',
            10,
            callback_group=self.callback_group,
        )

        self.set_door_srv = self.create_service(
            SetDoor,
            '/elevator/set_door',
            self.set_door_callback,
            callback_group=self.callback_group,
        )

        #Publicacion periodica del estado a 5 Hz (no se interrumpe nunca).
        self.state_timer = self.create_timer(
            0.2,
            self.publish_state,
            callback_group=self.callback_group,
        )

        self.get_logger().info( #get_logger es un metodo de la clase Node que permite obtener un logger para el nodo. Este logger se utiliza para mostrar mensajes en la consola.
            f'Nodo elevator iniciado (num_floors={self.num_floors}, '
            f'speed={self.speed}, initial_floor={initial_floor})'
        )

    def build_state_msg(self) -> ElevatorState: #Este metodo construye un mensaje ElevatorState a partir del estado actual del ascensor. Se utiliza para publicar el estado del ascensor en el topico /elevator/state.
        """Construye un mensaje ElevatorState a partir del estado actual."""
        msg = ElevatorState()
        msg.current_floor = int(round(self.position))
        msg.position = float(self.position)
        msg.direction = int(self.direction)
        msg.moving = bool(self.moving)
        msg.door_open = bool(self.door_open)
        return msg

    def publish_state(self) -> None:
        with self.state_lock:
            msg = self.build_state_msg()
        self.state_pub.publish(msg)

    def set_door_callback(
        self,
        request: SetDoor.Request,
        response: SetDoor.Response,
    ) -> SetDoor.Response:
        with self.state_lock:
            #Esta parte del codigo es la que implementa la logica del servicio de puerta. Si el ascensor esta en movimiento, no se puede abrir la puerta y se devuelve un mensaje de error. Si el ascensor no esta en movimiento, se puede abrir o cerrar la puerta segun el valor del request.
            if self.moving:
                if request.open:
                    response.success = False
                    response.door_open = self.door_open
                    response.message = (
                        'No se puede abrir la puerta mientras el ascensor esta en movimiento.'
                    )
                else:
                    self.door_open = False
                    response.success = True
                    response.door_open = False
                    response.message = 'La puerta sigue cerrada.'
            else:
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

        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ElevatorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin() #spin es un metodo del executor que permite ejecutar el nodo de manera concurrente. Esto significa que el nodo puede publicar el estado del ascensor y atender el servicio de puerta al mismo tiempo sin bloquearse entre sí.
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
