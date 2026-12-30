"""
Nodo monitor de estadisticas del ascensor (Parte 3).

Se suscribe a /elevator/state, acumula mensajes recibidos, trayectos completados
(flancos: True -> False) y la planta mas visitada, y devuelve esos datos
a traves del servicio /elevator/get_stats. No habla directamente con el nodo elevator.

Referencias del material de la asignatura:
- practicasEOII/practica8/Practica8.pdf y min_subs.py (suscriptor a un topic).
- tema8/UT8.pdf y service_member_function.py (servidor de servicio).
- practicasEOII/practica9/Practica9-2.pdf (Ej. 1 servicio de consulta con peticion vacia).
- tema9/UT9_codigo.zip (robot_navigator.py: get_pose_callback y threading.Lock).
"""
import threading  # Para usar Lock y proteger variables compartidas entre callbacks

import rclpy  # Libreria principal de ROS2 en Python
from rclpy.node import Node  # Clase base para crear nodos en ROS2
from rclpy.executors import ExternalShutdownException
# Importamos nuestras interfaces propias (creadas en la Parte 1)
from elevator_interfaces.msg import ElevatorState
from elevator_interfaces.srv import GetStats


class ElevatorMonitorNode(Node):
    """Escucha /elevator/state y ofrece las estadisticas acumuladas en un servicio."""

    def __init__(self) -> None:
        
        super().__init__('elevator_monitor')

        # Cerrojo para evitar que el suscriptor y el servicio lean/escriban a la vez
        self._lock = threading.Lock()

        # Contadores de estadisticas
        self.messages_received = 0   # Total de mensajes recibidos desde que arranca el nodo
        self.trips = 0               # Trayectos completados (moving pasa de True a False)
        self.most_visited_floor = -1 # Planta con mas paradas (-1 si todavia no ha parado nunca)

        # Variables auxiliares internas
        self._max_stops = 0                   # Numero maximo de paradas alcanzado hasta ahora
        self._floor_stops: dict[int, int] = {} # Diccionario {planta: numero_de_paradas}
        self._prev_moving = False             # Guarda si en el mensaje anterior se estaba moviendo

        # Creamos el suscriptor al topic /elevator/state (cola de 10 mensajes)
        # Cada vez que llegue un mensaje, ROS2 llamara a self.state_callback
        self.state_sub = self.create_subscription(
            ElevatorState,
            '/elevator/state',
            self.state_callback,
            10,
        )

        # Creamos el servidor del servicio /elevator/get_stats
        # Cada vez que alguien llame al servicio, ROS2 ejecutara self.get_stats_callback
        self.get_stats_srv = self.create_service(
            GetStats,
            '/elevator/get_stats',
            self.get_stats_callback,
        )

        self.get_logger().info('Nodo elevator_monitor iniciado') # get_logger es un metodo de la clase Node que permite obtener un logger para el nodo. Este logger se utiliza para mostrar mensajes en la consola.

    def state_callback(self, msg: ElevatorState) -> None:
        """Se ejecuta automaticamente cada vez que llega un mensaje de /elevator/state."""
        with self._lock:  # Bloqueamos mientras actualizamos las estadisticas
            # 1. Sumamos 1 al contador total de mensajes recibidos
            self.messages_received += 1

            # 2. Detectamos si acaba de terminar un trayecto:
            # antes se estaba moviendo (self._prev_moving == True) y ahora esta parado (not msg.moving)
            if self._prev_moving and not msg.moving:
                self.trips += 1  # Sumamos 1 trayecto completado

                # Obtenemos la planta actual donde se ha detenido
                floor = int(msg.current_floor)

                # Sumamos 1 parada a esa planta (si no estaba en el diccionario, empieza en 0)
                stops = self._floor_stops.get(floor, 0) + 1
                self._floor_stops[floor] = stops

                # 3. Actualizamos la planta mas visitada:
                # Si es la primera parada (most_visited_floor == -1) o supera estrictamente (>) el maximo,
                # actualizamos. Al usar '>' estricto, si hay empate gana la que llego antes.
                if self.most_visited_floor == -1 or stops > self._max_stops:
                    self._max_stops = stops
                    self.most_visited_floor = floor

            # 4. Guardamos el estado de movimiento actual para compararlo con el siguiente mensaje
            self._prev_moving = bool(msg.moving)

    def get_stats_callback( # Este callback se ejecuta cuando alguien llama al servicio /elevator/get_stats. Se encarga de rellenar la respuesta con las estadisticas acumuladas hasta el momento.
        self,
        request: GetStats.Request, #.Request es la clase que representa la solicitud del servicio GetStats. 
        response: GetStats.Response, #.Response es la clase que representa la respuesta del servicio GetStats.
    ) -> GetStats.Response:
        """Se ejecuta cuando alguien llama al servicio /elevator/get_stats."""
        del request  # La peticion de GetStats esta vacia, no la necesitamos

        # Copiamos las estadisticas actuales en la respuesta de forma segura
        with self._lock:
            response.messages_received = int(self.messages_received)
            response.trips = int(self.trips)
            response.most_visited_floor = int(self.most_visited_floor)

        return response


def main(args=None) -> None:
    rclpy.init(args=args)           # Arranca las comunicaciones de ROS2
    node = ElevatorMonitorNode()    # Crea una instancia de nuestro nodo
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()    #Comprueba si ros2 sigue activo y lo cierra de forma atómica

if __name__ == '__main__':
    main()