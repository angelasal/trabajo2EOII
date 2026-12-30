"""
Cliente de la accion /elevator/go_to_floor (Parte 5).

Referencias del material de la asignatura:
- tema9/UT9_codigo.zip:
    * my_robot_actions/navigate_client.py (ActionClient, timer de un solo disparo
      para cancelar tras un timeout, bucle spin_once con node.done).
    * my_robot_actions/count_until_client.py (diccionario STATUS_NAMES y
      cancel_response_callback comprobando len(response.goals_canceling)).
- tema9/UT9_V2.pdf (diap. 21-24, 35-36 y 47).
- PROYECTO2/Trabajo2.pdf (pags. 10-11: palabras clave obligatorias y formato
  exacto de la ultima linea RESULTADO: ...).

Como usar:
    ros2 run elevator_control call_elevator <target_floor> [cancel_after_seconds]
"""
import sys  # Para leer los argumentos pasados por la linea de comandos

import rclpy  # Libreria principal de ROS2 en Python
from action_msgs.msg import GoalStatus  # Constantes de estado de una accion (SUCCEEDED, CANCELED, ABORTED)
from rclpy.action import ActionClient  # Cliente de acciones en ROS2
from rclpy.executors import ExternalShutdownException  # Excepcion si ROS2 se cierra externamente
from rclpy.node import Node  # Clase base para crear nodos en ROS2
from rclpy.utilities import remove_ros_args  # Limpia argumentos propios de ROS2 (--ros-args)

# Importamos la accion propia definida en la Parte 1
from elevator_interfaces.action import GoToFloor

# Diccionario para traducir el codigo numerico de GoalStatus a texto legible
STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


class ElevatorActionClient(Node):
    """Cliente asincrono que envia objetivos a /elevator/go_to_floor y puede cancelarlos."""

    def __init__(self) -> None:
        # Nombre libre segun el enunciado: usamos elevator_client
        # para que ningun ejecutable coincida con el nombre del nodo que crea.
        super().__init__('elevator_client')

        # Creamos el ActionClient con el mismo tipo y nombre que en ElevatorNode
        self._client = ActionClient(self, GoToFloor, '/elevator/go_to_floor')

        # Variables internas para gestionar el goal y la posible cancelacion
        self._goal_handle = None   # ClientGoalHandle: se guarda cuando el servidor acepta el goal
        self._cancel_timer = None  # Timer de un solo disparo para cancelar tras N segundos
        self._target_floor = None  # Planta destino pedida (para imprimirla al aceptar)
        self._cancel_after = None  # Segundos hasta pedir cancelacion (None = no cancelar)
        self._cancel_sent = False  # Evita enviar la peticion de cancelacion dos veces
        self.done = False          # Cuando pasa a True, el bucle de main() termina solo

    def send_goal(self, target_floor: int, cancel_after: float | None = None) -> None:
        """Espera al servidor y envia de forma asincrona la planta de destino."""
        self._target_floor = int(target_floor)
        self._cancel_after = cancel_after

        # Comprobamos si el servidor de la accion esta disponible
        # Si no responde en 5 s, avisamos y terminamos sin quedarnos bloqueados
        if not self._client.wait_for_server(timeout_sec=5.0):
            print('RECHAZADO el servidor /elevator/go_to_floor no responde', flush=True)
            print('RESULTADO: REJECTED planta=-1 tiempo=0.0', flush=True)
            self.done = True
            return

        # Construimos el mensaje Goal de la accion (solo tiene el campo target_floor)
        goal = GoToFloor.Goal()
        goal.target_floor = self._target_floor

        # Enviamos el goal de forma asincrona (devuelve un Future al instante):
        # - feedback_callback se ejecuta con cada feedback que publique el servidor
        # - goal_response_callback se ejecuta cuando el servidor dice ACCEPT o REJECT
        future = self._client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback,
        )
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future) -> None:
        """Primer Future: recibe si el servidor ha aceptado o rechazado el goal."""
        self._goal_handle = future.result()

        # Si el servidor rechazo el goal (rango invalido, puerta abierta o trayecto en curso),
        # no habra feedback ni resultado: informamos con las palabras clave exactas y salimos
        if not self._goal_handle.accepted:
            print(
                'RECHAZADO el servidor rechazo el goal '
                '(planta fuera de rango, puerta abierta o trayecto en curso)',
                flush=True,
            )
            print('RESULTADO: REJECTED planta=-1 tiempo=0.0', flush=True)
            self.done = True
            return

        # Goal aceptado: informamos por stdout empezando por la palabra clave fija ACEPTADO
        print(f'ACEPTADO destino planta={self._target_floor}', flush=True)

        # Segundo Future encadenado: pedimos el resultado final (llegara cuando acabe el viaje)
        self._goal_handle.get_result_async().add_done_callback(self.result_callback)

        # Si el usuario indico segundos para cancelar, arrancamos la cuenta atras AHORA
        # (cuando el goal ya ha sido aceptado)
        if self._cancel_after is not None:
            if self._cancel_after <= 0.0:
                self._request_cancel()
            else:
                self._cancel_timer = self.create_timer(
                    self._cancel_after,
                    self.timeout_callback,
                )

    def timeout_callback(self) -> None:
        """Callback del timer de un solo disparo: cancela el timer y pide cancelar el goal."""
        # Cancelamos el propio timer para que solo se dispare una vez
        if self._cancel_timer is not None:
            self._cancel_timer.cancel()

        # Si el viaje ya acabo o ya se pidio cancelar, no hacemos nada
        if self.done or self._cancel_sent:
            return

        self._request_cancel()

    def _request_cancel(self) -> None:
        """Envia la peticion asincrona de cancelacion al servidor."""
        self._cancel_sent = True
        print(f'CANCELANDO trayecto tras {self._cancel_after:.1f} s', flush=True)

        # cancel_goal_async llama al servicio interno cancel_goal y devuelve un Future
        cancel_future = self._goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(self.cancel_response_callback)

    def cancel_response_callback(self, future) -> None:
        """Recibe si el servidor acepto o rechazo la peticion de cancelacion."""
        if self.done:
            return

        # CancelGoal.Response: si goals_canceling no esta vacia, el servidor acepto cancelar
        response = future.result()
        if len(response.goals_canceling) > 0:
            print('CANCELACION ACEPTADA por el servidor', flush=True)
        else:
            print(
                'CANCELACION RECHAZADA por el servidor (o el trayecto ya habia terminado)',
                flush=True,
            )

    def feedback_callback(self, feedback_msg) -> None:
        """Se ejecuta con cada feedback enviado por el servidor durante el trayecto."""
        if self.done:
            return

        # Quitamos el envoltorio FeedbackMessage para acceder a GoToFloor.Feedback
        fb = feedback_msg.feedback
        print(
            f'FEEDBACK posicion={fb.state.position:.2f} '
            f'planta_actual={fb.state.current_floor} '
            f'faltan={fb.remaining:.2f}',
            flush=True,
        )

    def result_callback(self, future) -> None:
        """Segundo Future: recibe el estado final y el GoToFloor.Result al terminar el viaje."""
        # Si quedaba algun timer de cancelacion activo (p. ej. el viaje acabo antes), lo paramos
        if self._cancel_timer is not None:
            self._cancel_timer.cancel()

        if self.done:
            return

        status = future.result().status
        result = future.result().result
        status_name = STATUS_NAMES.get(status, 'ABORTED')

        # RESULTADO: <ESTADO> planta=<final_floor> tiempo=<elapsed_time con 1 decimal>
        print(
            f'RESULTADO: {status_name} planta={result.final_floor} '
            f'tiempo={result.elapsed_time:.1f}',
            flush=True,
        )
        self.done = True


def main(args=None) -> None:
    # Eliminamos posibles argumentos propios de ROS2 (--ros-args ...) antes de leer sys.argv
    user_args = remove_ros_args(args=sys.argv)[1:]

    # Validamos que se haya pasado al menos la planta destino y, opcionalmente, los segundos
    if len(user_args) < 1 or len(user_args) > 2:
        print(
            'RECHAZADO argumentos invalidos '
            '(uso: call_elevator <planta> [segundos_cancelacion])',
            flush=True,
        )
        print('RESULTADO: REJECTED planta=-1 tiempo=0.0', flush=True)
        return

    try:
        target_floor = int(user_args[0])
        cancel_after = float(user_args[1]) if len(user_args) == 2 else None
    except ValueError:
        print(
            'RECHAZADO los argumentos deben ser numericos '
            '(planta entera y segundos real opcional)',
            flush=True,
        )
        print('RESULTADO: REJECTED planta=-1 tiempo=0.0', flush=True)
        return

    # Arranque del nodo y bucle hasta que node.done pase a True
    rclpy.init(args=args)
    node = ElevatorActionClient()
    node.send_goal(target_floor, cancel_after)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
