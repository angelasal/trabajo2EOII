# Estado completo del ascensor (publicado en /elevator/state y anidado en GoToFloor.action)
# Referencia: Practica8.pdf Ej. 2, Practica9-2.pdf Ej. 1 y UT9_codigo/my_robot_interfaces/msg/Point2D.msg
int32 current_floor   # Planta mas cercana a la cabina (redondeo de position)
float64 position      # Posicion continua en plantas (ej. 2.5 = entre la 2 y la 3)
int8 direction        # 1 subiendo, -1 bajando, 0 parado
bool moving           # True mientras hay un trayecto en curso
bool door_open        # True si la puerta esta abierta
