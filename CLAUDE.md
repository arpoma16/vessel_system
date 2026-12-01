# vessel_system

Paquete ROS 2 (`ament_python`) con **guiado, navegación y control** (GNC) de los vehículos
simulados: barcos de superficie, dron X500 y submarino. El mundo, los modelos y los sensores
viven en el repo hermano `asv_simulator`. Los dos solo se comunican por topics ROS 2, así que
este código no importa nada del simulador.

- Entorno: ROS 2 Humble, dentro del contenedor `uvs_system` (ver `uvs_system_docker`).
  Se compila en el overlay `/root/usv_ws`.
- Este clon es un **fork** de `gianmariacaprioli/vessel_system`. Ver "Sincronizar con el repo principal".

## Ejecutables (`setup.py`, `ros2 run vessel_system <nombre>`)

| Ejecutable | Función |
|---|---|
| `waypoint_manager_node` | Lista de waypoints -> objetivo activo (`target_waypoint`) |
| `controller_node` | Fuerza de avance y momento de guiñada (`commanded_wrench`) |
| `motor_mixer` | Reparte el wrench entre los dos motores, con límites |
| `surface_path_follower` | Seguimiento de trayectoria de superficie |
| `x500wp_manager`, `deck_takeoff` | Dron: habilitación, despegue y waypoints |
| `uuv_controller` | Submarino BlueROV2 Heavy |
| `teleop_wasd` | Manejo manual por teclado |
| `test_driver`, `check_sonar_sensor`, `gps_velocity`, `pose_to_tf` | Pruebas y diagnóstico |

Cadena de superficie mínima: `waypoint_manager_node` -> `controller_node` -> `motor_mixer`.
Los parámetros por barco (ganancias, empuje, `use_gps`...) están en `vessel_system/surface_models.py`.

## Lanzamiento

- `launch/surface_control.launch.py`: `controller_node` + `motor_mixer` por barco, en su namespace.
- `launch/*_inspection.launch.py`, `*_fleet.launch.py`, `windturbine_takeoff.launch.py`: misiones.
- `start_usv_tmux.sh`: sesión tmux completa (simulador + controladores). Ejecuta `--help`
  para ver las opciones; sus flags han cambiado con los renombres de upstream.
- Rutas GPS de las misiones: `config/waypoints/*.yaml` (`waypoint_file:=...`). El origen del YAML
  debe coincidir con `spherical_coordinates` del mundo. Detalles en `config/waypoints/README.md` (en italiano).

## Convenciones

- Cada vehículo tiene una **entidad** de Gazebo y un **namespace** ROS. El Nautilus es la
  excepción: entidad `nautilus_vessel`, namespace `nautilus` (`model_namespace()` en `surface_models.py`).
- `vessel_v2` se renombró a `tug_boat` en upstream. Ya no existe ese nombre.
- Usa siempre `use_sim_time:=true`: mezclar reloj de pared y simulado invalida timers y filtros.
- **Un solo origen de comandos por actuador.** `teleop_wasd`, `test_driver` y `motor_mixer`
  publican en los mismos topics de motor: para manejar a mano, para antes la cadena autónoma.
- Antes de afirmar un nombre de topic, compruébalo con `ros2 topic list` o leyendo el código:
  han cambiado varias veces.

## Al editar

- Tests de estilo en `test/` (flake8, pep257, copyright). La imagen compila con `-DBUILD_TESTING=OFF`,
  así que **no se ejecutan solos**: lánzalos a mano si importa.
- Un ejecutable nuevo se añade en `setup.py` (`console_scripts`) **y requiere recompilar**
  aunque uses `--symlink-install`. Editar un `.py` existente no.
- Commits en formato convencional (`feat(...)`, `fix(...)`...), sin atribución de IA.
- Este repo no tiene cambios propios todavía (`work` coincide con `upstream/main`).

## Ramas y sincronización

Es un fork con rama de trabajo `work`. El flujo para traer lo nuevo de Gianmaria es personal y
vive fuera del repo, en el `CLAUDE.md` de la carpeta padre (`workspace/`).
