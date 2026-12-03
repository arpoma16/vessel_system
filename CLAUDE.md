# vessel_system

Paquete ROS 2 (`ament_python`) con **guiado, navegación y control** (GNC) de los vehículos
simulados: barcos de superficie, dron X500 y submarino. El mundo, los modelos y los sensores
viven en el repo hermano `asv_simulator`. Los dos solo se comunican por topics ROS 2, así que
este código no importa nada del simulador.

- Entorno: ROS 2 Humble, dentro del contenedor `uvs_system` (ver `uvs_system_docker`).
  Se compila en el overlay `/root/usv_ws`. También compila y arranca en el host con ROS 2 Jazzy
  (comprobado el 2026-12-03); ahí depende de `muav_gcs_interfaces` además de `std_srvs`.
- Este clon es un **fork** de `gianmariacaprioli/vessel_system`. Ver "Sincronizar con el repo principal".

## Ejecutables (`setup.py`, `ros2 run vessel_system <nombre>`)

| Ejecutable | Función | Alias antiguos (siguen funcionando) |
|---|---|---|
| `usv_path_manager` | Barcos: waypoints -> objetivo activo (`target_waypoint`) con `path_mode:=waypoint`, o seguimiento continuo con `path_mode:=continuous_path` | `waypoint_manager_node`, `surface_path_follower` |
| `usv_controller` | Fuerza de avance y momento de guiñada (`commanded_wrench`) | `controller_node` |
| `usv_motor_mixer` | Reparte el wrench entre los dos motores, con límites | `motor_mixer` |
| `uav_controller` | Dron X500: habilitación, despegue (con cubierta) y waypoints | `x500wp_manager`, `deck_takeoff` |
| `uuv_controller` | Submarino BlueROV2 Heavy | |
| `teleop_wasd` | Manejo manual por teclado | |
| `test_driver`, `check_sonar_sensor`, `gps_velocity`, `pose_to_tf` | Pruebas y diagnóstico | |

Upstream renombró estos archivos sin `git mv` (commit `a19d061`): `waypoint_manager_node.py` y
`surface_path_follower.py` quedaron fusionados en `usv_path_manager.py`, y su historial anterior
solo se ve con `git log -- vessel_system/waypoint_manager_node.py`. El mapa completo está en
`INCONGRUENCIAS.md` (sección 0, carpeta padre).

Cadena de superficie mínima: `usv_path_manager` -> `usv_controller` -> `usv_motor_mixer`.
Los parámetros por barco (ganancias, empuje, `use_gps`...) están en `vessel_system/surface_models.py`.

## Home por GPS e interfaz con la GCS (cambios propios)

- **Home:** cada robot toma su origen geodésico de **su propio primer fix GPS** (`GpsHome` en
  `gps_waypoints.py`), no de un origen escrito en el código ni del YAML. Las rutas se leen en
  lat/lon (`load_route`) y pasan a metros locales cuando el home está capturado. La odometría de
  Gazebo está en el marco del mundo, así que el home guarda también la odometría de ese instante.
- **Misión por servicio** (Nautilus, tug_boat, X500 y UUV): `/<ns>/offboard/mission_load`
  (`muav_gcs_interfaces/LoadMission`) y `/<ns>/offboard/mission/start_stop` (`std_srvs/SetBool`).
  Se rechaza cargar con una misión en marcha, sin home o con waypoints vacíos o no válidos (el X500
  exige altura >= 1 m y el UUV altura <= 0, negativa = profundidad). El home se captura cuando ya
  hay **un fix GPS y una odometría**; hasta entonces no se acepta ninguna misión.
- **Rumbo:** `/<ns>/heading` (`Float64`, grados, 0 = norte, 90 = este).
- **`auto_start`** (por defecto `true`): arranca la ruta del YAML o de `waypoints_xy` al lanzar. Con
  `false`, el robot espera una misión de la GCS.
- **Barcos:** `usv_path_manager` publica `/<ns>/hold` mientras no hay misión en marcha y
  `usv_controller` frena en vez de seguir hacia el último punto. Los campos `yaw`, `vel_max`... de
  `LoadMission` se ignoran hoy.

## Lanzamiento

- `launch/surface_control.launch.py`: `usv_controller` + `usv_motor_mixer` por barco, en su namespace.
- `launch/*_inspection.launch.py`, `*_fleet.launch.py`, `windturbine_takeoff.launch.py`: misiones.
- `start_usv_tmux.sh`: sesión tmux completa (simulador + controladores). Ejecuta `--help`
  para ver las opciones; sus flags han cambiado con los renombres de upstream. **Aquí no se
  usa: queda solo como referencia y no se mantiene.** Todavía lanza `waypoint_manager_node` y cita
  `x500wp_manager`, que funcionan por los alias.
- Rutas GPS de las misiones: `config/waypoints/*.yaml` (`waypoint_file:=...`). Los nodos ya **no
  leen** el `origin:` del YAML (usan el home de su GPS), pero la ruta debe estar en las mismas
  coordenadas que `spherical_coordinates` del mundo. Detalles en `config/waypoints/README.md` (en italiano).

## Convenciones

- Cada vehículo tiene una **entidad** de Gazebo y un **namespace** ROS. El Nautilus es la
  excepción: entidad `nautilus_vessel`, namespace `nautilus` (`model_namespace()` en `surface_models.py`).
- `vessel_v2` se renombró a `tug_boat` en upstream. Ya no existe ese nombre.
- Usa siempre `use_sim_time:=true`: mezclar reloj de pared y simulado invalida timers y filtros.
- **Un solo origen de comandos por actuador.** `teleop_wasd`, `test_driver` y `usv_motor_mixer`
  publican en los mismos topics de motor: para manejar a mano, para antes la cadena autónoma.
- Antes de afirmar un nombre de topic, compruébalo con `ros2 topic list` o leyendo el código:
  han cambiado varias veces.

## Al editar

- Tests de estilo en `test/` (flake8, pep257, copyright). La imagen compila con `-DBUILD_TESTING=OFF`,
  así que **no se ejecutan solos**: lánzalos a mano si importa.
- Un ejecutable nuevo se añade en `setup.py` (`console_scripts`) **y requiere recompilar**
  aunque uses `--symlink-install`. Editar un `.py` existente no.
- Commits en formato convencional (`feat(...)`, `fix(...)`...), sin atribución de IA.
- `work` lleva cambios propios sobre `upstream/main`: el home por GPS y la interfaz con la GCS
  (sección de arriba). Al sincronizar, los conflictos suelen caer en `uav_controller.py`,
  `usv_controller.py` y `usv_path_manager.py`.

## Ramas y sincronización

Es un fork con rama de trabajo `work`. El flujo para traer lo nuevo de Gianmaria es personal y
vive fuera del repo, en el `CLAUDE.md` de la carpeta padre (`workspace/`).
