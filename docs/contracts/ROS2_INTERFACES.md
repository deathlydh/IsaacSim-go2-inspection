# Контракт 4: Интерфейсы ROS 2 Humble, Nav2 Factory V2 и Контроль движения

## 1. Домены и транспорт

- **V1 (`factory_hall`, НЕ ЛОМАТЬ)**: Isaac Kit `ROS_DOMAIN_ID=42` ↔ WSL2 `42` (live) / `43` (replay). По умолчанию `go2_nav2.launch.py` и `go2_nav2.sh` сохраняют совместимость с `--site factory_hall`.
- **V2/V3 (`factory_v2`)**: Isaac Kit `ROS_DOMAIN_ID=44` ↔ WSL2 `ROS_DOMAIN_ID=45` через `tools/ros/wsl_go2_relay.py` и FastDDS UDP профиль `tools/ros/go2_fastdds_udp.xml`.
- Исходный проверенный rosbag для построения SLAM-карты Factory V2:
  - Windows: `D:\go2-inspection-factory-v2\reports\factory_v2\polished_verification\rosbag`
  - WSL2: `/mnt/d/go2-inspection-factory-v2/reports/factory_v2/polished_verification/rosbag`
- Выходные артефакты SLAM и калибровки Factory V2:
  - `sites/factory_v2/nav2/factory_v2.pgm`
  - `sites/factory_v2/nav2/factory_v2.yaml`
  - `sites/factory_v2/nav2/nav2_calibration.json` (отдельный файл, чтобы не пересекаться с генератором `sites/factory_v2/site.json`; содержит преобразование `world ↔ map`, позу дока и все 16 откалиброванных стоп-поз в `map`).

## 2. Топики ROS 2

| Топик | Тип сообщения | Направление | QoS | Назначение |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Isaac → WSL2 | BestEffort, KeepLast(5) | Планарный LiDAR Go2 (`lidar_link`) |
| `/odom` | `nav_msgs/msg/Odometry` | Isaac → WSL2 | Reliable, KeepLast(10) | Одометрия робота |
| `/tf` | `tf2_msgs/msg/TFMessage` | Isaac/AMCL → WSL2 | Reliable, KeepLast(50) | `map → odom → base_link → lidar_link` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Isaac → WSL2 | TransientLocal | Статические крепления сенсоров |
| `/clock` | `rosgraph_msgs/msg/Clock` | Isaac → WSL2 | BestEffort | Симуляционное время (`use_sim_time:=true`) |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_server`/`slam_toolbox` | TransientLocal | 2D карта занятости |
| `/go2/nav2_cmd_vel` | `geometry_msgs/msg/Twist` | Nav2 Controller → Supervisor | Reliable | Команда скорости от Nav2 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Supervisor → Relay → Isaac | Reliable | Проверенная безопасная команда скорости |
| `/camera/front/image_raw` | `sensor_msgs/msg/Image` | Isaac → WSL2/Backend | BestEffort, KeepLast(2) | RGB8 фронт. камера Go2 (`1280×720`) |
| `/camera/front/camera_info` | `sensor_msgs/msg/CameraInfo` | Isaac → WSL2/Backend | BestEffort, KeepLast(2) | Матрица интринсиков камеры |
| `/go2/battery_state` | `sensor_msgs/msg/BatteryState` | BatterySim / Adapter | Reliable | Уровень заряда, напряжение, статус зарядки |
| `/go2/dock_state` | `std_msgs/msg/String` (JSON) | Adapter | Reliable | `{docked, charging, dock_xy, distance_m}` |
| `/go2/safety_state` | `std_msgs/msg/String` (JSON) | Supervisor | Reliable | `{estop, state, obstacle_distance_m, wait_elapsed_s, localization_ok, localization_cov}` |
| `/go2/dynamic_obstacle` | `std_msgs/msg/String` (JSON) | Supervisor | Reliable | `{detected, distance_m, bearing_rad, wait_elapsed_s, reroute_requested}` |

## 3. Actions и Services

- Action `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) — перемещение к станции или к доку.
- Action `/navigate_through_poses` (`nav2_msgs/action/NavigateThroughPoses`) — обход сегмента маршрута.
- Service `/go2/safe_stop` (`std_srvs/srv/SetBool`) — включение/сброс E-STOP.
- Service `/go2/clear_costmaps` (`nav2_msgs/srv/ClearEntireCostmap`) — очистка локальной/глобальной карты при перепланировании.

## 4. Контракт `ObstacleSupervisor` (`tools/ros/obstacle_supervisor.py`)

Чистая логика супервизора выделена в тестируемый класс `MotionSafetySupervisor` (работает без ROS-рантайма в `unittest`, а ROS-нода оборачивает его):
- **Динамическое препятствие (ТЗ §7)**:
  - Сектор обзора вперёд: `±35°` от курса, диапазон дистанций LiDAR `0.15..6.0 m`.
  - Порог безопасной остановки: **`stop_distance_m = 1.0`** (плюс запас торможения `0.15 m` → начинает гасить скорость на `1.15 m`, гарантированно держит `v = 0` при `d <= 1.0 m`!).
  - При срабатывании: обнуляет `/cmd_vel`, переводит статус в `waiting_for_clear_path`, запускает монотонный таймер `wait_elapsed_s`.
  - Если путь освобождается (`d > 1.35 m` в течение `1.0 s`) раньше `10.0 s` → разрешает продолжение (`clear`).
  - При достижении **`wait_elapsed_s >= 10.0 s`** → выставляет `reroute_requested = True` (триггер перепланирования в обход через южный коридор `bypass`) и логирует событие.
- **Потеря локализации (ТЗ §7, §12)**:
  - Контроль следа ковариации AMCL (`cov_xx + cov_yy > 0.65` или `cov_yaw > 0.35`) и разрыва TF (`tf_age_s > 2.0`).
  - Немедленно обнуляет `/cmd_vel`, инициирует до `max_localization_retries` (`3`) попыток восстановления → при неудаче выставляет `intervention_required = True`.
- **Независимый Watchdog**: отсутствие свежих команд скорости (`> 0.6 s`) или активный `estop` гарантированно выдаёт нулевой `Twist`.
