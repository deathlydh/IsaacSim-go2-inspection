# Контракт 5: Граница Sim-to-Real (`RobotHAL`)

## 1. Назначение

Все прикладные модули (`mission/`, `backend/`, `cv/`, `frontend/`) общаются с роботом **исключительно** через единый интерфейс `adapters/base.py::RobotHAL`. Замена симулятора на физический Unitree Go2 EDU сводится к переключению адаптера в конфигурации.

## 2. Реализации

1. `adapters/mock_go2.py::MockGo2Adapter` — полностью автономный стенд на карте Factory V2 (плавная кинематика по маршруту 16 станций + южный обход, симуляция LiDAR и движущегося рабочего, генерация реальных кадров щитов через `InstrumentSimulator`, батарея, инъекция всех 10 нештатных сценариев). Используется по умолчанию при запуске в 1 клик без Isaac Sim.
2. `adapters/sim_go2.py::SimGo2Adapter` — подключение к живому Isaac Sim 6.1 (порт `8227`) + ROS 2 Humble Nav2 (`domain 45`) + `BatterySimulator` + `MotionSafetySupervisor`.
3. `adapters/real_go2_edu.py::RealGo2EduAdapter` — перспективный Sim-to-Real каркас для физического **Unitree Go2 EDU** (маппинг на Unitree SDK2 `SportClient` / `ut/sportstate` / `ut/lowstate` / ROS 2 `/api/sport/request`, встроенный независимый watchdog скорости и аппаратный E-STOP, конфиг `robots/real_go2_edu.json`). Валидируется юнит-тестами в dry-run/stub режиме.

## 3. Базовые типы (`adapters/base.py`)

- `RobotPose(x, y, yaw_deg)`
- `RobotTelemetry(pose, vx, vy, wz, connected, localization_ok, localization_cov, battery_pct, charging, docked, voltage_v, estop_active, obstacle_detected, obstacle_distance_m, obstacle_xy, obstacle_wait_elapsed_s, manual_mode, lidar_points, active_path, mode)`
- `NavigationResult(status, final_pose, duration_s, rerouted, error_code, error_message)` — `status ∈ {"reached", "blocked_rerouted", "unreachable", "paused", "cancelled", "estop", "localization_lost", "low_battery", "failed"}`
- `CapturedFrame(image_rgb, width, height, timestamp_utc, source, lighting, pose, station_hint)`

## 4. Строгие границы владения файлами (Swarm)

| Воркер | Каталоги / файлы |
|---|---|
| `scene-artist` | `tools/isaac/build_factory_v2.py`, `tools/isaac/factory_v2_hall.py`, `tools/isaac/factory_v2_extras.py`, `tools/isaac/instrument_models.py`, `tools/isaac/humanoid_actor.py`, `tools/isaac/check_factory_v2.py`, `sim/`, `assets/textures/`, `assets/third_party/`, `scenes/factory_v2.usda`, `scenes/factory_v2_meta.json`, `scenes/textures/v2/`, `sites/factory_v2/site.json`, `sites/factory_v2/evaluation.json`, `reports/scene_v3_preview/`, `tests/test_scene_v3.py` |
| `cv-engineer` | `cv/`, `tests/test_cv_no_truth_leak.py`, `tests/test_cv_pipeline_v3.py`, `reports/cv_v3_eval/` |
| `backend-mission` | `backend/`, `mission/`, `adapters/mock_go2.py`, `launcher.py`, `Go2_Inspection_Start.bat`, `tests/test_backend_api.py`, `tests/test_mission_fsm.py`, `tests/test_faults_10.py` |
| `ui-designer` | `frontend/` |
| `ros-nav-engineer` | `tools/ros/`, `tools/isaac/go2_navigation.py`, `tools/isaac/navigation_session.py`, `tools/isaac/camera_ros_bridge.py`, `adapters/sim_go2.py`, `adapters/real_go2_edu.py`, `adapters/battery_sim.py`, `sites/factory_v2/nav2/`, `robots/real_go2_edu.json`, `tests/test_ros_supervisor.py`, `tests/test_battery_and_hal.py` |
| `qa-integrator` | Слияние в `swarm/product-v3`, `docs/VERIFICATION_MATRIX.md`, `docs/DEMO_RUNBOOK.md`, `docs/SIM_TO_REAL_TRANSFER_GUIDE.md`, `README.md`, `reports/final_verification/` |
