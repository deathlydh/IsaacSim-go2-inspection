# Контракт 2: Единая БД (SQLite WAL), REST API и WebSocket

## 1. Архитектура хранения (ТЗ §9)

- СУБД: **SQLite 3** в режиме `PRAGMA journal_mode=WAL; PRAGMA foreign_keys=ON;` по пути `data/inspection.db`.
- Медиахранилище: `data/media/raw/` и `data/media/annotated/`.
- Единый слой доступа: `backend/database.py` (`DataService`). Прямые запросы из ROS-узлов, `cv/` и `mission/` запрещены — все записи идут через `DataService` / API.
- Идемпотентность: таблицы `measurements` и `events` имеют уникальный ключ `client_event_id` (`TEXT UNIQUE`) — повторная отправка из `Outbox` после обрыва связи возвращает существующую запись без дубликатов.

## 2. Схема таблиц (все сущности ТЗ §9.1 и поля §9.2)

1. `users`: `id`, `username` UNIQUE, `display_name`, `role` (`operator`|`admin`), `is_active`, `created_at`
2. `maps`: `id`, `site_id`, `name`, `yaml_path`, `pgm_path`, `resolution_m`, `origin_x`, `origin_y`, `width_px`, `height_px`, `is_active`, `created_at`
3. `routes`: `id`, `map_id` FK, `name`, `description`, `is_default`, `created_by`, `created_at`, `updated_at`
4. `stations`: `id` PK (`R01..V04`), `site_id`, `zone`, `zone_label`, `mount`, `tag_id`, `face_x`, `face_y`, `face_z`, `stop_x`, `stop_y`, `stop_yaw_deg`, `approach_x`, `approach_y`
5. `instruments`: `id` PK (`R01T..V04C`), `station_id` FK, `kind`, `display_kind`, `unit`, `required`, `scale_min`, `scale_max`, `nominal_u_m`, `nominal_v_m`
6. `waypoints`: `id`, `route_id` FK, `station_id` FK, `order_index`, `x`, `y`, `yaw_deg`, `camera_pitch_deg`, `camera_yaw_deg`, `expected_instruments_json`, `max_retries`, `settle_time_s`, `enabled`
7. `threshold_configs`: `instrument_type` PK, `unit`, `norm_min`, `norm_max`, `warn_min`, `warn_max`, `alarm_low`, `alarm_high`, `updated_at`, `updated_by`
8. `system_settings`: `key` PK, `value_json`, `updated_at`, `updated_by`
9. `missions`: `id`, `route_id` FK, `name`, `status` (14 состояний), `adapter_mode`, `scenario_name`, `seed`, `started_by`, `created_at`, `started_at`, `finished_at`, `current_waypoint_index`, `completed_stations`, `skipped_stations`, `unreachable_stations`, `summary_json`
10. `mission_attempts`: `id`, `mission_id` FK, `station_id` FK, `waypoint_id`, `attempt_no`, `status`, `robot_x`, `robot_y`, `robot_yaw_deg`, `started_at`, `finished_at`, `error_code`, `error_message`
11. `images`: `id`, `mission_id` FK, `station_id` FK, `attempt_no`, `raw_path`, `annotated_path`, `width`, `height`, `source`, `lighting`, `captured_at`
12. `measurements` (все поля ТЗ §9.2):
    - `id`, `client_event_id` UNIQUE, `mission_id` FK, `route_id` FK, `waypoint_id`, `station_id` FK, `instrument_id` FK, `instrument_type`, `recognized_value` (NULL при ошибке), `truth_value` (симуляционный эталон), `unit`, `measured_at`, `robot_x`, `robot_y`, `robot_yaw_deg`, `confidence`, `abs_error`, `read_status`, `threshold_status`, `bbox_json`, `image_id` FK, `raw_image_url`, `annotated_image_url`, `attempt_no`, `error_text`, `operator_review_status` (`pending`|`confirmed`|`flagged`), `operator_note`, `reviewed_by`, `reviewed_at`
13. `events`: `id`, `client_event_id` UNIQUE, `mission_id`, `station_id`, `category`, `severity`, `code`, `message`, `payload_json`, `actor`, `created_at`

## 3. REST API (`/api/v1`)

### 3.1. Управление системой (Zero-CLI)
- `GET /api/v1/system/status` →
  ```json
  {
    "backend": {"ok": true, "version": "3.0.0"},
    "cv": {"ok": true, "engine": "apriltag_opencv", "avg_ms": 24.0},
    "isaac_sim": {"connected": false, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
    "ros2_nav2": {"wsl_available": true, "relay_running": false, "nav2_running": false, "domain_wsl": 45},
    "active_mode": "mock",
    "robot_connected": true,
    "ui_link_up": true,
    "outbox_pending": 0,
    "db_ok": true,
    "active_user": {"id": 1, "username": "operator", "display_name": "Оператор смены", "role": "operator"}
  }
  ```
- `POST /api/v1/system/mode` — тело `{"mode": "mock" | "isaac" | "real_go2_edu"}`
- `POST /api/v1/system/isaac/probe` — проверка подключения к Isaac Sim (порт 8227)
- `POST /api/v1/system/ros2/start` / `POST /api/v1/system/ros2/stop` — фоновое управление WSL2 relay + Nav2

### 3.2. Карта, станции, приборы и маршруты
- `GET /api/v1/map` — геометрия цеха 34×22 м, 4 зоны, препятствия, док `[-12.0, -8.3]`, маршруты `primary`/`bypass`, 16 станций, URL SLAM-карты `/api/v1/map/slam.png` (если доступна).
- `GET /api/v1/stations` — список 16 станций с приборами и последним статусом по каждой станции.
- `GET /api/v1/instruments` — список 64 (+8) приборов с последним измерением.
- `GET /api/v1/instruments/{instrument_id}/history?limit=100` — история показаний, пороги, кадры и статусы.
- `GET /api/v1/routes` — список маршрутов и контрольных точек (`waypoints`).
- `PUT /api/v1/routes/{route_id}/waypoints` — сохранение порядка точек, поз камеры, ожидаемых приборов, `max_retries`, `settle_time_s`, `enabled`.

### 3.3. Миссии и управление роботом
- `GET /api/v1/missions` — список всех миссий (сортировка от новых к старым).
- `GET /api/v1/missions/{mission_id}` — полная карточка миссии и попыток.
- `POST /api/v1/missions` — тело `{"route_id": 1, "name": "...", "scenario": "full_normal", "seed": 101, "auto_start": true}`.
- `POST /api/v1/missions/{mission_id}/start`
- `POST /api/v1/missions/{mission_id}/pause`
- `POST /api/v1/missions/{mission_id}/resume`
- `POST /api/v1/missions/{mission_id}/cancel`
- `POST /api/v1/missions/{mission_id}/safe-stop` (также `POST /api/v1/robot/safe-stop` работает всегда, даже без активной миссии!)
- `POST /api/v1/robot/clear-estop`
- `POST /api/v1/missions/{mission_id}/return-to-charge`
- `POST /api/v1/missions/{mission_id}/resolve-intervention` — тело `{"action": "retry" | "skip_station" | "resume"}`
- `POST /api/v1/robot/teleop` — тело `{"vx": 0.4, "vy": 0.0, "wz": 0.0, "duration_s": 0.35}`

### 3.4. Результаты, события и камера
- `GET /api/v1/measurements` — query-фильтры: `mission_id`, `zone`, `station_id`, `instrument_type`, `threshold_status`, `read_status`, `review_status`, `limit`.
- `PATCH /api/v1/measurements/{measurement_id}/review` — тело `{"status": "confirmed" | "flagged", "note": "..."}`.
- `GET /api/v1/events` — query-фильтры: `mission_id`, `category`, `severity`, `limit`.
- `GET /api/v1/media/{subpath:path}` — выдача исходных и размеченных кадров PNG.
- `GET /api/v1/camera/stream?overlay=1` — MJPEG-поток с камеры робота.
- `GET /api/v1/camera/latest.jpg?overlay=1` — последний JPEG-кадр.

### 3.5. Отчёты (ТЗ §11)
- `GET /api/v1/reports/mission/{mission_id}` — Отчёт о выполнении миссии (§11.1): время старта/финиша, маршрут, итог, списки пройденных/пропущенных/недоступных точек, остановки, перепланирования, вмешательства оператора, ошибки по подсистемам (навигация, CV, БД, связь).
- `GET /api/v1/reports/inspection/{mission_id}` — Отчёт об инспекции (§11.2): сводка + результаты по станциям и 64 приборам, список отклонений и непрочитанных, ссылки на фото, сравнение с предыдущим обходом (`previous_value`, `delta`, `trend`), статус проверки оператором.
- `GET /api/v1/reports/mission/{mission_id}/pdf` (Content-Type: `application/pdf`)
- `GET /api/v1/reports/mission/{mission_id}/csv` (Content-Type: `text/csv; charset=utf-8`)
- `GET /api/v1/reports/inspection/{mission_id}/pdf` (Content-Type: `application/pdf`)
- `GET /api/v1/reports/inspection/{mission_id}/csv` (Content-Type: `text/csv; charset=utf-8`)

### 3.6. Настройки, пороги и пользователи
- `GET /api/v1/settings` / `PUT /api/v1/settings`
- `GET /api/v1/thresholds` / `PUT /api/v1/thresholds/{instrument_type}`
- `GET /api/v1/users` / `POST /api/v1/users` / `POST /api/v1/auth/switch` (`{"username": "..."}`)

### 3.7. Панель «Демонстрация в 1 клик»
- `GET /api/v1/demo/scenarios` — метаданные всех 10 демонстрационных сценариев (id, title, subtitle, category, expected_behavior).
- `POST /api/v1/demo/trigger` — тело `{"scenario": "<id>"}`. Поддерживаемые `<id>`:
  - `full_normal` — Полный штатный обход (16 станций, ускоренный темп для показа)
  - `gas_leak_overheat` — Утечка газа и перегрев (отклонения warn/alarm)
  - `glare_challenging` — Сложный свет и блик (честный Quality Gate → `unreadable`)
  - `human_obstacle` — Рабочий на пути (остановка ≥ 1 м, таймер 10 с, объезд)
  - `low_battery_charge` — Низкий заряд 18% → возврат на док → зарядка → продолжение
  - `comms_drop` — Обрыв связи с пультом → автономная работа + Outbox → досылка без дублей
  - `db_write_error` — Ошибка записи в БД → буферизация и восстановление
  - `localization_lost` — Потеря локализации → 3 попытки recovery → `intervention_required`
  - `occluded_instrument` — Закрытый / снятый прибор (`occluded` / `missing` → `unreadable` / `not_found`)
  - `unreachable_station` — Временно недоступная точка (`unreachable` → пропуск с замечанием)
  - `estop` — Аварийная безопасная остановка (E-STOP)
- `POST /api/v1/demo/reset` — сброс активных инъекций неисправностей.

## 4. WebSocket протоколы

### `WS /ws/telemetry` (~10 Гц)
```json
{
  "ts": "2026-12-08T10:30:00.123Z",
  "mission_id": 3,
  "mission_state": "running",
  "mission_state_ru": "Выполняется",
  "progress": {
    "completed": 5,
    "total": 16,
    "current_station_id": "E02",
    "current_step": "capture_and_analyze"
  },
  "robot": {
    "x": -6.5, "y": 7.12, "yaw_deg": 90.0,
    "vx": 0.42, "vy": 0.0, "wz": 0.0,
    "connected": true, "localization_ok": true,
    "localization_cov": 0.02, "manual_mode": false
  },
  "battery": {
    "pct": 78.4, "charging": false, "docked": false,
    "voltage_v": 31.2, "remaining_min": 42,
    "dock_xy": [-12.0, -8.3]
  },
  "safety": {
    "estop_active": false,
    "obstacle_detected": false,
    "obstacle_distance_m": null,
    "obstacle_wait_elapsed_s": 0.0,
    "obstacle_wait_limit_s": 10.0,
    "obstacle_xy": null,
    "rerouting": false
  },
  "comms": {"ui_link_up": true, "outbox_pending": 0},
  "lidar_points": [[-6.5, 9.2], [-8.0, 7.0]],
  "active_path": [[-6.5, 7.12], [-6.5, 7.12], [-3.9, 7.12]],
  "last_station_analysis": {
    "station_id": "E01",
    "captured_at": "2026-12-08T10:29:54Z",
    "raw_image_url": "/api/v1/media/raw/m3_E01_1.png",
    "annotated_image_url": "/api/v1/media/annotated/m3_E01_1.png",
    "readings": []
  }
}
```

### `WS /ws/events`
Каждое сохранённое событие пушится JSON-объектом:
`{"id": 42, "mission_id": 3, "station_id": "P01", "category": "obstacle", "severity": "warning", "code": "DYNAMIC_OBSTACLE_STOP", "message": "...", "actor": "system", "created_at": "..."}`.
