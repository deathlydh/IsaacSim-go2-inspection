# Автономный инспекционный комплекс Unitree Go2 EDU (Product V3.1 «Живой цех»)

Промышленная система автономного обхода и контроля КИП на базе четвероногого робота **Unitree Go2 EDU**: цифровой двойник цеха №2 (**Factory V2/V3.1**, NVIDIA Isaac Sim 6.1 / OpenUSD) с инспекционными щитами на эргономичной высоте оператора (**`1.28 м`**), **PTZ-камерой на спине робота** (`mount="ptz_mast"`, `z ≈ 0.58 м`, наклон `+20°` по ТЗ §4), **живой рандомизацией показаний в 3D без перезагрузки сцены** и **шагающим рабочим NVIDIA**, навигацией **ROS 2 Humble Nav2** (WSL2), детерминированным компьютерным зрением (**AprilTag `tag36h11` + OpenCV + Quality Gate** без утечки эталона), единым хранилищем **SQLite 3 WAL**, автоматическими **PDF/CSV-отчётами** и веб-пультом оператора уровня промышленной SCADA с запуском **в 1 клик без командной строки (Zero-CLI)**.

![Веб-пульт оператора — Главный экран «Обзор»](reports/final_verification/ui_01_overview.png)

---

## Быстрый запуск в 1 клик (Zero-CLI)

Предсобранный веб-интерфейс (`frontend/dist`) уже развёрнут в репозитории. Для запуска комплекса:

1. Дважды кликните **`Go2_Inspection_Start.bat`** в корне проекта `D:\go2-inspection` (или выполните `python launcher.py`).
2. Локальный сервер поднимется на **`http://localhost:8000`**, автоматически создаст и заполнит БД SQLite WAL (16 станций `R01..V04`, 64 обязательных + 8 дополнительных приборов, 2 исторических прогона с реальными CV-кадрами) и сам откроет веб-пульт в браузере.
3. Из верхней панели пульта можно в 1 клик запустить демонстрационные сценарии (**«Демо-сценарии»**), проверить живой **NVIDIA Isaac Sim** (порт `8227`), запустить/остановить стек **ROS 2 Nav2** в WSL2 или переключить профиль адаптера (`Стенд (Mock)` / `Isaac Sim 6.1` / `Unitree Go2 EDU`).

> **Полная сохранность V1**: Оригинальная ветка `main` (`a49c94a`) и файлы демо V1 (`start_factory.bat`, `sites/factory_hall/`, `run_demo.bat`) **не модифицированы** и продолжают работать независимо.

---

## Ключевые возможности Product V3.1 («Живой цех»)

### 1. Реалистичный цифровой двойник цеха (NVIDIA Isaac Sim 6.1 + OpenUSD)
- **4 технологические зоны (`34×22 м`)**: **Приёмка (`R01..R04`)**, **Электрощитовая (`E01..E04`)**, **Водоподготовка (`P01..P04`)**, **Вентиляция и воздух (`V01..V04`)**.
- **Щиты КИП на промышленной высоте оператора (`FACE_Z = 1.28 м`)**: все 16 щитов подняты на уровень груди/глаз человека (`z = 0.80..1.76 м`) на прочных напольных стальных опорах с кабельными вводами и локальными антибликовыми светильниками на `z = 2.10 м`; шкафы MCC (`2.95 м`), мост водоподготовки и установки AHU/FILTER/COMPRESSOR (`3.25 м`) перекомпонованы с нулевыми пересечениями. **XY-координаты всех 16 остановок, коридоры (`≥ 0.38 м`) и SLAM-карта Nav2 сохранены на 100% инвариантно**.
- **PTZ-камера инспекции на спине Unitree Go2 EDU (ТЗ §4)**: крепление `mount="ptz_mast"` (`/World/Robot/base/ptz_mast`, визуальная 3D-мачта + 2-осевой PTZ-модуль без коллайдеров и массы, объектив `z ≈ 0.58 м`, наклон вверх `pitch = +20.0°` для точного кадрирования щитов `1.28 м` с дистанции `~2.0 м`). Режим `mount="front"` полностью сохранён для V1 (`start_factory.bat`).
- **Живое управление 3D-сценой без перезагрузки (`tools/isaac/live_scene_controller.py`)**:
  - `POST /api/v1/system/isaac/sync-instruments` (`apply_readings_live`): мгновенно поворачивает все 16 стрелок аналоговых термометров (`NeedlePivot`) и перерисовывает 48 OLED-экранов (`scenes/textures/v2/live/`) прямо на работающей USD-сцене.
  - `POST /api/v1/system/isaac/worker` (`start_worker_patrol` / `stop_worker_patrol`): запускает и паркует живую циклическую ходьбу фотореалистичного рабочего NVIDIA (`male_adult_construction_01_new.usd`, 50-суставная SLERP-анимация `Walk`/`Idle`, без T-позы) через северный проход.
  - `GET /api/v1/system/isaac/status`: статус подключения `8227`, последнего синка и рабочего (с автоматическим fallback на Mock-стенд, когда Isaac Sim не запущен).
- **27 тайловых 1K PBR-карт**, 48-сегментные 3D-приборы (WIKA `°C`, `CH₄ % LEL`, `% RH`, `CO₂ NDIR ppm`), док-станция зарядки (`[-12.0, -8.3]`) и 2 варианта освещения (`normal` с подсветкой ферм/потолка и `challenging`).

| Unitree Go2 EDU с PTZ-мачтой (`+20°`) на фоне поднятого щита `R01` (`1.28 м`) | Живой RTX-рендер `P01` (`seed=153`, `P01T=102.9 °C` АВАРИЯ) + CV (`4/4`, `37.8 мс`) |
| :---: | :---: |
| ![Go2 EDU с PTZ-мачтой](reports/final_verification/scene_go2_ptz.png) | ![Живой RTX P01 с разметкой CV](reports/final_verification/scene_p01_cv_annotated.png) |

| Живой шагающий рабочий NVIDIA (`Walk`) на фоне щитов `V02–V03` (`1.28 м`) | Общий вид PBR-цеха Factory V3.1 (NVIDIA Isaac Sim 6.1 RTX) |
| :---: | :---: |
| ![Шагающий рабочий NVIDIA](reports/final_verification/scene_worker_walking.png) | ![Живой RTX обзор цеха](reports/final_verification/scene_overview.png) |

### 2. Режим «Живой цех» (ТЗ §5.2), честное CV (`cv/pipeline.py`) и Quality Gate
- **Режим «Живой цех» (`InstrumentSimulator(mode="realistic", seed=...)`)**: при каждом обходе формирует реалистичные показания по зонам + **2–4 случайные аномалии** (`alarm` + `warning`) на разных станциях; при явном `seed` серия на 100% воспроизводима. В веб-пульте (Обзор, Активная миссия, Демо-панель) вынесен выбор **«Живой цех (рандом + аномалии)»** / **«Строгая норма»**, поле **`Seed`** и кнопка **«🎲 Новый рандом»**.
- **Строгая изоляция от эталона**: `cv/` принимает исключительно RGB-кадр и статическую калибровку (проверено AST-аудитом `tests/test_cv_no_truth_leak.py`).
- **Подтверждённая точность на живых `+20°` RTX-рендерах Isaac Sim `P01`**:
  - Базовый кадр (`scene_station_p01.png`, Tag #9, `48.3 мс`, `overexposed=0.0`): **4/4 точно** — `P01T = 58.0 °C` (эталон `58.3 °C`, ошибка `0.3 °C`), `P01G = 4.0 % LEL`, `P01H = 48.0 % RH`, `P01C = 685.0 ppm`.
  - После живой рандомизации через `POST /api/v1/system/isaac/sync-instruments` (`seed=153`, `scene_station_p01_randomized.png`, Tag #9, **`37.8 мс`**, `overexposed=0.0`): **4/4 с ошибкой `0.000`** — `P01T = 102.9 °C [ALARM]` (эталон `102.9 °C`), `P01G = 4.7 % LEL`, `P01H = 49.8 % RH`, `P01C = 817.0 ppm`.
- **Кросс-модульный прогон (`InstrumentSimulator`, 144 кадра / 576 приборов, ±15°, 4 света, 5 дефектов)**:
  - Точность на читаемых приборах: **100.0%** (`496/496`, цель ≥ 97.0%); аналоговый nMAE **0.227%**; цифровые exact match **100.0%** (`372/372`); ложные чтения на дефектах **0.0%** (`0/80`); среднее время **31.1 мс/кадр** на CPU.

### 3. Веб-пульт оператора SCADA, 14-состояний FSM и все 10 сценариев ТЗ §12
- **8 полноценных экранов на русском языке**: *Обзор*, *Карта (60 FPS Canvas + SLAM + LiDAR)*, *Редактор миссий*, *Активная миссия (камера + CV + раздельные команды + Teleop WASD + выбор режима/Seed)*, *Результаты (CV vs эталон + Lightbox)*, *История прибора (Recharts с полосами порогов)*, *Отчёты (§11.1 / §11.2 + PDF/CSV)*, *Настройки (пороги, безопасность, роли, ROS 2 `navigation`/`mapping`, Sim-to-Real профиль)*.
- **Панель «Демонстрация в 1 клик»**: выбор режима **«Живой цех» / «Строгая норма»** + `Seed`, блок **«Управление 3D-сценой Isaac Sim»** (индикатор **`Isaac Sim 8227 • Онлайн`**, 1-клик рандомизация датчиков и запуск/остановка рабочего в 3D), а также все 11 сценариев ТЗ §12 (динамическое препятствие `≥ 1.0 м / 10.0 с / bypass`, недоступная точка, Quality Gate, утечка газа и перегрев, потеря локализации, сбой БД и обрыв связи `Outbox` с 0 дублей, низкий заряд `20% → док → 85%`, защёлкивающийся E-STOP).

| Активная миссия (`Seed: 153`, «Живой цех», CV-разметка и Teleop) | Панель «Демонстрация в 1 клик» + «Управление 3D-сценой Isaac Sim» (`8227 • Онлайн`) |
| :---: | :---: |
| ![Активная миссия](reports/final_verification/ui_04_active_mission.png) | ![Демо-панель и 3D-управление Isaac Sim](reports/final_verification/ui_09_demo_drawer.png) |

| История прибора `P03G` с пороговыми зонами (Recharts) | Отчёт об инспекции (§11.2) с дельтой и экспортом PDF/CSV |
| :---: | :---: |
| ![История прибора](reports/final_verification/ui_06_history.png) | ![Отчёты PDF и CSV](reports/final_verification/ui_07_reports.png) |

---

## Верификация и тестирование

- **Юнит- и интеграционные тесты**: `python -m unittest discover -s tests -v` — **121/121 OK** (включая V3.1 тесты `FACE_Z = 1.28 м` / XY-инвариантность, PTZ-мачта `mount="ptz_mast"`, `live_scene_controller`, `realistic` режим с 2–4 аномалиями, API `sync-instruments` / `worker` / `isaac/status`, AST zero-leak, 10 сценариев ТЗ §12 и V1-совместимость).
- **Офлайн-валидация USD-сцены**: `tools/isaac/build_factory_v2.py --check` и `tools/isaac/check_factory_v2.py` — **PASS** (0 коллизий, просветы `≥ 0.38 м`, `+20°` фрустум PTZ по всем 72 приборам и 16 AprilTag, 0 пересечений во всех 4 зонах).
- **Живое тестирование в NVIDIA Isaac Sim 6.1 (`127.0.0.1:8227`)**: 11 свежих RTX-рендеров (`1280×720`, включая `scene_go2_ptz.png`, `scene_station_p01.png`, `scene_station_p01_randomized.png`, `scene_worker_walking.png`), сквозная проверка `POST /api/v1/system/isaac/sync-instruments` (`seed=153`, 64/64 прибора) и `POST /api/v1/system/isaac/worker` (`start`/`stop`), CV **4/4 с нулевой ошибкой** на живом `+20°` кадре (`37.8 мс`), 7 зонных кадров синхронизированы в `assets/ui_camera_views/`.
- **Визуальная приёмка Chrome CDP (`1440×900`)**: **0 ошибок консоли, 0 JS-исключений, 0 HTTP ≥ 400, 0 битых `<img>`**, подтверждены русские элементы «Живой цех (рандом + аномалии)», «Строгая норма», `Seed` + «🎲 Новый рандом» и живой бейдж **`Isaac Sim 8227 • Онлайн`** ([`reports/final_verification/visual_qa_cdp_report.json`](reports/final_verification/visual_qa_cdp_report.json)).

---

## Документация проекта

- [Матрица верификации требований ТЗ §1–§14](docs/VERIFICATION_MATRIX.md)
- [Сценарий 5-минутной демонстрации заказчику (Demo Runbook)](docs/DEMO_RUNBOOK.md)
- [Руководство по переносу Sim-to-Real на физический Unitree Go2 EDU](docs/SIM_TO_REAL_TRANSFER_GUIDE.md)
- [Архитектурные и продуктовые решения (Product V3)](docs/DECISIONS.md)
- Контракты подсистем: [Сцена и CV](docs/contracts/SCENE_AND_CV_CONTRACT.md) · [API и БД](docs/contracts/API_AND_DB_SCHEMA.md) · [FSM и 10 сценариев](docs/contracts/MISSION_FSM_AND_FAULTS.md) · [ROS 2 и Nav2](docs/contracts/ROS2_INTERFACES.md) · [Sim-to-Real HAL](docs/contracts/SIM_TO_REAL_HAL.md)

---

## Структура репозитория

| Каталог / файл | Назначение |
| --- | --- |
| `Go2_Inspection_Start.bat`, `launcher.py` | Запуск всего комплекса Product V3 в 1 клик (Zero-CLI) |
| `backend/` | FastAPI REST + WebSockets (`/ws/telemetry`, `/ws/events`), SQLite WAL (`DataService`), авто-сидинг, PDF/CSV-отчёты (§11), системный менеджер |
| `mission/` | 14-состояний FSM, 10-шаговый `MissionManager`, персистентный `Outbox`, контроллер 10 неисправностей и 11 демо-сценариев |
| `cv/` | Независимый CV-конвейер (`AprilTag 36h11`, аналоговый и 7-сегментный OCR, `Quality Gate`, аннотатор, held-out бенчмарк) |
| `sim/` | Фотореалистичный генератор щитов `InstrumentSimulator` и изолированный `TruthProvider` |
| `adapters/`, `robots/` | Единый интерфейс `RobotHAL` (`MockGo2Adapter`, `SimGo2Adapter`, `RealGo2EduAdapter`, профиль `real_go2_edu.json`, модель АКБ) |
| `frontend/` | Веб-пульт оператора (React 18 + TypeScript + Vite + Tailwind + Recharts; собран в `frontend/dist`) |
| `tools/isaac/`, `scenes/`, `assets/` | Генератор и валидатор PBR OpenUSD-сцены Factory V2/V3, 48-сегментные приборы, рабочий `Worker01`, безопасный мост камеры |
| `tools/ros/`, `sites/factory_v2/nav2/` | SLAM-карта Factory V2, калибровка Nav2, супервизор безопасности `obstacle_supervisor.py` (≥ 1 м / 10 с / локализация) |
| `reports/final_verification/` | Финальные скриншоты 9 экранов UI, RTX-рендеры, CV-оверлей `P01`, PDF/CSV-отчёты и JSON-сводки проверок |
| `start_factory.bat`, `sites/factory_hall/` | Оригинальный стенд V1 (полностью сохранён без изменений) |
