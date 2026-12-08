# Автономный инспекционный комплекс Unitree Go2 EDU (Product V3)

Промышленная система автономного обхода и контроля КИП на базе четвероногого робота **Unitree Go2 EDU**: цифровой двойник цеха №2 (**Factory V2/V3**, NVIDIA Isaac Sim 6.1 / OpenUSD), навигация **ROS 2 Humble Nav2** (WSL2), детерминированное компьютерное зрение (**AprilTag `tag36h11` + OpenCV + Quality Gate** без утечки эталона), единое хранилище **SQLite 3 WAL**, автоматические **PDF/CSV-отчёты** и веб-пульт оператора уровня промышленной SCADA с запуском **в 1 клик без командной строки (Zero-CLI)**.

![Веб-пульт оператора — Главный экран «Обзор»](reports/final_verification/ui_01_overview.png)

---

## Быстрый запуск в 1 клик (Zero-CLI)

Предсобранный веб-интерфейс (`frontend/dist`) уже развёрнут в репозитории. Для запуска комплекса:

1. Дважды кликните **`Go2_Inspection_Start.bat`** в корне проекта `D:\go2-inspection` (или выполните `python launcher.py`).
2. Локальный сервер поднимется на **`http://localhost:8000`**, автоматически создаст и заполнит БД SQLite WAL (16 станций `R01..V04`, 64 обязательных + 8 дополнительных приборов, 2 исторических прогона с реальными CV-кадрами) и сам откроет веб-пульт в браузере.
3. Из верхней панели пульта можно в 1 клик запустить демонстрационные сценарии (**«Демо-сценарии»**), проверить живой **NVIDIA Isaac Sim** (порт `8227`), запустить/остановить стек **ROS 2 Nav2** в WSL2 или переключить профиль адаптера (`Стенд (Mock)` / `Isaac Sim 6.1` / `Unitree Go2 EDU`).

> **Полная сохранность V1**: Оригинальная ветка `main` (`a49c94a`) и файлы демо V1 (`start_factory.bat`, `sites/factory_hall/`, `run_demo.bat`) **не модифицированы** и продолжают работать независимо.

---

## Ключевые возможности Product V3

### 1. Цифровой двойник цеха (NVIDIA Isaac Sim 6.1 + OpenUSD)
- 4 технологические зоны (`34×22 м`): **Приёмка (`R01..R04`)**, **Электрощитовая (`E01..E04`)**, **Водоподготовка (`P01..P04`)**, **Вентиляция и воздух (`V01..V04`)**.
- 16 инспекционных щитов с уникальными метками **AprilTag `tag36h11` (ID 1..16)**, 27 тайловыми 1K PBR-картами, 48-сегментными промышленными приборами (аналоговый термометр **WIKA/Ashcroft**, газоанализатор **CH₄ % LEL**, гигрометр **% RH**, **CO₂ NDIR ppm**), док-станцией зарядки (`[-12.0, -8.3]`), двумя вариантами освещения (`normal` с подсветкой ферм/потолка и `challenging` для сложных условий) и **фотореалистичным рабочим NVIDIA (`male_adult_construction_01_new.usd`)** с ретаргетированными скелетными анимациями `idle`/`walk`.

| Живой RTX-рендер станции `P01` + реальный CV (`4/4` точно, `45.2 мс`) | Общий вид PBR-цеха Factory V3 (NVIDIA Isaac Sim 6.1 RTX) |
| :---: | :---: |
| ![Живой RTX P01 с разметкой CV](reports/final_verification/scene_p01_cv_annotated.png) | ![Живой RTX обзор цеха](reports/final_verification/scene_overview.png) |

### 2. Честное компьютерное зрение (`cv/pipeline.py`) и Quality Gate
- **Строгая изоляция от эталона**: `cv/` принимает исключительно RGB-кадр и статическую калибровку (проверено AST-аудитом `tests/test_cv_no_truth_leak.py`).
- **Подтверждённая точность** (кросс-модульный прогон на реальном `sim/instrument_simulator.py`, 144 кадра / 576 приборов, 16 станций, ±15° ракурсы, все режимы света и 5 классов дефектов):
  - Точность на читаемых приборах: **100.0%** (`496/496`, цель ≥ 97.0%)
  - Аналоговый термометр (nMAE): **0.227%** (цель ≤ 1.2%)
  - Цифровые 7-сегментные приборы (exact match): **100.0%** (`372/372`, цель ≥ 98.0%)
  - Ложные уверенные чтения на дефектах (`glare`, `occluded`, `display_defect`, `missing`, `blur`): **0.0%** (`0/80`, цель < 1.0%)
  - Среднее время на CPU: **31.1 мс/кадр** (цель < 50.0 мс)
  - Декодирование живого RTX-рендера Isaac Sim `P01`: **4/4 точно** (`685 ppm`, `48.0 % RH`, `4.0 % LEL`, `59.9 °C` при эталоне `60.0 °C`).

### 3. Веб-пульт оператора SCADA, 14-состояний FSM и все 10 сценариев ТЗ §12
- **8 полноценных экранов на русском языке**: *Обзор*, *Карта (60 FPS Canvas + SLAM + LiDAR)*, *Редактор миссий*, *Активная миссия (камера + CV + раздельные команды + Teleop WASD)*, *Результаты (CV vs эталон + Lightbox)*, *История прибора (Recharts с полосами порогов)*, *Отчёты (§11.1 / §11.2 + PDF/CSV)*, *Настройки (пороги, безопасность, роли, Sim-to-Real профиль)*.
- **Панель «Демонстрация в 1 клик»**: 11 сценариев, включая динамическое препятствие (`≥ 1.0 м`, `10.0 с`, южный обход `bypass`), недоступную точку, блик/перекрытие/снятый прибор, утечку газа и перегрев, потерю локализации (`3` попытки → `intervention_required`), сбой записи БД и обрыв связи (`PersistentOutbox` с **0 дублей**), низкий заряд (`20% → док → 85% → продолжение с первой непройденной точки`) и защёлкивающийся **E-STOP**.

| Активная миссия: камера, CV-разметка, разделённые команды и Teleop | Интерактивная карта цеха 34×22 м + карточка станции `P03` |
| :---: | :---: |
| ![Активная миссия](reports/final_verification/ui_04_active_mission.png) | ![Карта цеха](reports/final_verification/ui_02_map.png) |

| История прибора `P03G` с пороговыми зонами (Recharts) | Отчёт об инспекции (§11.2) с дельтой и экспортом PDF/CSV |
| :---: | :---: |
| ![История прибора](reports/final_verification/ui_06_history.png) | ![Отчёты PDF и CSV](reports/final_verification/ui_07_reports.png) |

---

## Верификация и тестирование

- **Юнит- и интеграционные тесты**: `python -m unittest discover -s tests -v` — **110/110 OK** (40 тестов V1 + 70 тестов V3, включая `SystemManager`, `SimGo2Adapter`, `TcpKitClient`, RTX-камеру `MockGo2Adapter` и офлайн-проверку USD-сцены).
- **Живое подключение к NVIDIA Isaac Sim 6.1 (`127.0.0.1:8227`)**: 9 свежих RTX-рендеров (`1280×720`, `normal` + `challenging` + рабочий NVIDIA), 4/4 точное чтение CV на `P01` (`45.2 мс`), подтверждённое переключение `SystemManager.switch_mode("isaac")` + `TcpKitClient.execute_python()`.
- **Сквозная проверка E2E (`http://localhost:8000`)**: все 11 живых сценариев, 4 PDF/CSV-экспорта и дымовой тест `launcher.py --no-browser` — **100% PASS** ([`reports/final_verification/e2e_summary.json`](reports/final_verification/e2e_summary.json)).
- **Визуальная приёмка Chrome CDP (`1440×900`, 9 экранов)**: **0 ошибок консоли, 0 JS-исключений, 0 HTTP ≥ 400, 0 битых изображений** ([`reports/final_verification/visual_qa_cdp_report.json`](reports/final_verification/visual_qa_cdp_report.json)).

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
