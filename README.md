<div align="center">

# 🤖 Автономный инспекционный комплекс Unitree Go2 EDU

**Цифровой двойник промышленного цеха в NVIDIA Isaac Sim 6.1 • Живая ходьба `robot_lab` & ROS 2 Humble Nav2 • Независимое CV (`AprilTag 36h11` + OpenCV) • SCADA веб-пульт в 1 клик**

[![Isaac Sim 6.1](https://img.shields.io/badge/NVIDIA%20Isaac%20Sim-6.1%20RTX-76B900?style=flat-square&logo=nvidia&logoColor=white)](scenes/factory_v2.usda)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble%20%2B%20Nav2%20%2B%20SLAM-22314E?style=flat-square&logo=ros&logoColor=white)](tools/ros/go2_nav2.launch.py)
[![Tests](https://img.shields.io/badge/Tests-135%2F135%20PASS-10B981?style=flat-square)](tests/)
[![CV](https://img.shields.io/badge/CV%20CPU-~31--41%20ms%20%7C%200%25%20False%20Reads-06B6D4?style=flat-square)](cv/pipeline.py)
[![Zero-CLI](https://img.shields.io/badge/Launch-1--Click%20Zero--CLI-F59E0B?style=flat-square)](Go2_Full_3D_Start.bat)
[![TZ](https://img.shields.io/badge/ТЗ%20§1–§14-100%25%20Verified-3B82F6?style=flat-square)](docs/VERIFICATION_MATRIX.md)

</div>

---

## 🎬 Живая работа комплекса в 3D (реальная физика, без предзаписи)

<table>
  <tr>
    <td width="50%" align="center">
      <b>🚶 Реальная ходьба Unitree Go2 EDU в NVIDIA Isaac Sim 6.1</b><br/>
      <sub>Физическая локомоция <code>robot_lab</code> на 4 ногах, PTZ-мачта +20°, щиты КИП на 1.28 м</sub><br/><br/>
      <img src="docs/media/go2_real_walk_3d.gif" alt="Реальная ходьба Unitree Go2 EDU в 3D Isaac Sim 6.1" width="100%" />
    </td>
    <td width="50%" align="center">
      <b>🖥️ SCADA веб-пульт во время живого 3D-обхода</b><br/>
      <sub>Поток <code>3D ISAAC PTZ • LIVE</code>, 90 точек PhysX LiDAR, 2D-карта и CV в реальном времени</sub><br/><br/>
      <img src="docs/media/scada_console_live.gif" alt="SCADA веб-пульт во время живой 3D инспекции" width="100%" />
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <b>📷 Вид с PTZ-камеры Go2 (+20°) + живое CV (AprilTag + OpenCV)</b><br/>
      <sub>Прямой HTTP-поток <code>:8765</code>, детекция <code>tag36h11</code>, стрелка WIKA и 3 OLED-экрана</sub><br/><br/>
      <img src="docs/media/go2_ptz_cv_live.gif" alt="Живая PTZ-камера Go2 и распознавание КИП" width="100%" />
    </td>
    <td width="50%" align="center">
      <b>👷 Динамическое препятствие: рабочий NVIDIA (101 сустав) + Go2</b><br/>
      <sub>Скелетная анимация <code>Walk/Idle</code> без T-позы и безопасная встреча в северном проходе</sub><br/><br/>
      <img src="docs/media/worker_patrol_3d.gif" alt="Живой рабочий NVIDIA и Go2 в проходе цеха" width="100%" />
    </td>
  </tr>
</table>

---

## ⚡ Быстрый запуск в 1 клик (Zero-CLI)

Предсобранный веб-интерфейс (`frontend/dist`) уже включён в репозиторий — команды в терминале не нужны.

### Вариант 1 — Полный живой 3D-комплекс (рекомендуется, Windows + RTX GPU)
1. Дважды кликните **`Go2_Full_3D_Start.bat`** в корне репозитория.
2. Батник проверит порт `127.0.0.1:8227` — при необходимости сам откроет **NVIDIA Isaac Sim 6.1 (`Factory V2`)** с живым HTTP-мостом PTZ-камеры (`:8765`), поднимет сервер FastAPI + SQLite WAL (`http://localhost:8000`) и откроет веб-пульт в браузере.
3. Как только Go2 встанет на док-станции (`ready=True`), фоновый монитор **автоматически** переключит пульт в **`Isaac Sim 3D`** (`3D ISAAC PTZ • LIVE`).
4. Нажмите **«Запустить инспекцию»** — Go2 начнёт физически шагать на ногах по цеху, подходить к щитам на высоте `1.28 м`, распознавать 4 прибора на каждой станции и возвращаться на зарядку `GO2 CHARGE`.
   - Для классической навигации через **ROS 2 Humble Nav2 + AMCL** (ТЗ §6.1) дополнительно нажмите кнопку **`ROS 2 Nav2`** в верхней панели пульта — WSL2-стек поднимется в фоне без окон терминала.

### Вариант 2 — Автономный стенд без GPU / без Isaac Sim
1. Дважды кликните **`Go2_Inspection_Start.bat`** (или выполните `python launcher.py`).
2. Откроется тот же самый SCADA-пульт (`http://localhost:8000`) в режиме **`Стенд (Mock)`** с предзаполненной БД (16 станций, 72 прибора, 2 исторических прогона с реальными CV-снимками), всеми **11 демо-сценариями ТЗ §12** и экспортом PDF/CSV.

> **Сохранность оригинального V1:** исходная версия V1 (`start_factory.bat`, `sites/factory_hall/`, коммит `a49c94a`) полностью сохранена в ветке **`legacy/v1`** (и теге **`v1-legacy`**), а файлы V1 в `main` не сломаны и продолжают работать независимо.

---

## 🏗️ Архитектура комплекса (Sim-to-Real `RobotHAL`)

```mermaid
flowchart LR
    subgraph SIM["NVIDIA Isaac Sim 6.1 • Factory V2 (34×22 м)"]
        GO2["Unitree Go2 EDU\nrobot_lab + PTZ +20° + PhysX LiDAR"]
        STAGE["16 станций (FACE_Z=1.28 м)\n64+8 КИП • AprilTag • Worker01 (101 j)"]
    end

    subgraph NAV["Навигация и связь"]
        KIT["Kit Bridge :8227\nLiveWalkController + Sync"]
        CAM["PTZ HTTP Bridge :8765\n1280×720 JPEG <15 ms"]
        ROS["WSL2 ROS 2 Humble (опц.)\nAMCL • Nav2 • SLAM • Relay 44↔45"]
    end

    subgraph CORE["Бэкенд + Изолированное CV (Python / FastAPI)"]
        HAL["RobotHAL\nSimGo2 / MockGo2 / RealGo2EDU"]
        CV["CV Pipeline (Pixel-Only)\nAprilTag 36h11 → Homography → OpenCV\n+ Quality Gate (0% truth leak)"]
        FSM["MissionManager\n14-состояний FSM • Outbox • 10 §12 Faults"]
        DB[("SQLite 3 WAL\n13 таблиц + PDF/CSV §11")]
    end

    UI["SCADA Web Console (React + TS)\nWS 10 Гц • 8 экранов • 1-Click Demo"]

    GO2 <--> KIT
    GO2 --> CAM
    GO2 <--> ROS
    KIT <--> HAL
    CAM --> HAL
    ROS <--> HAL
    HAL --> CV
    CV --> FSM
    HAL <--> FSM
    FSM <--> DB
    DB <--> UI
    FSM <--> UI
```

---

## 📸 Галерея 3D-цеха Factory V2/V3 и независимого CV

### Цифровой двойник цеха (NVIDIA Isaac Sim 6.1 • OpenUSD • PBR)
- **4 технологические зоны (`34×22 м`)**: **Приёмка (`R01–R04`)**, **Электрощитовая (`E01–E04`)**, **Водоподготовка (`P01–P04`)**, **Вентиляция и воздух (`V01–V04`)**.
- **Промышленная эргономика**: все 16 щитов подняты на реальную высоту оператора **`FACE_Z = 1.28 м`** (`z = 0.80..1.76 м`) с антибликовыми светильниками (`z = 2.10 м`); на спине Go2 смонтирована **PTZ-мачта (`z ≈ 0.58 м`, наклон `+20°`)**.
- **64 обязательных + 8 дополнительных КИП**: аналоговый биметаллический термометр **WIKA (`0..120 °C`)**, газоанализатор **CH₄ (`% LEL`)**, гигрометр (**`% RH`**) и датчик **CO₂ (`ppm`)** с мгновенным живым обновлением показаний и аномалий в 3D без перезагрузки сцены.
- **Честное CV без нейросетевого «угадывания» и без утечки эталона**: исключительно пиксели RGB-кадра → `AprilTag tag36h11` → гомография щита → детекция вектора красной стрелки и 7-сегментный OCR → строгий **Quality Gate** (`value = null` при блике, перекрытии, размытии или снятом приборе).

<table>
  <tr>
    <td width="50%" align="center">
      <img src="docs/media/scene_go2_and_worker_3d.png" alt="Go2 EDU и рабочий NVIDIA в коридоре Водоподготовки" width="100%" /><br/>
      <sub><b>Unitree Go2 EDU и рабочий NVIDIA (101 сустав)</b> в коридоре зоны Водоподготовки (<code>P01–P04</code>)</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/media/cv_live_e01_annotated.png" alt="Живой CV-разбор станции E01 с PTZ-камеры Go2" width="100%" /><br/>
      <sub><b>Живой CV-анализ станции E01</b> во время 3D-обхода (<code>4/4 OK</code>, <code>AprilTag #5</code>, <b>41.7 мс CPU</b>)</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="docs/media/scene_go2_ptz.png" alt="Unitree Go2 EDU с PTZ-мачтой на док-станции" width="100%" /><br/>
      <sub><b>Unitree Go2 EDU с PTZ-мачтой (+20°)</b> на док-станции <code>GO2 CHARGE</code> на фоне щита <code>R01</code></sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/media/scene_p01_cv_annotated.png" alt="Рандомизированная станция P01 с тревогой 102.9 C" width="100%" /><br/>
      <sub><b>Живая рандомизация 3D (<code>seed=153</code>)</b>: <code>P01T = 102.9 °C [АВАРИЯ]</code>, ошибка <b>0.000</b> за <b>37.8 мс</b></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="docs/media/scene_overview.png" alt="Общий вид цеха при штатном освещении" width="100%" /><br/>
      <sub><b>Factory V2 — Штатное освещение (<code>normal</code>)</b>: 27 PBR-карт, фермы, 4 зоны</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/media/scene_overview_challenging.png" alt="Общий вид цеха при сложном освещении" width="100%" /><br/>
      <sub><b>Factory V2 — Сложное освещение (<code>challenging</code>)</b>: USD-вариант контрастного сумрака</sub>
    </td>
  </tr>
</table>

---

## 🖥️ Веб-пульт оператора SCADA (8 экранов на русском языке)

- **Обзор** · KPI по 64 приборам, режим **«Живой цех (рандом + аномалии)» / «Строгая норма»** + `Seed`, мини-карта и живой поток PTZ-камеры.
- **Активная миссия** · живая камера **`3D ISAAC PTZ • LIVE`** с переключаемой CV-разметкой, **компактная живая 2D мини-карта с 360° LiDAR**, карточка последней станции, трекер 16 точек, раздельные команды (**Пауза / Продолжить / На зарядку / Отменить / E-STOP**) и **ручной Teleop (WASD / QE)**.
- **Интерактивная карта (`34×22 м`)** · 60 FPS Canvas, реальная SLAM-карта из WSL2 `slam_toolbox`, основной и южный маршруты обхода, живой LiDAR `/scan`, кликабельные станции с Lightbox (**Оригинал ↔ Разметка CV**).
- **Редактор миссий** · включение/выключение и порядок 16 точек, позы PTZ, повторы и `settle_time_s`.
- **Результаты · История прибора · Отчёты (§11.1 / §11.2) · Настройки** · верификация оператором, графики Recharts с цветными зонами порогов, **кириллические PDF с миниатюрами и UTF-8 BOM CSV**, роли пользователей, управление ROS 2 (`navigation`/`mapping`) и профиль переноса `real_go2_edu.json`.
- **Выдвижная панель «Демо-сценарии»** · живое управление 3D-сценой Isaac Sim (`8227`) + все **11 сценариев ТЗ §12 в 1 клик**.

<table>
  <tr>
    <td width="50%" align="center">
      <img src="docs/media/ui_active_mission_live.png" alt="Экран Активная миссия в живом 3D-режиме" width="100%" /><br/>
      <sub><b>Активная миссия (живой 3D-обход)</b>: <code>Isaac Sim</code> + <code>ROS 2 Nav2</code> + <code>3D ISAAC PTZ • LIVE</code> + LiDAR 90 точек</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/media/ui_map_live.png" alt="Интерактивная карта цеха с движущимся Go2 и LiDAR" width="100%" /><br/>
      <sub><b>Интерактивная карта ЦЕХ-2</b>: Go2 идёт <code>0.51 м/с</code> вдоль <code>P01–P04</code> + карточка станции <code>P03</code></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="docs/media/ui_demo_drawer.png" alt="Панель Демонстрация в 1 клик и управление Isaac Sim" width="100%" /><br/>
      <sub><b>Демонстрация в 1 клик</b>: управление 3D-сценой (<code>8227 • Онлайн</code>) и все 11 сценариев ТЗ §12</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/media/ui_reports.png" alt="Отчёты об инспекции с дельтой и экспортом PDF/CSV" width="100%" /><br/>
      <sub><b>Отчёты §11.1 / §11.2</b>: сравнение с прошлым обходом (дельта/тренд) и выгрузка <b>PDF / CSV</b></sub>
    </td>
  </tr>
</table>

---

## ✅ Верификация и ключевые метрики (ТЗ §1–§14)

| Проверка | Подтверждённый результат | Артефакт / тест |
| :--- | :--- | :--- |
| **Автотесты (unittest)** | **135 / 135 PASS** (0 ошибок, 0 падений) — API, SQLite WAL, FSM, 10 отказов §12, CV, AST zero-leak, HAL, 3D-сцена и 101-суставный скелет | `tests/test_*.py` |
| **Живой 3D-обход Go2 в Isaac Sim 6.1** | Подтверждён сквозной проход `robot_lab` (`13.49 м` в QA + живой обход `Mission #10`), PTZ `:8765` за **7–13 мс**, CV **100% на 1-й попытке** за **~40 мс** | [`live_isaac_walk_qa.json`](reports/final_verification/live_isaac_walk_qa.json) |
| **Бенчмарк CV (`InstrumentSimulator` + Held-Out ±20°)** | **100.0%** (`496/496`) на `InstrumentSimulator`, аналог **nMAE 0.227%**, цифровые **100.0%** (`372/372`), **0.0%** ложных на дефектах (`0/80`), **31.1 мс CPU** | [`reports/cv_v3_eval/SUMMARY.md`](reports/cv_v3_eval/SUMMARY.md) |
| **Изоляция CV от эталона (AST-аудит)** | **4 / 4 PASS** — в `cv/` запрещены `omni`, `pxr`, `sim`, `backend`, `mission`, `evaluation.json`, `TruthProvider` | [`tests/test_cv_no_truth_leak.py`](tests/test_cv_no_truth_leak.py) |
| **OpenUSD-валидация Factory V2** | **PASS** — 0 коллизий, просветы `≥ 0.38 м`, `FACE_Z = 1.28 м`, `Worker01` = **101 сустав** (0 ошибок консоли `skelJoint`) | [`tools/isaac/check_factory_v2.py`](tools/isaac/check_factory_v2.py) |
| **ROS 2 Humble Nav2 + SLAM (WSL2)** | Карта `441×682 @ 0.05 м/пикс` (4 444 сканов, RMSE стен `0.0245 м`), `amcl` + `Navfn` + `DWB` + `bt_navigator`, устойчивый `/clock`-сторож (`12 с`) | [`sites/factory_v2/nav2/`](sites/factory_v2/nav2/) |
| **Сборка и визуальный QA веб-пульта** | `tsc --noEmit` + `vite build` **0 ошибок**; Chrome CDP `1440×900` — **0 ошибок консоли, 0 JS-исключений, 0 битых `<img>`** | [`visual_qa_cdp_report.json`](reports/final_verification/visual_qa_cdp_report.json) |

---

## 📚 Документация проекта

- 📋 [**Матрица верификации требований ТЗ §1–§14**](docs/VERIFICATION_MATRIX.md)
- 🎤 [**Сценарий 5-минутной демонстрации заказчику (Demo Runbook)**](docs/DEMO_RUNBOOK.md)
- 🦾 [**Руководство по переносу Sim-to-Real на физический Unitree Go2 EDU**](docs/SIM_TO_REAL_TRANSFER_GUIDE.md)
- 🧭 [**Архитектурные и продуктовые решения (DECISIONS)**](docs/DECISIONS.md)
- 📑 **Контракты подсистем**: [Сцена и CV](docs/contracts/SCENE_AND_CV_CONTRACT.md) · [API и БД](docs/contracts/API_AND_DB_SCHEMA.md) · [FSM и 10 сценариев](docs/contracts/MISSION_FSM_AND_FAULTS.md) · [ROS 2 и Nav2](docs/contracts/ROS2_INTERFACES.md) · [Sim-to-Real HAL](docs/contracts/SIM_TO_REAL_HAL.md)

---

## 🗂️ Структура репозитория

| Каталог / файл | Назначение |
| :--- | :--- |
| `Go2_Full_3D_Start.bat` | **Запуск в 1 клик**: NVIDIA Isaac Sim 6.1 (`Factory V2`) + сервер + веб-пульт с автопереключением в 3D |
| `Go2_Inspection_Start.bat`, `launcher.py` | Запуск веб-пульта и автономного стенда Mock в 1 клик (без GPU) |
| `backend/` | FastAPI REST + WebSockets (`/ws/telemetry`, `/ws/events`), SQLite WAL (13 таблиц), PDF/CSV-отчёты (§11), фоновый монитор `8227` и запуск WSL2 ROS 2 |
| `mission/` | 14-состояний FSM, 10-шаговый `MissionManager`, персистентный `Outbox` (идемпотентность), контроллер 10 отказов и 11 демо-сценариев |
| `cv/` | Независимый pixel-only CV-конвейер (`AprilTag 36h11`, гомография, аналоговая стрелка, 7-сегментный OCR, `Quality Gate`, аннотатор) |
| `sim/` | Генератор реалистичных показаний и дефектов `InstrumentSimulator` (`realistic` / `normal` / `drift` / `alarm` / `warning` / `challenging`) |
| `adapters/`, `robots/` | Единый интерфейс `RobotHAL`: `SimGo2Adapter` (прямая походка `robot_lab` + Nav2 + PTZ `:8765`), `MockGo2Adapter`, `RealGo2EduAdapter` (`real_go2_edu.json`), `BatterySimulator` |
| `frontend/` | SCADA веб-пульт оператора (React 18 + TypeScript + Vite 6 + Tailwind + Recharts; собран в `frontend/dist`) |
| `tools/isaac/`, `scenes/`, `assets/` | Генератор и валидатор PBR OpenUSD-сцены `factory_v2.usda`, 48-сегментные КИП, 101-суставный `Worker01`, `live_scene_controller.py` |
| `tools/ros/`, `sites/factory_v2/nav2/` | SLAM-карта Factory V2, `go2_nav2.launch.py`, `nav2_episode.py`, супервизор безопасности `obstacle_supervisor.py` (`≥ 1.0 м / 10 с / bypass`) |
| `docs/media/` | Живые GIF-анимации (реальная 3D-ходьба Go2, PTZ + CV, 101-суставный рабочий, SCADA-пульт) и финальные скриншоты |
| `start_factory.bat`, `sites/factory_hall/` | Оригинальный стенд V1 (полностью сохранён; снимок V1 также закреплён в ветке `legacy/v1` и теге `v1-legacy`) |

---

## 🛠️ Запуск тестов (для разработчиков)

```powershell
# Полный прогон всех 135 автотестов
python -m unittest discover -s tests -v

# Проверка типов и пересборка веб-пульта
cd frontend && npx tsc --noEmit && npm run build
```
