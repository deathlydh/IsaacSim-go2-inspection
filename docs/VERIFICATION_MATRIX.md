# Матрица верификации требований ТЗ §1–§14 (Product V3)

Дата финальной верификации: `2026-12-08`  
Ветка релиза: `swarm/product-v3` (оригинальная ветка V1 `main` @ `a49c94a` и файлы `start_factory.bat`, `sites/factory_hall/` не изменены).  
Основание: Техническое задание «Разработка симуляционного прототипа инспекционного робота Unitree Go2 EDU» (редакция 7 октября 2026 года), разделы **§1–§14** — строгое соответствие **1-к-1**.

---

## Сводные результаты финального прогона (Release Readiness)

| Проверка | Объём / среда | Итог | Артефакт / доказательство |
| --- | --- | --- | --- |
| Полный набор тестов (`python -m unittest discover -s tests -v`) | **110 тестов** (40 V1 + 70 V3, включая `SystemManager`, `SimGo2Adapter`, `TcpKitClient`, RTX `MockGo2Adapter`, `SceneV3`, AST zero-leak, 10 сценариев §12) | **110/110 OK** (0 fail, 0 err, 148.4 с) | `tests/test_*.py` |
| Сборка и проверка типов веб-пульта (`npx.cmd tsc --noEmit && npm.cmd run build`) | React 18 + TypeScript + Vite 6 + Tailwind | **0 ошибок**, `frontend/dist/index.html` актуален на диске (3.57 с) | `frontend/dist/` |
| Офлайн-проверка OpenUSD-сцены Factory V2/V3 | `build_factory_v2.py --check` + `check_factory_v2.py` | **PASS** (0 коллизий, просветы ≥ 0.38 м, 0 сырых `Cylinder`, 16 AprilTag `tag36h11`, 27 PBR карт, 5 Poly Haven `.usdc`) | `scenes/factory_v2.usda`, `tools/isaac/check_factory_v2.py` |
| Живые RTX-рендеры NVIDIA Isaac Sim 6.1 (`127.0.0.1:8227`) | **9 ракурсов `1280×720`** (включая `normal` vs `challenging` и крупный план рабочего NVIDIA `male_adult_construction_01_new.usd`) | **9/9 PASS**, синхронизированы 7 зонных кадров в `assets/ui_camera_views/`, Kit безопасно остановлен (`timeline_playing=False`) | `reports/final_verification/scene_*.png`, `assets/ui_camera_views/` |
| Живое подключение `SystemManager.switch_mode("isaac")` к порту `8227` | `probe_isaac_sim()` + `switch_mode("isaac")` + `TcpKitClient.execute_python("print('ok')")` | **PASS** (`connected=True`, `robot_connected=True`, `SimGo2Adapter` активен, `status="ok"`, `output="ok"`) | `backend/system_manager.py`, `adapters/sim_go2.py` |
| Реальный CV на свежем живом RTX-рендере `P01` (`cv/pipeline.py`) | `reports/final_verification/scene_station_p01.png` (4 прибора + AprilTag #9) | **4/4 точно**: `685.0 ppm`, `48.0 % RH`, `4.0 % LEL`, `59.9 °C` (эталон `60.0 °C`), **45.2 мс CPU**, `overexposed_ratio=0.0` | `reports/final_verification/scene_p01_cv_annotated.png` |
| Кросс-модульный прогон CV на `InstrumentSimulator` + held-out бенчмарк CV V3 | **144 кадра / 576 приборов** (16 станций, 4 света, ±15°, 5 дефектов) + **320 кадров / 1 280 приборов** (held-out ±20°) | Sim: **100.0% (496/496)**, аналог **nMAE 0.227%**, цифровые **100.0% (372/372)**, ложных **0.0% (0/80)**, **31.1 мс**; Held-out: **99.82%**, **0.000%** ложных | `reports/final_verification/cross_cv_sim_results.json`, `reports/cv_v3_eval/SUMMARY.md` |
| AST-аудит изоляции CV (нулевая утечка эталона) | Все `.py` в `cv/` | **4/4 OK** (`omni`, `pxr`, `sim`, `backend`, `mission`, `evaluation.json`, `TruthProvider` запрещены) | `tests/test_cv_no_truth_leak.py` |
| WSL2 ROS 2 Humble Nav2 + SLAM-карта Factory V2 | `factory_v2.{pgm,yaml}`, `go2_nav2.launch.py`, `go2_nav2.sh` (`navigation` & `mapping`) | **PASS** (`441×682` @ `0.05 м/пикс`, 4 444 сканов, RMSE стен `0.0245 м`, клиренс ≥ `1.012 м`, V1 сохранена) | `sites/factory_v2/nav2/`, `tests/test_ros_supervisor.py` |
| Сквозная E2E-проверка по живому HTTP (`http://127.0.0.1:8000`) | 16 станций, 72 прибора, 11 сценариев, 4 PDF/CSV-экспорта, `launcher.py --no-browser` | **100% PASS** (`full_normal` 71.9 с, все 10/10 сценариев ТЗ §12, PDF/CSV валидны) | `reports/final_verification/e2e_summary.json`, `*.pdf`, `*.csv` |
| Визуальная приёмка веб-пульта в headless Chrome CDP (`1440×900`) | **9 экранов** (`ui_01`..`ui_09`, RTX-видеопоток, новые русские контролы ROS 2 в Настройках) | **PASS**: **0 ошибок консоли, 0 JS-исключений, 0 HTTP ≥ 400, 0 битых `<img>`** (все 198+ изображений загружены) | `reports/final_verification/ui_01..09_*.png`, `visual_qa_cdp_report.json` |

---

## §1–§2. Назначение, цель и границы проекта

| Требование ТЗ | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **§1** Сквозной цифровой интеграционный стенд: робот → маршрут → виртуальные приборы → БД → пульт → отчёт, готовый к переносу на физический Unitree Go2 EDU | Единый комплекс Product V3: NVIDIA Isaac Sim 6.1 (OpenUSD) + WSL2 ROS 2 Humble Nav2 + автономный стенд `MockGo2Adapter` + честный CV + SQLite WAL + React SCADA UI + запуск в 1 клик (`Go2_Inspection_Start.bat` / `launcher.py`) | Главный сквозной сценарий пройден на живом HTTP (`full_normal`: 16/16 станций, 64/64 прибора, возврат на док, 4 отчёта PDF/CSV); 110/110 автотестов OK | `Go2_Inspection_Start.bat`, `launcher.py`, `docs/DECISIONS.md`, `reports/final_verification/e2e_summary.json` |
| **§2** Границы: модель робота и цеха, карта/навигация, 16 станций и 64 прибора, CV, менеджер миссии и ошибки, БД, пульт оператора, повторяемые сценарии, документация переноса | Все 9 пунктов границ реализованы и закрыты сквозными тестами; среда симуляции обоснованно улучшена до NVIDIA Isaac Sim 6.1 + ROS 2 Humble (`docs/DECISIONS.md` D1) при сохранении полной совместимости с V1 (`main` `a49c94a`) | `git rev-parse main == a49c94a`, `git diff main -- start_factory.bat sites/factory_hall/` пуст; комплект документации и Sim-to-Real руководство проверены | `README.md`, `docs/DEMO_RUNBOOK.md`, `docs/SIM_TO_REAL_TRANSFER_GUIDE.md` |

---

## §3. Симуляционный объект (Factory V2/V3)

| Требование ТЗ §3.1 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **16 станций и 64 обязательных прибора** с уникальными ID, контрольными позами и направлением камеры | Закрытый цех `34×22 м`, 4 зоны (`R01..R04` Приёмка, `E01..E04` Электрощитовая, `P01..P04` Водоподготовка, `V01..V04` Вентиляция): 16 щитов, 64 обязательных + 8 доп. приборов (`R01C..V04T`), 16 меток `AprilTag tag36h11` (ID 1..16), позы съёмки в `sites/factory_v2/site.json` | `build_factory_v2.py --check` + `check_factory_v2.py` + `tests/test_scene_v3.py` (11/11) **PASS**; 0 коллизий, 48-сегментные 3D-приборы, 27 1K PBR-карт | `scenes/factory_v2.usda`, `sites/factory_v2/site.json`, `reports/final_verification/scene_station_p01.png` |
| **Стартовая зона и виртуальная зарядная станция** | Стартовая зона и док зарядки `GO2 CHARGE` в `[-12.0, -8.3]`, курс `90°`, с напольной маркировкой и светящимися индикаторами | Визуально проверено на живом RTX-рендере `scene_dock.png` и на мини-карте/видеопотоке `ui_01_overview.png` | `reports/final_verification/scene_dock.png`, `assets/ui_camera_views/scene_dock.png` |
| **Проходы, повороты, ограниченные пространства и статические препятствия** | Двойная маршрутная сеть (основной контур + южный обход `bypass`), перегородки, электрощитовая, центральный остров водоподготовки, промышленные бочки/тележки/стеллажи | Минимальный просвет до препятствий `≥ 0.38 м` (USD), клиренс точек на SLAM-карте `≥ 1.012 м` | `reports/final_verification/scene_overview.png`, `scene_receiving.png`, `scene_electrical.png`, `scene_water.png`, `scene_air.png` |
| **Движущийся человекоподобный объект** | Фотореалистичный рабочий NVIDIA Isaac Sim 6.1 (`male_adult_construction_01_new.usd`) под `/World/Actors/Worker01/Character` с ретаргетированными скелетными анимациями `RL_BoneRoot` (`idle`/`walk`, 50 суставов, без T-позы, ботинки на `z = 0.000 м`), коллайдером LiDAR (`z = 0.16..1.72 м`) и `NorthAisleCrossingAnimator` | Визуальная приёмка `scene_worker.png` подтвердила естественную позу `idle` и опору на пол; в `MockGo2Adapter` при остановке отображается живой RTX-вид рабочего с красной рамкой и дистанцией | `tools/isaac/humanoid_actor.py`, `reports/final_verification/scene_worker.png`, `assets/ui_camera_views/scene_worker.png` |
| **Минимум два варианта освещения и несколько углов наблюдения** | USD-вариант `/World{lighting=normal\|challenging}`: в `normal` яркий промсвет + `AmbientDome=200` + 20 `Uplight` + 6 `CeilingWash` (освещённые фермы и потолок); в `challenging` приглушённый тёплый контраст (`AmbientDome=18`); 10 обзорных камер (`/World/Review/*`) + вариация ракурсов `±20°` | Визуально проверены обе сцены (`scene_overview.png` vs `scene_overview_challenging.png`) — яркий потолок в `normal` и выраженный сумрак в `challenging` | `reports/final_verification/scene_overview.png`, `reports/final_verification/scene_overview_challenging.png` |
| **Воспроизводимое включение нормального и аварийного сценариев** | Детерминированный `seed` + 5 режимов `InstrumentSimulator` (`normal`, `drift`, `alarm`, `warning`, `challenging`) + 11 сценариев `POST /api/v1/demo/trigger` | Подтверждено детерминированностью в `test_scene_v3.py` и сквозным прогоном всех 11 сценариев в `e2e_summary.json` | `sim/instrument_simulator.py`, `mission/demo_scenarios.py` |

---

## §4. Модель робота Unitree Go2 EDU

| Требование ТЗ §4 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **Обязательная модель Unitree Go2 EDU** | В Isaac Sim 6.1 используется модель Unitree Go2 (`robot_lab` locomotion + удержание курса под `/World/Robot`); единая абстракция `adapters/base.py::RobotHAL` (`MockGo2Adapter`, `SimGo2Adapter`, `RealGo2EduAdapter` + `robots/real_go2_edu.json`) | Все 11 тестов `tests/test_battery_and_hal.py` PASS; живое переключение `SystemManager.switch_mode("isaac")` к порту `8227` подтверждено (`SimGo2Adapter` активен, `TcpKitClient.execute_python` = `ok`) | `adapters/base.py`, `adapters/sim_go2.py`, `adapters/mock_go2.py`, `adapters/real_go2_edu.py`, `robots/real_go2_edu.json` |
| **Команды перемещения / навигационный контроллер, поза и ориентация** | `navigate_to()`, `send_velocity()` с ограничением скоростей и watchdog, телеметрия `(x, y, yaw_deg, vx, vy, wz)` на 10 Гц по WebSocket `/ws/telemetry` | Проверено в `SimGo2AdapterTest`, `TcpKitClientLiveProtocolTest`, `RealGo2EduAdapterTest`, `test_backend_api.py` | `adapters/sim_go2.py`, `backend/main.py` |
| **RGB-камера и LiDAR** | Фронтальная RGB-камера (`1280×720`, read-only `FrontCamera` через HTTP-мост `camera_ros_bridge.py` + TCP fallback без паузы/закрытия render product; в Mock — зонные RTX-виды + щиты `InstrumentSimulator`); LiDAR `/scan` (PhysX 360° в Isaac Sim, 2D raycasting в Mock, Unitree L1 в `real_go2_edu.json`) | `test_camera_contract.py` (3/3), `MockGo2AdapterRtxCameraTest` PASS; визуальная проверка видеопотока в `ui_01_overview.png` и `ui_04_active_mission.png` | `tools/isaac/camera_ros_bridge.py`, `backend/camera_stream.py`, `adapters/mock_go2.py` |
| **Состояние связи, моделируемый заряд АКБ, стыковка и зарядка** | `adapters/battery_sim.py` (разряд в движении и простое, кривая напряжения 8S Li-ion, возврат при `≤ 20%`, стыковка на `[-12.0, -8.3]`, зарядка до `≥ 85%`) + `parse_lowstate_bms()` для реального Go2 | `BatterySimulatorTest` (3/3), `test_faults_10.py::test_09`, live E2E `tz12_09_low_battery_charge` **PASS** (16/16 станций после подзарядки) | `adapters/battery_sim.py`, `reports/final_verification/e2e_summary.json` |
| **Обычная остановка, безопасная остановка (E-STOP) и ручное управление (Teleop)** | Раздельные `pause` / `cancel` (штатная остановка), `safe_stop` / `clear_estop` (защёлкивающийся E-STOP с блокировкой движения и HTTP 409 при попытке продолжить без сброса), `POST /api/v1/robot/teleop` (WASD/QE с аудитом оператора) | `test_faults_10.py::test_10`, live E2E `tz12_10_estop_teleop_cancel` (`resume_blocked_code=409`), dead-man watchdog `0.5 с` | `mission/manager.py`, `frontend/src/views/ActiveMissionView.tsx` |

---

## §5. Виртуальные приборы и показания

| Требование ТЗ §5 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **4 типа приборов на каждой из 16 станций** (`°C` аналог, `Газ % LEL` цифр., `Влажность % RH` цифр., `CO₂ ppm` цифр.) | Единые 4 модели промышленных приборов на всех 16 щитах (WIKA-термометр `0..120 °C` 270°, газоанализатор `% LEL`, гигрометр `% RH`, `CO₂ NDIR ppm`), диапазоны `norm / warn / alarm` вынесены в БД `thresholds` и редактируются в «Настройках» | Проверено на 64 приборах в USD (`test_scene_v3.py`), в БД (`test_backend_api.py::test_02`) и в веб-пульте (`ui_05_results.png`, `ui_08_settings.png`) | `sim/instrument_simulator.py`, `tools/isaac/instrument_models.py`, `docs/contracts/SCENE_AND_CV_CONTRACT.md` |
| **§5.1 Эталон и распознанное значение (нулевая утечка)** | `TruthProvider` хранит эталон изолированно от `cv/`; CV читает показания исключительно из RGB-пикселей; в `measurements` сохраняются `recognized_value`, `reference_value` и `recognition_error` | AST-аудит `tests/test_cv_no_truth_leak.py` (4/4 OK); в таблице «Результаты» и отчёте §11.2 выводятся оба значения и ошибка | `tests/test_cv_no_truth_leak.py`, `backend/database.py` |
| **§5.2 Все сценарии отображения**: норма, отклонения, плавный дрейф между обходами, 5 дефектов, воспроизводимость по `seed` | `InstrumentSimulator(seed, mode, run_index)` генерирует воспроизводимые серии, дрейф между обходами #1 и #2, выходы за пороги (`P03G`, `P04T`, `E03C`) и 5 дефектов (`glare`, `occluded`, `display_defect`, `missing`, `blur`) | `test_determinism_and_seed_variation` + `test_all_five_modes_respect_contract_thresholds` + `test_defect_visual_signatures` PASS; кросс-модульный прогон 144 кадра подтвердил 0% ложных на дефектах | `sim/instrument_simulator.py`, `tests/test_scene_v3.py`, `reports/final_verification/cross_cv_sim_results.json` |

---

## §6. Настройка и выполнение миссии

| Требование ТЗ §6 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **§6.1 Два способа подготовки карты**: ручное картирование (`mapping`) и загрузка сохранённой карты (`navigation`) + редактор маршрута на 16 точек | В `SystemManager.start_ros2_stack(mode="navigation"\|"mapping")`, `POST /api/v1/system/ros2/start` (`tools/ros/go2_nav2.sh --site factory_v2 {navigation\|mapping}`) и в экране **«Настройки»** доступны обе кнопки **«Навигация (сохранённая карта)»** и **«Картирование (SLAM вручную)»** (с автоперезапуском Nav2 и диагностикой); в **«Редакторе миссий»** редактируется маршрут по 16 станциям (порядок, поза камеры, чек-лист приборов, `max_retries`, `settle_time_s`) | `test_backend_api.py::test_11_ros2_stack_commands_modes_and_liveness_check` PASS; Chrome CDP `ui_08_settings.png` подтвердил наличие русских кнопок (`hasNav=True, hasMap=True, hasStop=True`); `ui_03_mission_editor.png` PASS | `backend/system_manager.py`, `tools/ros/go2_nav2.sh`, `frontend/src/views/SettingsView.tsx`, `frontend/src/views/MissionEditorView.tsx`, `reports/final_verification/ui_08_settings.png` |
| **§6.2 10-шаговый автономный цикл + возврат и стыковка на зарядной станции** | `mission/manager.py` строго выполняет все 10 шагов: загрузка маршрута и проверка готовности → переход к точке → остановка → `settle_time_s` → захват кадра → распознавание 4 приборов → Quality Gate и повторы (`max_retries`) → запись в БД/Outbox → переход далее → возврат к `[-12.0, -8.3]` и стыковка/зарядка | Сквозной live E2E `full_normal_realtime`: все 16/16 станций пройдены за `71.9 с`, статус `completed_success`, робот пристыкован на зарядке | `mission/manager.py`, `reports/final_verification/e2e_summary.json` |
| **§6.3 Все 14 состояний миссии + автономность и `Outbox` при обрыве связи с пультом** | `mission/fsm.py` реализует все 14 состояний ТЗ §6.3 с русскими названиями и строгой матрицей переходов (`created`, `awaiting_manual_start`, `preparing`, `running`, `paused`, `waiting_for_clear_path`, `intervention_required`, `returning_to_charge`, `charging`, `resuming_unfinished`, `cancelled`, `completed_with_warnings`, `completed_success`, `completed_with_error`); при потере связи с пультом робот продолжает миссию, буферизует данные в `mission/outbox.py` и досылает с 0 дублей | `tests/test_mission_fsm.py` (5/5) + `test_faults_10.py::test_08` + live E2E `tz12_08_comms_drop_outbox` (`unique_measurements=64`, `outbox_pending=0`) **PASS** | `docs/contracts/MISSION_FSM_AND_FAULTS.md`, `mission/fsm.py`, `mission/outbox.py` |

---

## §7. Навигация и реакция на препятствия

| Требование ТЗ §7 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **Локализация на карте и автономное построение пути** | SLAM-карта `sites/factory_v2/nav2/factory_v2.{pgm,yaml}` (WSL2 `slam_toolbox`, 4 444 сканов, `441×682`, `0.05 м/пикс`, RMSE стен `0.0245 м`) + Nav2 AMCL (`go2_nav2_factory_v2.yaml`, домены `44/45`) + граф коридоров и южный обход `bypass` | Все 16 станций и док находятся в свободных ячейках с запасом `≥ 1.012 м`; V1 `factory_hall` (`42/43`) полностью сохранена | `sites/factory_v2/nav2/nav2_calibration.json`, `tools/ros/go2_nav2.launch.py`, `tools/ros/go2_nav2_factory_v2.yaml` |
| **Обход неподвижных препятствий; стоп ≥ 1 м перед динамическим препятствием; ожидание 10 с → объезд; продолжение** | `tools/ros/obstacle_supervisor.py::MotionSafetySupervisor` (единая политика в Mock, Sim и Real): остановка при дистанции `≥ 1.0 м`, таймер ожидания `10.0 с`, автоматическое перепланирование по южному коридору `bypass`, немедленное продолжение при освобождении пути | `tests/test_ros_supervisor.py` (10/10) + `test_faults_10.py::test_01` + live E2E `tz12_01_human_obstacle`: стоп на **`1.05 м ≥ 1.0 м`**, ожидание **`10.1 с ≥ 10.0 с`** → объезд → 16/16 станций; визуально видно в `ui_04_active_mission.png` (`DYNAMIC_OBSTACLE_STOP`) | `tools/ros/obstacle_supervisor.py`, `reports/final_verification/ui_04_active_mission.png`, `e2e_summary.json` |
| **Безопасная остановка при потере локализации / отсутствии маршрута и журналирование** | При всплеске ковариации AMCL или обрыве TF: мгновенный стоп → 3 настраиваемые попытки восстановления → эскалация в `intervention_required`; все остановки, перепланирования и ошибки пишутся в таблицу `events` | `test_ros_supervisor.py` + `test_faults_10.py::test_06` + live E2E `tz12_06_localization_lost` (`escalated=intervention_required`, `final=completed_with_warnings`) **PASS** | `tools/ros/obstacle_supervisor.py`, `tests/test_faults_10.py` |

---

## §8. Компьютерное зрение

| Требование ТЗ §8 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **Тип, bbox, ID станции/прибора, числовое значение, единица, уверенность, статус, ссылки на исходный и размеченный кадры** | Детерминированный стек **AprilTag `tag36h11` + Homography + OpenCV** (без YOLO): аналоговая красная стрелка + PCA, 7-сегментный bitmask + NCC OCR, `housing_fallback` при перекрытом теге, Pillow-аннотатор `cv/annotator.py` | Живой RTX `P01`: **4/4 точно** (`P01C=685.0 ppm`, `P01H=48.0 % RH`, `P01G=4.0 % LEL`, `P01T=59.9 °C`, **45.2 мс**, Tag #9); кросс-модульный `InstrumentSimulator` (576 приборов): **100.0%** читаемых, аналог **nMAE 0.227%**, цифровые **100.0%**, **31.1 мс CPU**; held-out 320 кадров: **99.82%** | `cv/pipeline.py`, `reports/final_verification/scene_p01_cv_annotated.png`, `reports/final_verification/cross_cv_sim_results.json`, `reports/cv_v3_eval/SUMMARY.md` |
| **Запрет подстановки предполагаемого значения (Quality Gate)** | `cv/quality_gate.py` жёстко гарантирует `value = None` и `threshold_status = "unreadable"` (`read_status = "unreadable" \| "not_found"`) при блике, перекрытии, размытии, дефекте экрана или отсутствии прибора | **0.0% (0/80)** ложных уверенных чтений на `InstrumentSimulator` и **0.000% (0/192)** на held-out наборе; `tests/test_cv_pipeline_v3.py` (6/6) + `tests/test_cv_no_truth_leak.py` (4/4) PASS | `cv/quality_gate.py`, `tests/test_cv_pipeline_v3.py` |

---

## §9. База данных

| Требование ТЗ §9 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **Единый сервис данных (SQLite 3 WAL) + все сущности §9.1** | `backend/database.py::DataService` (SQLite 3 в режиме WAL, **13 таблиц**: `users`, `maps`, `routes`, `waypoints`, `stations`, `instruments`, `thresholds`, `missions`, `mission_attempts`, `measurements`, `images`, `events`, `system_settings`) + медиахранилище `data/media/{raw,annotated}` | `test_backend_api.py::test_01_sqlite_wal_and_all_13_tables` + `test_02_auto_seeding` **PASS**; прямых несогласованных обращений к БД из `cv/` или `tools/ros/` нет | `backend/database.py`, `docs/contracts/API_AND_DB_SCHEMA.md` |
| **§9.2 Все обязательные поля измерения и идемпотентность** | Таблица `measurements` содержит: `mission_id`, `route_id`, `waypoint_id`, `station_id`, `instrument_id`, `instrument_type`, `recognized_value`, `reference_value`, `unit`, `captured_at`, `robot_pose_json`, `confidence`, `recognition_error`, `read_status`, `threshold_status`, `raw_image_path`, `annotated_image_path`, `attempt_no`, `error_message`, `client_event_id` (`UNIQUE`) | `test_backend_api.py::test_07_idempotency_on_client_event_id` + `test_faults_10.py::test_07/08` **PASS**: повторная доставка из Outbox после сбоя БД / обрыва связи даёт ровно `64` уникальных измерения (`0` дублей) | `backend/database.py`, `mission/outbox.py`, `tests/test_backend_api.py` |

---

## §10. Пульт управления оператора

| Раздел ТЗ §10 | Реализация в Product V3 (100% на русском языке) | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **Верхняя панель (Zero-CLI)** | Индикаторы `Сервер`, `CV (мс)`, кнопки `Isaac Sim` (порт `8227`), `ROS 2 Nav2` (бейдж `NAV`/`SLAM`), переключатель `Режим` (`Mock` / `Isaac Sim 6.1` / `Go2 EDU`), батарея, `Outbox`, кнопка `Демо-сценарии` и красная `E-STOP` | Проверено в Chrome CDP (`1440×900`): 0 наложений, 0 ошибок консоли | `frontend/src/components/TopBar.tsx`, `reports/final_verification/ui_01_overview.png` |
| **1. Обзор** | Состояние робота, батарея, связь, положение и статус дока, активная миссия, KPI-карточки, мини-карта и живой фотореалистичный RTX-видеопоток камеры Go2 | `ui_01_overview.png` проверен визуально: в окне камеры отображается живой RTX-вид док-станции `GO2 CHARGE`, 0 битых `<img>` | `frontend/src/views/OverviewView.tsx`, `reports/final_verification/ui_01_overview.png` |
| **2. Карта** | 60 FPS Canvas `34×22 м`, позиция и курс Go2, SLAM-подложка, маршруты (основной + `bypass`), 16 станций, LiDAR `/scan`, динамическое препятствие, карточка станции + Lightbox `Оригинал ↔ CV` | `ui_02_map.png` проверен в Chrome CDP (`canvas 828×663`, 0 ошибок) | `frontend/src/views/MapView.tsx`, `reports/final_verification/ui_02_map.png` |
| **3. Редактор миссий** | Настройка единого маршрута по 16 станциям (`R01..V04`), порядок точек, позы камеры, ожидаемые приборы, `max_retries`, `settle_time_s` | `ui_03_mission_editor.png` + `test_backend_api.py::test_05` PASS | `frontend/src/views/MissionEditorView.tsx`, `reports/final_verification/ui_03_mission_editor.png` |
| **4. Активная миссия** | Живое видео + оверлей CV/препятствий, трекер 16 станций, **разделённые команды** (`Старт` / `Пауза` / `Продолжить` / `На зарядку` / `Штатная отмена маршрута` / `БЕЗОПАСНАЯ ОСТАНОВКА E-STOP`), ручное управление **Teleop (WASD/QE)**, лента событий WebSocket | `ui_04_active_mission.png` проверен визуально во время активного сценария `human_obstacle` (оверлей CV `P04` + баннер `ПРЕПЯТСТВИЕ 1.05 м` + `DYNAMIC_OBSTACLE_STOP`) | `frontend/src/views/ActiveMissionView.tsx`, `reports/final_verification/ui_04_active_mission.png` |
| **5. Результаты** | Таблица и галерея карточек (128+ снимков), 7 фильтров, сравнение `Распознано (CV)` vs `Эталон`, кнопки верификации оператором (`Подтвердить` / `Замечание`), Lightbox | `ui_05_results.png`: все 128 `<img>` загружены (`brokenImgs=[]`, 0 HTTP ≥ 400) | `frontend/src/views/ResultsView.tsx`, `reports/final_verification/ui_05_results.png` |
| **6. История прибора** | График `Recharts` с цветными зонами порогов (`Норма / Предупреждение / Авария`), журнал смены статусов, лента фотографий щита | `ui_06_history.png`: `rechartsSvgs=1`, 0 ошибок | `frontend/src/views/InstrumentHistoryView.tsx`, `reports/final_verification/ui_06_history.png` |
| **7. Настройки** | Редактируемые пороги КИП, регламент безопасности (`1.0 м / 10 с / 20%→85% / 3 повтора`), пользователи и роли (`operator`/`admin` с журналом аудита), профили `RobotHAL` и панель **ROS 2 / Nav2** с кнопками **«Навигация (сохранённая карта)»**, **«Картирование (SLAM вручную)»**, **«Остановить ROS 2»** | `ui_08_settings.png` проверен визуально: все контролы ROS 2, профили HAL и пользователи отрисованы без наложений (`hasNav=True, hasMap=True, hasStop=True`) | `frontend/src/views/SettingsView.tsx`, `reports/final_verification/ui_08_settings.png` |
| **8. Отчёты + Демо-панель** | Экран «Отчёты» (§11.1 / §11.2 + PDF/CSV) и выдвижная панель «Демонстрация в 1 клик» (11 сценариев ТЗ §12) | `ui_07_reports.png` (64/64 `<img>` OK) и `ui_09_demo_drawer.png` PASS | `frontend/src/views/ReportsView.tsx`, `frontend/src/components/DemoDrawer.tsx` |

---

## §11. Отчётность

| Требование ТЗ §11 | Реализация в Product V3 | Верификация и фактический результат | Артефакты |
| --- | --- | --- | --- |
| **§11.1 Отчёт о выполнении миссии** (время, маршрут, итог, пройденные/пропущенные/недоступные точки, остановки/перепланирования/вмешательства, ошибки по подсистемам) | `GET /api/v1/reports/mission/{id}` + экспорт `/pdf` (ReportLab с кириллическим TTF) и `/csv` (UTF-8 BOM для Excel) + вкладка в `ReportsView.tsx` | `test_backend_api.py::test_06` + live E2E экспорт: `mission_report.pdf` (**90.9 КБ**, `%PDF-1.4`) и `mission_report.csv` (**15 строк**, UTF-8 BOM) валидны | `backend/reports.py`, `reports/final_verification/mission_report.pdf`, `mission_report.csv`, `ui_07_reports.png` |
| **§11.2 Отчёт об инспекции** (результаты по станциям и приборам, отклонения и непрочитанные, изображение/значение/порог/уверенность, сравнение дельты с предыдущими обходами, статус проверки оператором) | `GET /api/v1/reports/inspection/{id}` + экспорт `/pdf` (со встроенными миниатюрами CV-кадров, статус-бейджами и дельтой относительно предыдущего обхода) и `/csv` | `test_backend_api.py::test_06` + live E2E экспорт: `inspection_report.pdf` (**5.41 МБ**, `%PDF-1.4`, миниатюры CV + дельты) и `inspection_report.csv` (**65 строк**, UTF-8 BOM + кириллица) валидны | `backend/reports.py`, `reports/final_verification/inspection_report.pdf`, `inspection_report.csv` |

---

## §12. Нештатные сценарии (все 10 из 10)

Для каждого нештатного события заранее документированы безопасное состояние, число повторов, уведомление оператору, условие продолжения и итоговый статус миссии (`docs/contracts/MISSION_FSM_AND_FAULTS.md`, `mission/faults.py`), и каждый сценарий проверен и в `tests/test_faults_10.py` (10/10 OK), и в живом HTTP E2E (`reports/final_verification/e2e_summary.json` — 10/10 OK):

| # | Сценарий ТЗ §12 | Формальная политика (безопасное состояние / повторы / продолжение / итог) | Фактический E2E и юнит-результат |
| --- | --- | --- | --- |
| **1** | Движущийся объект перекрыл путь (`human_obstacle`) | Стоп `v=0` на `≥ 1.0 м` (`waiting_for_clear_path`) → ожидание `10.0 с` → перепланирование по южному обходу `bypass` → продолжение → `completed_success` / `completed_with_warnings` | **PASS**: стоп на `1.05 м`, ожидание `10.1 с`, объезд, `16/16` станций (`test_01`, `tz12_01`) |
| **2** | Контрольная точка временно недоступна (`unreachable_station`) | `2` попытки подхода → отметка `unreachable`, событие `WAYPOINT_UNREACHABLE`, уведомление оператора → пропуск точки, продолжение обхода → `completed_with_warnings` | **PASS**: `P02` помечена `unreachable`, пройдены остальные `15/16` станций (`test_02`, `tz12_02`) |
| **3** | Прибор отсутствует или закрыт (`occluded_instrument`) | `max_retries=2` → честный отказ Quality Gate (`value=null`, `unreadable`/`not_found`, 0 подстановок) → продолжение → `completed_with_warnings` | **PASS**: `R02G=unreadable`, `P01T=not_found`, `value=None` (`test_03`, `tz12_03`) |
| **4** | Низкая уверенность / блик / сложное освещение (`glare_challenging`) | `max_retries=2` → при сохранении блика `value=null`, `error="glare"`, `threshold_status="unreadable"` → продолжение → `completed_with_warnings` | **PASS**: `V02H` и `E02G` корректно отклонены с `error=glare`, 0 подстановок (`test_04`, `tz12_04`) |
| **5** | Значение вышло за порог (`gas_leak_overheat`) | Детекция `warning`/`alarm` → приоритетное событие `THRESHOLD_ALARM` + бейдж в UI → продолжение обхода → `completed_with_warnings` | **PASS**: CV достоверно считал `P03G=26.4 % LEL`, `P04T=86.6 °C`, `E03C=1280 ppm` (`test_05`, `tz12_05`) |
| **6** | Потеря локализации (`localization_lost`) | Немедленный стоп → `3` настраиваемые попытки восстановления (`max_localization_retries=3`) → при неудаче `intervention_required` → продолжение после подтверждения оператора → `completed_with_warnings` | **PASS**: эскалация `intervention_required`, после восстановления `completed_with_warnings` (`test_06`, `tz12_06`) |
| **7** | Ошибка записи в базу данных (`db_write_error`) | Событие `DB_WRITE_FAILED` → локальная буферизация в `PersistentOutbox` → идемпотентный `flush` по `client_event_id` после восстановления БД → 0 потерь и 0 дублей | **PASS**: все `64/64` уникальных измерения восстановлены без дублей (`test_07`, `tz12_07`) |
| **8** | Потеря соединения с пультом (`comms_drop`) | Автономное продолжение миссии без остановки, накопление измерений/событий в `Outbox` (янтарный индикатор `Outbox: N` в шапке) → автодосылка при восстановлении связи | **PASS**: автономное завершение, `unique_measurements=64`, `outbox_pending=0` (`test_08`, `tz12_08`) |
| **9** | Низкий моделируемый заряд (`low_battery_charge`) | При `≤ 20%` → `returning_to_charge` → стыковка на `[-12.0, -8.3]` → `charging` до `≥ 85%` → `resuming_unfinished` строго с первой непройденной точки → завершение `16/16` | **PASS**: падение до `18%`, возврат на док, зарядка до `≥ 85%`, продолжение с `R03`, `16/16` станций (`test_09`, `tz12_09`) |
| **10** | Пауза, отмена, E-STOP или ручное вмешательство (`estop`) | Разделение `paused` (штатная пауза + Teleop), `cancelled` (штатная отмена) и `safe_stop` (защёлка E-STOP → `intervention_required`, блокировка `resume` 409 до явного `clear-estop`); аудит каждого действия | **PASS**: `resume_blocked_code=409` при активном E-STOP, аудит команд, финальный статус `cancelled` (`test_10`, `tz12_10`) |

---

## §13–§14. Программная архитектура (8 слоёв), этапы выполнения и Sim-to-Real перенос

### §13. Соответствие 8-слойной архитектуре и контрактам до интеграции

| Слой ТЗ §13 | Реализация и конфигурация (без жёсткой прошивки в код) | Контракт (до интеграции) |
| --- | --- | --- |
| **1. Симулятор** | `scenes/factory_v2.usda`, `tools/isaac/` (NVIDIA Isaac Sim 6.1), `sim/instrument_simulator.py`, `sites/factory_v2/site.json` | `docs/contracts/SCENE_AND_CV_CONTRACT.md` |
| **2. Навигация** | `tools/ros/go2_nav2.launch.py`, `go2_nav2.sh` (`navigation`/`mapping`), `go2_nav2_factory_v2.yaml`, `sites/factory_v2/nav2/` | `docs/contracts/ROS2_INTERFACES.md` |
| **3. Менеджер миссии** | `mission/fsm.py`, `mission/manager.py`, `mission/outbox.py`, `mission/faults.py`, `mission/demo_scenarios.py` | `docs/contracts/MISSION_FSM_AND_FAULTS.md` |
| **4. Компьютерное зрение** | `cv/pipeline.py`, `apriltag_align.py`, `analog_reader.py`, `digital_reader.py`, `quality_gate.py`, `annotator.py` | `docs/contracts/SCENE_AND_CV_CONTRACT.md` |
| **5. Контроль движения** | `tools/ros/obstacle_supervisor.py`, `adapters/{base,mock_go2,sim_go2,real_go2_edu,battery_sim}.py`, `robots/real_go2_edu.json` | `docs/contracts/SIM_TO_REAL_HAL.md` |
| **6. Сервис данных** | `backend/database.py` (SQLite 3 WAL, 13 таблиц), `backend/seed.py`, `backend/reports.py` | `docs/contracts/API_AND_DB_SCHEMA.md` |
| **7. Сервер приложения** | `backend/main.py` (FastAPI REST + WS `/ws/telemetry`, `/ws/events` + MJPEG), `backend/system_manager.py`, `launcher.py` | `docs/contracts/API_AND_DB_SCHEMA.md` |
| **8. Пользовательский интерфейс** | `frontend/` (React 18 + TS + Vite + Tailwind + Recharts, предсобран в `frontend/dist/`) | `docs/contracts/API_AND_DB_SCHEMA.md` |

### §14. Закрытие всех 8 этапов выполнения и готовность Sim-to-Real

| Этап ТЗ §14 | Проверяемый результат | Статус и доказательство |
| --- | --- | --- |
| **1. Проектирование** | Документированные версии ПО, модель Go2, схема сцены, 8 слоёв, 5 контрактов, схема БД | **ГОТОВО** (`docs/DECISIONS.md`, `docs/contracts/*.md`) |
| **2. Симуляционная сцена** | 16 станций, 64 прибора, генерация показаний, препятствия, рабочий NVIDIA, 2 освещения, док зарядки | **ГОТОВО** (`build_factory_v2.py --check`, `check_factory_v2.py`, 9 свежих RTX-рендеров) |
| **3. Базовый робот** | Управление, SLAM-карта (`mapping` + `navigation`), локализация, маршрут, возврат и стыковка на доке | **ГОТОВО** (`sites/factory_v2/nav2/`, `SimGo2Adapter` live @ `8227`, `test_ros_supervisor.py`) |
| **4. Инспекционное действие** | Остановка, стабилизация, поза камеры, честное CV-распознавание, Quality Gate и повторы | **ГОТОВО** (4/4 на live RTX `P01`, 100.0% на `InstrumentSimulator`, 0% ложных на дефектах) |
| **5. Данные и отчёты** | SQLite WAL (13 таблиц), изображения, события, отклонения, история, отчёты §11.1/§11.2 (PDF/CSV) | **ГОТОВО** (`test_backend_api.py`, `mission_report.pdf/csv`, `inspection_report.pdf/csv`) |
| **6. Пульт** | Единый веб-интерфейс (8 экранов + Zero-CLI TopBar + Demo Drawer) на русском языке | **ГОТОВО** (Chrome CDP 9/9 экранов, 0 ошибок, 0 битых `<img>`) |
| **7. Нештатные сценарии** | Все 10 сценариев ТЗ §12 с безопасным и журналируемым поведением | **ГОТОВО** (`tests/test_faults_10.py` 10/10 + live E2E 10/10) |
| **8. Интеграция и Sim-to-Real** | Полный прогон, метрики, исправления, документация, Demo Runbook и руководство переноса на физический Unitree Go2 EDU (`RealGo2EduAdapter` + `robots/real_go2_edu.json`) | **ГОТОВО** (110/110 тестов, `docs/DEMO_RUNBOOK.md`, `docs/SIM_TO_REAL_TRANSFER_GUIDE.md`, ветка `main` V1 `a49c94a` нетронута) |
