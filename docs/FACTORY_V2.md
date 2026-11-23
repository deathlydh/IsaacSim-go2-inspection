# Насосно-вентиляционный участок Factory V2

## План

Чистый внутренний габарит 16 × 10 м. Координаты в метрах в системе USD world, пол z = 0, +Z вверх. Yaw в градусах от +X против часовой стрелки при взгляде сверху. Робот смотрит вдоль своего +X.

```text
+Y, север
 5  ┌─────────────── шкафы управления ─────────────────────┐
    │                                                      │
2.8 │  B ───────── W ──── рабочий ход ──────── E ─→ PUMP   │
    │  ↑           │    ┌────────────────┐     │          │
 0  │  │      ║    │    │ насосный модуль│     │          │
    │  │      ║    │    └────────────────┘     │          │
-3  │  A↑     ║    └────────── обход ──────────┘ → VENT   │
    │ зарядка ║                                   стеллаж │
-5  └─────────╨───────────────────────────────────────────┘
   -8        -4   -2.6 -1.5           3.5    5.15          8  +X
```

- Старт A (-6, -3.2), yaw +90°. За перегородкой маршрут поворачивает через B (-6, 2.8).
- W (-2.6, 2.8) и E (5.15, 2.8) соединяет северный рабочий проход. Обход идёт через (-2.6, -3.0) и (5.15, -3.0).
- Остановки PUMP (5.15, 2.8) и VENT (5.15, -2.65), обе yaw 0°. Лицевые поверхности на высоте 0.62 м, нормаль −X. Точные номиналы в профиле площадки. Измеренные world-позы штатной съёмки находятся в `verified_stops.json` рядом с профилем.
- Место будущей блокировки северного хода x от 0.5 до 1.1, y от 1.25 до 4.99. Контур временного перекрытия. Номинальная точка для будущего человекоподобного объекта (0.8, 2.8). Южный путь остаётся свободным.
- Проектный радиус робота в плане 0.55 м с учётом корпуса и шага, плюс 0.30 м на отклонение центра. Это консервативный расчётный допуск, который следует сверить по живому прогону.
- Западная горловина между x = −3.70 и −1.50 имеет ширину 2.20 м. Восточный выход между x = 3.50 и 6.67 имеет консервативную ширину 3.17 м. Северный проход до шкафов имеет 3.00 м, южный до южной стены 3.75 м. Для остановок проверяется запас до лицевой части оборудования отдельно.

## Запуск

Откройте `start_factory_v2.bat` из отдельного worktree. Стрелки управляют ходом и боковым смещением, N/M поворачивают, Esc обнуляет команду. Симулятор запускает штатные robot_lab и FrontCamera. Запуск V1 выполняется через `D:\go2-inspection\start_factory.bat`.

Профиль V2 описывает позы в world и маршруты для проверки сцены. Для Nav2 нужно построить новую карту из живого скана и откалибровать цели в map. Динамическое препятствие, остановка с зазором, ожидание и перепланирование проверяются на отдельном этапе.

## Пересборка и варианты

Используйте Python 3 с OpenUSD (модуль `pxr`) и выполните из корня V2:

```powershell
python tools/isaac/build_factory_v2.py
python tools/isaac/build_factory_v2.py --check
```

Для упрощённой сцены используйте `python tools/isaac/build_factory_v2.py --blockout` и `start_factory_v2.bat blockout`. Сборщик генерирует USD, метаданные spawn и профиль. Геометрия и материалы авторские, внешних ссылок сцена не содержит. Модель Go2 и политика загружаются прежним способом. На `/World` набор вариантов `lighting` переключает `normal` и `challenging`, а `indication` переключает `normal` и `deviation`. Значения для стендовой оценки хранятся в `evaluation.json`. Выбирайте варианты до Play. Перекомпозиция варианта во время Play сбрасывала PhysX tensors в Isaac 6.1.

Камеры в `/World/Review` используются для осмотра сцены. Кадры приборов снимаются штатной `/World/Robot/base/front_camera/rgb`.

## Контрольный прогон в Isaac

Порт Python Server этого запускателя 8227. Из PowerShell в рабочем каталоге V2 выполните команды при открытой сцене и Go2 в парковке. Используйте новый каталог прогона для каждого прохода.

```powershell
$kitSend = 'D:/isaacsim/skills/isaac-sim-remote/scripts/isaacsim_send.py'
python -X utf8 -I $kitSend --port 8227 --file tools/isaac/review_factory_v2.py
python -X utf8 -I $kitSend --port 8227 --timeout 150 --file tools/isaac/review_factory_v2.py --arg "action='views'" --arg "run_id='review'"
python -X utf8 -I $kitSend --port 8227 --timeout 90 --file tools/isaac/review_factory_v2.py --arg "action='metrics'" --arg "run_id='review'"
python -X utf8 -I $kitSend --port 8227 --fire-and-forget --file tools/isaac/review_factory_v2.py --arg "action='walk'" --arg "run_id='review'"
python -X utf8 -I $kitSend --port 8227 --timeout 150 --file tools/isaac/capture_factory_v2_challenge.py --arg "run_id='review'"
```

Скрипт прохода использует world-позу из Isaac и штатные команды скорости через KitIO. По окончании обнуляет команду и освобождает управление. Длинный проход пишет промежуточные результаты в `walk.json`. Дождитесь поля `final_command` перед следующим эпизодом. Для отмены нажмите Esc внутри Isaac. Вариант сложного света снимается в отдельном статическом эпизоде, старт которого берётся из фактической позы штатного прохода. Тем же скриптом снимается дополнительный кадр VENT на 0,20 м дальше от панели. Затем сцену восстанавливают с роботом в парковке.

Для офлайн-проверок OpenUSD без запуска Kit можно использовать pxr из установленного Isaac 6.1 с Windows Python 3.12.

```powershell
$usd = (Get-ChildItem -Directory 'D:\isaacsim\extscache' -Filter 'omni.usd.libs-*' | Select-Object -First 1).FullName
$env:PYTHONPATH = $usd
$env:PATH = "$usd\bin;$env:PATH"
python -c 'import os,runpy; dll=os.add_dll_directory(os.path.join(os.environ["PYTHONPATH"],"bin")); runpy.run_path("tools/isaac/build_factory_v2.py",run_name="__main__")' --check
python -c 'import os,runpy; dll=os.add_dll_directory(os.path.join(os.environ["PYTHONPATH"],"bin")); runpy.run_path("tools/isaac/check_factory_v2.py",run_name="__main__")'
```

## LiDAR и передача участка для картирования

V2 запускает штатный датчик и ROS-мост в домене 44. Подключите штатный relay в Ubuntu 22.04, чтобы получить топики в домене Humble 45. Каталоги и домены можно подставить в команды существующего handoff.

```bash
cd /mnt/d/go2-inspection-factory-v2
source /opt/ros/humble/setup.bash
python3 tools/ros/wsl_go2_relay.py --windows-python /mnt/c/Users/Admin/AppData/Local/Programs/Python/Python312/python.exe --kit-domain 44 --wsl-domain 45
```

Во втором терминале Humble из каталога V2 запустите запись перед проходом. Завершите запись Ctrl+C до смены сцены или нового эпизода, чтобы метки симулятора принадлежали одной временной шкале.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=45
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/ros/go2_fastdds_udp.xml"
ros2 bag record -o reports/factory_v2/review/rosbag /scan /tf /tf_static /odom /clock
python3 tools/ros/factory_v2_scan_review.py reports/factory_v2/review/rosbag reports/factory_v2/review/scan_*.json
```

Коллайдер пола заканчивается при z = 0. Рабочие стены, перегородка, базы, шкафы и корпуса панелей пересекают номинальный диапазон высоты плоскости 0,45–0,65 м. Этот диапазон проверяется статически и охватывает типичную высоту стоящего Go2 с монтажным смещением 0,20 м. При наклоне тела ориентируйтесь на записанный TF. Разметка ниже плоскости. Ограждения стоят над габаритом островного коллайдера и внутри его плана. Кабельные подвесы и воздуховод проходят над оборудованием у стен, основной просвет свободен. Мелкие выступы экранов и дверей шкафов вне расчётного коридора.

Следующий этап начинает построение map по `/scan` и TF `odom → base_link → lidar_link`. Используйте `world_waypoints` и `stations` из профиля как исходные значения для привязки, затем проверьте AMCL и переизмерьте цели в map. Записывайте новый эпизод при изменении карты и переинициализации локализации. Карта V1 проектно относится к другой геометрии.

См. [визуальную проверку и результаты контрольного прогона](factory_v2/REVIEW.md).
