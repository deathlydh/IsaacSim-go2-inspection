# Factory V2 Производственный цех

Четыре зоны в помещении 34 × 22 × 6 м и 16 станций. На каждой установлены стрелочный термометр °C, газоанализатор CH₄ в % LEL, гигрометр % RH и прибор CO₂ в ppm. На пяти станциях также находятся восемь дополнительных устройств. Профиль `sites/factory_v2/site.json` связывает станции, приборы, USD-примы и позы съёмки. Показания стенда хранятся в отдельном `evaluation.json`.

- [План и проходы](factory_v2/HALL_PLAN.md)
- [Итоговая проверка, кадры и показатели](factory_v2/POLISHED_REVIEW.md)
- [Результаты расширенного цеха](factory_v2/EXPANDED_REVIEW.md)
- [Исторический отчёт по прототипу 16 × 10 м](factory_v2/REVIEW.md)
- [Источники пяти сторонних 3D-моделей](../assets/third_party/polyhaven/README.md)

## Запуск и сборка

Из Проводника запустите `D:\go2-inspection-factory-v2\start_factory_v2.bat`. Isaac Sim 6.1 открывает отдельную сцену `factory_v2.usda`, Go2 с политикой robot_lab, штатную FrontCamera и LiDAR. Порт Python Server 8227. Стрелки управляют движением, N/M задают поворот. Esc останавливает движение и отменяет проверочный маршрут. Демонстрационный V1 открывается через `D:\go2-inspection\start_factory.bat`.

Сборка из worktree V2, Windows Python 3.12 с OpenUSD. Для OpenUSD из Isaac Sim можно использовать команды ниже.

```powershell
$usd = (Get-ChildItem -Directory 'D:\isaacsim\extscache' -Filter 'omni.usd.libs-*' | Select-Object -First 1).FullName
$env:PYTHONPATH = $usd
$env:PATH = "$usd\bin;$env:PATH"
$runUsd = 'import os,runpy,sys; from pathlib import Path; p=Path(sys.argv.pop(1)).resolve(); sys.path.insert(0,str(p.parent)); dll=os.add_dll_directory(os.path.join(os.environ["PYTHONPATH"],"bin")); runpy.run_path(str(p),run_name="__main__")'
python -c $runUsd tools/isaac/build_factory_v2.py
python -c $runUsd tools/isaac/build_factory_v2.py --check
python -c $runUsd tools/isaac/check_factory_v2.py
python -m unittest discover -s tests -v
```

Сборщик поддерживает `--blockout` для архитектурного каркаса и `--review-baseline` для предварительной геометрии без локального света и сторонней тары. Открывайте новую сцену после штатной остановки. Варианты `lighting` и `indication` переключайте до Play, поскольку перекомпозиция в Play может сбросить backend PhysX.

## Контрольный проход и RGB

Из рабочего каталога V2 при стоящем в парковке Go2:

```powershell
$send = 'D:/isaacsim/skills/isaac-sim-remote/scripts/isaacsim_send.py'
python -X utf8 -I $send --port 8227 --file tools/isaac/review_factory_v2.py
python -X utf8 -I $send --port 8227 --timeout 180 --file tools/isaac/review_factory_v2.py --arg "action='views'" --arg "run_id='polished_review'"
python -X utf8 -I $send --port 8227 --timeout 90 --file tools/isaac/review_factory_v2.py --arg "action='metrics'" --arg "run_id='polished_review'"
python -X utf8 -I $send --port 8227 --fire-and-forget --file tools/isaac/review_factory_v2.py --arg "action='walk'" --arg "run_id='polished_review'"
```

Проход проверяет авторские точки по world-позе из Isaac и выдаёт ограниченные команды скоростей. `walk.json` пишется по ходу проверки, включая фактические остановки, кадры, контакты и результат. Дождитесь поля `final_command` перед следующим эпизодом. Для повторного прохода и снимков используйте новый `run_id`.

## LiDAR и передача Nav2

Isaac V2 публикует в домене 44. Штатный relay переносит темы в ROS 2 Humble, домен 45.

```bash
cd /mnt/d/go2-inspection-factory-v2
source /opt/ros/humble/setup.bash
python3 tools/ros/wsl_go2_relay.py --windows-python /mnt/c/Users/Admin/AppData/Local/Programs/Python/Python312/python.exe --kit-domain 44 --wsl-domain 45
```

Во втором терминале Humble начните запись до запуска маршрута. Пишите на файловую систему WSL, завершите запись Ctrl+C и перенесите закрытый rosbag с метаданными в каталог ревью. Перед закрытием записи SQLite избегайте конкурентных чтений.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=45
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/ros/go2_fastdds_udp.xml"
ros2 bag record -o /tmp/factory_v2_polished_review /scan /tf /tf_static /odom /clock
```

После переноса:

```bash
python3 tools/ros/factory_v2_scan_review.py reports/factory_v2/polished_review/rosbag reports/factory_v2/polished_review/scan_*.json
```

Используйте `world_waypoints`, `stations`, исходные сканы и цепочку `odom → base_link → lidar_link` для построения новой карты и привязки целей в `map`. CV, Nav2 и динамическое перекрытие проверяются отдельно.
