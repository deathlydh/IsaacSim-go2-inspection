# Приёмка Factory V2

Цех 34 × 22 × 6 м. В четырёх зонах установлены 16 комплектов. Всего установлено 72 прибора, включая 64 обязательных и 8 дополнительных. Из дополнительных пять аналоговые. Вместе с 16 обязательными термометрами в сцене 21 аналоговый прибор. USD, профиль площадки и эталонные значения строятся одним генератором.

## Журнал визуального ревью

| Узел | Причина и правка | Кадры |
|---|---|---|
| Стык электрощитовой за оранжевой трубой | Между коллайдерами `Structure/ElectricalEast` и `Structure/ElectricalEnd` был зазор 0,335 м по X. Сведены обе грани и выровнено основание по z = 0. Угловое примыкание закрыто с обеих сторон. | [Снаружи до](../../reports/factory_v2/polish_before/JointSouth.png), [после](../../reports/factory_v2/polished_verification/JointSouth.png), [изнутри до](../../reports/factory_v2/polish_before/JointNorth.png), [после](../../reports/factory_v2/polished_verification/JointNorth.png) |
| Тёмные линии пола и разметка | Тёмная сетка — конструктивные швы `FloorDetail/SeamX*` и `FloorDetail/SeamY*`. Краска была набрана пересекавшимися почти копланарными полосами. Линии сгруппированы в неперекрывающиеся грани внутри каждого маршрута. Стрелки, полосы и рамки разнесены по высоте на доли миллиметра. В промежуточной сборке увеличенный отступ от пола дал тень. Снижен отступ и выключено отбрасывание тени для краски. | [До](../../reports/factory_v2/polish_before/PaintA.png), [промежуточный кадр](../../reports/factory_v2/polish_markings_before/PaintA.png), [после A](../../reports/factory_v2/polished_verification/PaintA.png), [после B](../../reports/factory_v2/polished_verification/PaintB.png) |
| Тёмный низ светильника P03 | Были корпус и свет, снизу виднелась сплошная тёмная планка. Добавлены рассеиватель, поперечина, кронштейн, зажимы и кабель. Прямоугольный источник совмещён с рассеивателем и наклонён к приборам. | [Спереди до](../../reports/factory_v2/polish_before/P03Front.png), [после](../../reports/factory_v2/polished_verification/P03Front.png), [сбоку до](../../reports/factory_v2/polish_before/P03Side.png), [после](../../reports/factory_v2/polished_verification/P03Side.png) |
| Блик E02 | Стальной лист отражал источник над приборной панелью. Материал дверцы сделан матовым, источник перенесён ближе и ниже, снижена отражённая составляющая. | [Спереди до](../../reports/factory_v2/polish_before/E02Front.png), [после](../../reports/factory_v2/polished_verification/E02Front.png), [сбоку до](../../reports/factory_v2/polish_before/E02Side.png), [после](../../reports/factory_v2/polished_verification/E02Side.png) |
| Потолок и крепление оборудования | Видимая светящаяся поверхность добавлена под корпусом 20 потолочных светильников между подвесами. Проверены опоры, кабельный лоток, насосные коллекторы и проходы рядом с ними. | [Потолок до](../../reports/factory_v2/polish_before/Ceiling.png), [после](../../reports/factory_v2/polished_verification/Ceiling.png), [насосная](../../reports/factory_v2/polished_verification/isaac_Water.png) |
| Термометр V03 | Термометр сдвинут к центру на 55 мм, центры соседних приборов скорректированы. Рабочая ось Go2 отнесена от оборудования на 0,30 м. | [FrontCamera до](../../reports/factory_v2/expanded_verification/front_V03.png), [ракурс после](../../reports/factory_v2/polished_verification/V03Frame.png) |
| Термометр V04 | Пьедестал ресивера перекрывал правые деления. Пост и стоп-поза сдвинуты вдоль ряда на 0,42 м, свободный сектор подтверждён камерой. | [До](../../reports/factory_v2/polish_v04_before/Nominal_V04.png), [после](../../reports/factory_v2/polished_verification/front_V04.png) |
| Рейка P04 | В первом визуальном проходе обнаружены совпадающие лицевые плоскости рейки и панели. Рейка смещена на 20 мм, шкала и граница жидкости видны. | [Промежуточный кадр](../../reports/factory_v2/polish_intermediate/P03Side.png), [после](../../reports/factory_v2/polished_verification/P04Rail.png) |
| R04, E03 и V02 | Верстак перекрывал термометр R04. Панель и остановка перенесены вдоль стены на 0,51 м. Единица амперметра вынесена из зоны хода стрелки и цифры шкал увеличены. У V02 на лицевой стороне появились два цветных отвода. | [R04 до](../../reports/factory_v2/polish_framing_before/front_R04.png), [R04 после](../../reports/factory_v2/polished_verification/front_R04.png), [E03 до](../../reports/factory_v2/polish_framing_before/E03Calibrated.png), [E03 после](../../reports/factory_v2/polished_verification/front_E03.png), [V02 до](../../reports/factory_v2/polish_framing_before/V02Calibrated.png), [V02 после](../../reports/factory_v2/polished_verification/front_V02.png) |
| Реалистичные корпуса оборудования | Модели Poly Haven добавлены на монтажную пластину с кабельным подводом между E01 и E02 и на стену у AHU. Вентиляционные блоки отнесены от рабочей траектории. | [Электрощит](../../reports/factory_v2/polished_verification/isaac_Electrical.png), [вентиляционные блоки](../../reports/factory_v2/polished_verification/AirCondensers.png), [источники и лицензия](../../assets/third_party/polyhaven/README.md) |

[Масштабный план](polished_plan.png) · [Вид сверху в Isaac](../../reports/factory_v2/polished_verification/isaac_Plan.png) · [Обзор](../../reports/factory_v2/polished_verification/isaac_Overview.png) · [Приёмка](../../reports/factory_v2/polished_verification/isaac_Receiving.png) · [Парковка](../../reports/factory_v2/polished_verification/isaac_Dock.png) · [Вентиляция](../../reports/factory_v2/polished_verification/isaac_Air.png) · [Развилка](../../reports/factory_v2/polished_verification/isaac_Split.png) · [Южный обход](../../reports/factory_v2/polished_verification/isaac_Bypass.png).

## Дополнительные приборы

| ID | Прибор и подвод | Штатное значение | Отклонение |
|---|---|---:|---:|
| P02B | Манометр на отборе нагнетательного коллектора, круглая шкала 0–10 bar | 4 bar | 8 bar |
| P02K | Вакуумметр на отборе всасывающего коллектора, −100…0 kPa | −40 kPa | −80 kPa |
| P04L | Вертикальное стекло с двумя отводами к баку, 0–100% | 65% | 30% |
| V02D | Дифманометр с двумя линиями отбора у фильтра, 0–500 Pa | 150 Pa | 375 Pa |
| E03A | Амперметр в прямоугольном корпусе с дуговой шкалой, 0–80 A | 38 A | 72 A |
| P02F | Дисплей расходомера с подводом к коллектору | 14,6 m³/h | 8,2 m³/h |
| E03M | Щитовой измеритель напряжения и частоты с двумя строками | 231 V и 50,0 Hz | 207 V и 48,8 Hz |
| R02W | Индикатор над платформой весов | 128,4 kg | 236,7 kg |

Температура имеет металлический обод и стрелку, CH₄ — жёлтый корпус с решёткой, гигрометр — корпус с прорезями и зондом, CO₂ — отдельный серый корпус со светодиодом. Эталонные показания содержатся только в [данных симуляции](../../sites/factory_v2/evaluation.json). [Профиль площадки](../../sites/factory_v2/site.json) связывает ID, тип, единицу и USD-прим с позой съёмки.


## Контрольный проход

Go2 вышел из парковки и вернулся в неё с отклонением 0,134 м. Выполнены все 41 сегментов, включая основной ход, южный обход и остановки во всех четырёх зонах. Протяжённость по замерам позы составила 149,0 м. Ограничение скорости — 0,48 м/с. Минимальный фактический зазор от центра до коллайдера составил 0,952 м, после вычета радиуса корпуса и лап 0,55 м осталось 0,402 м. Ширина портала электрощитовой 2,99 м. Зарегистрировано 268522 событий контакта с полом и 0 контактов с оборудованием. Итоговая команда скоростей `[0, 0, 0]`.

[Траектория, этапы и команды](../../reports/factory_v2/polished_verification/walk.json) · [Сводка](../../reports/factory_v2/polished_verification/walk_summary.json) · [Коллайдеры и проверка коридора](../../reports/factory_v2/polished_verification/geometry.json).

## Оригиналы FrontCamera

Каждое изображение снято после остановки Go2 во время этого прохода. Связи «фактическая поза → исходное изображение → видимые ID» записаны в [файле проверенных остановок](../../sites/factory_v2/polished_verified_stops.json). Координаты в world, угол курса измеряется против часовой стрелки от +X.

- **Приёмка** · [R01](../../reports/factory_v2/polished_verification/front_R01.png) · [R02](../../reports/factory_v2/polished_verification/front_R02.png) · [R03](../../reports/factory_v2/polished_verification/front_R03.png) · [R04](../../reports/factory_v2/polished_verification/front_R04.png)
- **Электрощитовая** · [E01](../../reports/factory_v2/polished_verification/front_E01.png) · [E02](../../reports/factory_v2/polished_verification/front_E02.png) · [E03](../../reports/factory_v2/polished_verification/front_E03.png) · [E04](../../reports/factory_v2/polished_verification/front_E04.png)
- **Насосная** · [P01](../../reports/factory_v2/polished_verification/front_P01.png) · [P02](../../reports/factory_v2/polished_verification/front_P02.png) · [P03](../../reports/factory_v2/polished_verification/front_P03.png) · [P04](../../reports/factory_v2/polished_verification/front_P04.png)
- **Вентиляция** · [V01](../../reports/factory_v2/polished_verification/front_V01.png) · [V02](../../reports/factory_v2/polished_verification/front_V02.png) · [V03](../../reports/factory_v2/polished_verification/front_V03.png) · [V04](../../reports/factory_v2/polished_verification/front_V04.png)


В живом кадре E03 верхняя кромка корпуса амперметра осталась за границей, при этом вся шкала и обозначение A видны. В живом кадре P04 видна граница уровня и все значения шкалы, но знак процента частично обрезан. Для этих двух постов дополнительно проверены отдельные позы с плановым просветом не менее 0,85 м от оси подхода до коллайдера. [E03 целиком](../../reports/factory_v2/polished_verification/framing_E03/front_E03_framing_E03.png) · [P04 целиком](../../reports/factory_v2/polished_verification/framing_P04/front_P04_framing_P04.png).

[Разметка в движении](../../reports/factory_v2/polished_verification/moving_paint_00.png) · [последующий кадр](../../reports/factory_v2/polished_verification/moving_paint_05.png). Всего шесть кадров с текущими координатами, номерами рендера и скоростью в `walk.json`.

В отдельном эпизоде Go2 установлен в записанную позу P02. Включены режим `challenging` и сценарий `deviation`. [Исходный кадр](../../reports/factory_v2/polished_verification/challenging/front_P02_challenging.png) · [Параметры эпизода](../../reports/factory_v2/polished_verification/challenging/capture.json).

## LiDAR и производительность

В записи Humble есть 4204 ожидаемых отметок скана на интервале прохода, 720 лучей в сообщении. Пропущенных отметок 0, дубликатов 0. Средняя частота приёма по настенным часам 3,67 Гц. CSV сверены с лучами Isaac по точным отметкам времени и цепочке `odom → base_link → lidar_link`. Время получения сообщений шло в обратном порядке относительно отметок сканов в 1365 соседних парах. Покрытие проверено по отметкам сообщений.

[Запись ROS 2](../../reports/factory_v2/polished_verification/rosbag) · [Покрытие](../../reports/factory_v2/polished_verification/rosbag_coverage.json) · [Сверка TF и сканов](../../reports/factory_v2/polished_verification/rosbag_scan_tf.log).

Замеры выполнены на стоящем Go2 с включённым Play, ROS, основным viewport и FrontCamera (оба 1280 × 720). Положение основной камеры, сцена запуска и параметры политики одинаковые для замеров. Длительность — 12,03 с на исходном `08f9dae` и 12,00 с на итоговом USD.

| Показатель | 08f9dae | Итог | Изменение |
|---|---:|---:|---:|
| Основной viewport, кадров/с | 19,95 | 19,17 | -3,9% |
| FrontCamera, кадров/с | 3,99 | 3,75 | -6,0% |
| RTF | 0,397 | 0,382 | -3,9% |
| Kit /scan, Гц | 3,99 | 3,83 | -3,9% |

[Исходные замеры](../../reports/factory_v2/polish_before/metrics.json) · [Итоговые замеры](../../reports/factory_v2/polished_verification/metrics.json) · [40 тестов](../../reports/factory_v2/polished_verification/unittest.log) · [Проверка генератора](../../reports/factory_v2/polished_verification/builder-check.log).

Для карты Nav2 доступны профиль world, записанная одометрия, исходные сканы и TF. Для CV доступны исходные RGB-кадры, фактические позы камеры, типы приборов и отдельные значения стенда для оценки. Тяжёлые снимки, трассы и rosbag хранятся локально в отчётах прогона.

Прежняя демонстрация проверена запуском D:\go2-inspection\start_factory.bat. В режиме Play открылась сцена factory_hall.usda, Go2 и FrontCamera 1280 × 720 готовы. Основная ветка осталась на a49c94a. [Журнал запуска V1](../../reports/factory_v2/polished_verification/v1_startup.json).
