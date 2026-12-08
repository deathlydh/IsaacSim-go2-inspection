# Контракт 3: Конечный автомат миссии (14 состояний) и политика 10 нештатных сценариев

## 1. Все 14 состояний миссии (ТЗ §6.3)

| # | Ключ состояния (`status`) | Русское название (`ru`) | Тип |
|---|---|---|---|
| 1 | `created` | Создана | Начальное |
| 2 | `awaiting_manual_start` | Ожидает ручного запуска | Ожидание |
| 3 | `preparing` | Подготовка | Активное |
| 4 | `running` | Выполняется | Активное |
| 5 | `paused` | Приостановлена | Управляемая пауза |
| 6 | `waiting_for_clear_path` | Ожидает освобождения пути | Динамическое препятствие |
| 7 | `intervention_required` | Требуется вмешательство | Безопасная остановка / эскалация |
| 8 | `returning_to_charge` | Возвращается на зарядку | Энергоменеджмент |
| 9 | `charging` | Заряжается | Энергоменеджмент |
| 10 | `resuming_unfinished` | Возобновляет незавершённую миссию | Восстановление после зарядки |
| 11 | `cancelled` | Отменена | Терминальное |
| 12 | `completed_with_warnings` | Завершена с замечаниями | Терминальное |
| 13 | `completed_success` | Завершена успешно | Терминальное |
| 14 | `completed_with_error` | Завершена с ошибкой | Терминальное |

## 2. Таблица допустимых переходов

- `created` → `awaiting_manual_start`, `preparing`, `cancelled`
- `awaiting_manual_start` → `preparing`, `cancelled`
- `preparing` → `running`, `intervention_required`, `cancelled`, `completed_with_error`
- `running` → `paused`, `waiting_for_clear_path`, `intervention_required`, `returning_to_charge`, `cancelled`, `completed_success`, `completed_with_warnings`, `completed_with_error`
- `paused` → `running`, `cancelled`, `intervention_required`, `returning_to_charge`
- `waiting_for_clear_path` → `running`, `paused`, `intervention_required`, `cancelled`, `returning_to_charge`
- `intervention_required` → `running`, `paused`, `returning_to_charge`, `cancelled`, `completed_with_error`
- `returning_to_charge` → `charging`, `paused`, `intervention_required`, `cancelled`, `completed_with_error`
- `charging` → `resuming_unfinished`, `completed_success`, `completed_with_warnings`, `cancelled`, `intervention_required`
- `resuming_unfinished` → `running`, `paused`, `intervention_required`, `cancelled`, `completed_with_error`
- Терминальные (`cancelled`, `completed_success`, `completed_with_warnings`, `completed_with_error`): выходов нет.

## 3. Автономный 10-шаговый цикл (ТЗ §6.2)

1. Загрузить маршрут и проверить готовность подсистем (`preparing`).
2. Перейти к очередной непройденной точке (`running`).
3. Занять позу съёмки и остановиться (`vx=vy=wz=0`).
4. Дождаться стабилизации изображения (`settle_time_s`).
5. Получить RGB-кадр и найти приборы через `cv/pipeline.py`.
6. Определить типы, значения, единицы и пороговые статусы.
7. Проверить качество: при `unreadable`/`not_found` — повторить съёмку до `max_retries` (по умолчанию 2).
8. Сохранить измерения, кадры и события через `DataService` (или в локальный `Outbox` при обрыве связи/БД).
9. Перейти к следующей точке.
10. После прохождения всех точек вернуться к зарядной станции `[-12.0, -8.3]` (`returning_to_charge`) → состыковаться (`charging`) → выставить итог (`completed_success` / `completed_with_warnings`).

## 4. Строгое разделение команд оператора (ТЗ §10, §12)

- **Пауза (`pause`)**: штатное обнуление скорости, сохранение текущей точки, состояние `paused`; продолжается кнопкой «Продолжить».
- **Штатная отмена (`cancel`)**: штатное завершение маршрута с остановкой робота, состояние `cancelled`, терминальное.
- **Безопасная остановка (`safe_stop` / E-STOP)**: мгновенное обнуление скорости с аппаратным/программным защёлкиванием `estop_active=true`, переход в `intervention_required`; движение запрещено до явного сброса `clear-estop`.
- **Ручное управление (`manual_teleop`)**: разрешено в `paused` / `intervention_required` / без активной миссии; каждая серия команд журналируется в `events` (`category="operator"`).

## 5. Формальная матрица 10 нештатных сценариев (ТЗ §12)

| # | Сценарий | Безопасное состояние | Повторы / таймер | Уведомление оператору | Условие продолжения | Итог миссии |
|---|---|---|---|---|---|---|
| 1 | Движущийся объект перекрыл путь (человек) | Полная остановка на дистанции **≥ 1.0 м**, `waiting_for_clear_path` | Ожидание **10.0 с**, затем перепланирование через южный обход (`bypass`) | Warning `DYNAMIC_OBSTACLE_STOP` + красный маркер 1 м и таймер на карте | Освобождение пути или успешный объезд | `completed_success` (или `completed_with_warnings` при длительной задержке) |
| 2 | Точка временно недоступна | Остановка у границы безопасного пути | `2` попытки перепланирования/подхода | Warning `WAYPOINT_UNREACHABLE` | Пометка точки `unreachable`, переход к следующей станции | `completed_with_warnings` |
| 3 | Прибор отсутствует или закрыт (`missing` / `occluded`) | Робот остаётся на точке съёмки | `max_retries` (по умолчанию 2) | Warning `INSTRUMENT_UNREADABLE` / `INSTRUMENT_NOT_FOUND` | Запись `value=null`, `threshold_status="unreadable"` (0 подстановок!), продолжение маршрута | `completed_with_warnings` |
| 4 | Низкая уверенность CV / блик / битый экран | Робот на точке съёмки | `max_retries` (2) с лёгким сдвигом/повторным кадром | Warning `CV_LOW_CONFIDENCE` / `CV_GLARE` | Если не улучшилось — запись `unreadable` (`value=null`), продолжение | `completed_with_warnings` |
| 5 | Значение вышло за порог (`warning` / `alarm`) | Штатный режим (при аварии — приоритетный алерт) | `0` (показание достоверно) | Warning / Critical `THRESHOLD_ALARM` + алерт в шапке | Автоматическое продолжение обхода с записью отклонения | `completed_with_warnings` |
| 6 | Потеря локализации | Немедленная остановка (`vx=vy=wz=0`) | `max_localization_retries` (`3` в настройках) | Critical `LOCALIZATION_LOST` → `INTERVENTION_REQUIRED` | Успешное восстановление локализации либо действие оператора (`resolve-intervention` / телеоперация) | `completed_with_warnings` (после восстановления) или `completed_with_error` |
| 7 | Ошибка записи в БД | Безопасная буферизация в локальный `Outbox` | `3` экспоненциальных повтора, затем отложенный flush | Error `DB_WRITE_FAILED` | Успешный flush при восстановлении БД без дублей (`client_event_id`) | `completed_with_warnings` (при восстановлении) или `completed_with_error` (если критический сбой не устранён) |
| 8 | Потеря соединения с пультом (`comms_drop`) | Продолжение автономной миссии (`running`) | Локальный `Outbox` + периодический heartbeat | Warning `COMMS_LOST` → Info `COMMS_RESTORED` | Автоматическая досылка всех накопленных измерений/событий без дублей | `completed_success` / `completed_with_warnings` |
| 9 | Низкий заряд батареи (`≤ 20%`) | Приостановка обхода, `returning_to_charge` → `charging` | Зарядка до `≥ 85%` | Warning `BATTERY_LOW_RETURN` → Info `BATTERY_CHARGED_RESUMING` | Переход в `resuming_unfinished` → продолжение с **первой непройденной точки** | `completed_success` / `completed_with_warnings` |
| 10 | Пауза, отмена, E-STOP или ручное вмешательство | `paused` / `cancelled` / `intervention_required` | Не применимо | Info/Critical `OPERATOR_*` с указанием `actor` | Явная команда оператора (`resume` / `clear-estop` / `resolve-intervention`) | `cancelled` или итог после продолжения |
