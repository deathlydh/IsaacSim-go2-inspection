"""1-Click Demo Scenarios covering all 10 TZ §12 non-standard situations + full normal tour."""
from __future__ import annotations

from typing import Any


DEMO_SCENARIOS: list[dict[str, Any]] = [
    {
        "id": "full_normal",
        "title": "Полный штатный обход",
        "subtitle": "16 станций, 64 прибора в ускоренном демонстрационном темпе",
        "category": "nominal",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §6.2",
        "expected_behavior": (
            "Автономный обход всех 4 зон (Приёмка, Электрощитовая, Водоподготовка, Вентиляция), "
            "распознавание всех 64 приборов с AprilTag-выравниванием, возврат на док и отчёт."
        ),
        "mission_name": "Штатный обход цеха (16 станций)",
    },
    {
        "id": "gas_leak_overheat",
        "title": "Утечка газа и перегрев",
        "subtitle": "Отклонения warning/alarm на P03G (26.4 % LEL), P04T (86.5 °C) и E03C (1280 ppm)",
        "category": "threshold",
        "sim_mode": "mixed",
        "tz_ref": "ТЗ §12.5",
        "expected_behavior": (
            "CV достоверно считывает завышенные показания, формирует приоритетные алерты "
            "THRESHOLD_ALARM, миссия продолжается и завершается со статусом «Завершена с замечаниями»."
        ),
        "mission_name": "Сценарий: Утечка газа и перегрев",
    },
    {
        "id": "glare_challenging",
        "title": "Сложный свет и блик (Quality Gate)",
        "subtitle": "Засветка экрана V02H и E02G при сложном освещении → честный unreadable",
        "category": "cv_quality",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §12.4",
        "expected_behavior": (
            "2 повторные попытки съёмки; при сохранении блика Quality Gate выставляет "
            "value=null, threshold_status='unreadable' без подстановки значений."
        ),
        "mission_name": "Сценарий: Блик и сложное освещение",
    },
    {
        "id": "human_obstacle",
        "title": "Рабочий на пути (стоп ≥ 1 м + 10 с + объезд)",
        "subtitle": "Человек перекрывает северный проход насосной [5.0, 3.78] → обход по южному коридору",
        "category": "safety",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §7, §12.1",
        "expected_behavior": (
            "Полная остановка на дистанции ≥ 1.0 м, статус «Ожидает освобождения пути», "
            "красное кольцо 1 м и таймер 10.0 с на карте → перепланирование через южный обход."
        ),
        "mission_name": "Сценарий: Динамическое препятствие (рабочий)",
    },
    {
        "id": "low_battery_charge",
        "title": "Низкий заряд 18% → док → зарядка → продолжение",
        "subtitle": "Автовозврат при ≤ 20%, стыковка на [-12.0, -8.3], зарядка до 85% и продолжение",
        "category": "battery",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §12.9",
        "expected_behavior": (
            "После первых станций заряд падает до 18% → «Возвращается на зарядку» → «Заряжается» "
            "до 85% → «Возобновляет незавершённую миссию» с первой непройденной точки."
        ),
        "mission_name": "Сценарий: Разряд батареи и подзарядка",
    },
    {
        "id": "comms_drop",
        "title": "Обрыв связи с пультом + Outbox",
        "subtitle": "Потеря канала с UI на 8 с, автономная работа и досылка без дублей",
        "category": "resilience",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §12.8",
        "expected_behavior": (
            "Миссия продолжается автономно, измерения и события накапливаются в локальном Outbox "
            "(индикатор в шапке), после восстановления связи досылаются с 0 дубликатов."
        ),
        "mission_name": "Сценарий: Обрыв связи и Outbox",
    },
    {
        "id": "db_write_error",
        "title": "Ошибка записи в БД + восстановление",
        "subtitle": "Инъекция отказов записи SQLite → буферизация в Outbox → идемпотентный flush",
        "category": "resilience",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §12.7",
        "expected_behavior": (
            "При отказе записи DataService события и измерения сохраняются в локальный Outbox "
            "с событием DB_WRITE_FAILED, после восстановления дозаписываются без потерь и дублей."
        ),
        "mission_name": "Сценарий: Сбой записи в БД",
    },
    {
        "id": "localization_lost",
        "title": "Потеря локализации (3 попытки → эскалация)",
        "subtitle": "Всплеск ковариации AMCL → мгновенный стоп → 3 попытки recovery → вмешательство",
        "category": "safety",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §7, §12.6",
        "expected_behavior": (
            "Немедленная остановка, 3 попытки восстановления локализации, затем переход в "
            "«Требуется вмешательство» с уведомлением оператора и кнопками разрешения."
        ),
        "mission_name": "Сценарий: Потеря локализации",
    },
    {
        "id": "occluded_instrument",
        "title": "Закрытый / снятый прибор",
        "subtitle": "R02G перекрыт (occluded), P01T снят (missing) → 2 повтора → unreadable/not_found",
        "category": "cv_quality",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §12.3",
        "expected_behavior": (
            "После max_retries=2 система фиксирует value=null, read_status='unreadable'/'not_found', "
            "0 подстановок, предупреждение оператору и штатное продолжение маршрута."
        ),
        "mission_name": "Сценарий: Закрытый и снятый приборы",
    },
    {
        "id": "unreachable_station",
        "title": "Временно недоступная точка",
        "subtitle": "Станция P02 заблокирована → 2 попытки подхода → пропуск с замечанием",
        "category": "navigation",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §12.2",
        "expected_behavior": (
            "После 2 безуспешных попыток подхода станция P02 помечается как unreachable, "
            "логируется WAYPOINT_UNREACHABLE, робот продолжает обход остальных 15 станций."
        ),
        "mission_name": "Сценарий: Недоступная контрольная точка",
    },
    {
        "id": "estop",
        "title": "Аварийная остановка (E-STOP)",
        "subtitle": "Мгновенное обнуление скорости, защёлка E-STOP и переход в вмешательство",
        "category": "safety",
        "sim_mode": "normal",
        "tz_ref": "ТЗ §10, §12.10",
        "expected_behavior": (
            "Аппаратно-программная защёлка estop_active=true блокирует любое движение "
            "(включая teleop) до явного сброса оператором кнопкой «Сбросить E-STOP»."
        ),
        "mission_name": "Сценарий: Аварийный E-STOP",
    },
]

DEMO_SCENARIO_MAP: dict[str, dict[str, Any]] = {s["id"]: s for s in DEMO_SCENARIOS}


def list_demo_scenarios() -> list[dict[str, Any]]:
    return [dict(s) for s in DEMO_SCENARIOS]


def get_demo_scenario(scenario_id: str) -> dict[str, Any] | None:
    s = DEMO_SCENARIO_MAP.get(scenario_id)
    return dict(s) if s else None
