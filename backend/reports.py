"""TZ §11 Reports (Mission Execution Report §11.1 + Inspection Report §11.2) + Cyrillic PDF & UTF-8 BOM CSV."""
from __future__ import annotations

import csv
from datetime import datetime
import io
from pathlib import Path
from typing import Any

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    Image as RLImage,
    Paragraph,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)

from backend.database import DataService
from mission.fsm import get_state_label_ru


_FONTS_REGISTERED = False
FONT_REGULAR = "Helvetica"
FONT_BOLD = "Helvetica-Bold"


def _ensure_cyrillic_fonts() -> tuple[str, str]:
    """Register Windows Cyrillic TrueType fonts for ReportLab with graceful fallback."""
    global _FONTS_REGISTERED, FONT_REGULAR, FONT_BOLD
    if _FONTS_REGISTERED:
        return FONT_REGULAR, FONT_BOLD
    _FONTS_REGISTERED = True

    reg_candidates = [
        (r"C:\Windows\Fonts\arial.ttf", "ArialCyr"),
        (r"C:\Windows\Fonts\segoeui.ttf", "SegoeUICyr"),
        (r"C:\Windows\Fonts\calibri.ttf", "CalibriCyr"),
        ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "DejaVuSansCyr"),
    ]
    bold_candidates = [
        (r"C:\Windows\Fonts\arialbd.ttf", "ArialCyr-Bold"),
        (r"C:\Windows\Fonts\segoeuib.ttf", "SegoeUICyr-Bold"),
        (r"C:\Windows\Fonts\calibrib.ttf", "CalibriCyr-Bold"),
        ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "DejaVuSansCyr-Bold"),
    ]
    for path, name in reg_candidates:
        if Path(path).is_file():
            try:
                pdfmetrics.registerFont(TTFont(name, path))
                FONT_REGULAR = name
                break
            except Exception:
                pass
    for path, name in bold_candidates:
        if Path(path).is_file():
            try:
                pdfmetrics.registerFont(TTFont(name, path))
                FONT_BOLD = name
                break
            except Exception:
                pass
    if FONT_BOLD == "Helvetica-Bold" and FONT_REGULAR != "Helvetica":
        FONT_BOLD = FONT_REGULAR
    return FONT_REGULAR, FONT_BOLD


def _parse_iso(ts: str | None) -> datetime | None:
    if not ts:
        return None
    try:
        return datetime.fromisoformat(ts.replace("Z", "+00:00"))
    except Exception:
        return None


def _fmt_ts_ru(ts: str | None) -> str:
    dt = _parse_iso(ts)
    if dt is None:
        return "—"
    return dt.strftime("%d.%m.%Y %H:%M:%S UTC")


STATUS_RU: dict[str, str] = {
    "normal": "Норма",
    "warning": "Предупреждение",
    "alarm": "Авария",
    "unreadable": "Не прочитано",
    "not_found": "Не найден",
    "ok": "Прочитано",
    "pending": "Не проверено",
    "confirmed": "Подтверждено",
    "flagged": "Замечание",
}

KIND_RU: dict[str, str] = {
    "temperature": "Температура",
    "gas": "Газ CH4",
    "humidity": "Влажность",
    "carbon_dioxide": "CO2",
}


# ---------------------------------------------------------------------------
# Report 1: Mission Execution Report (TZ §11.1)
# ---------------------------------------------------------------------------
def build_mission_report(db: DataService, mission_id: int) -> dict[str, Any] | None:
    mission = db.get_mission(mission_id)
    if mission is None:
        return None
    route = db.get_route(mission["route_id"])
    events = db.get_mission_events(mission_id)
    attempts = db.get_mission_attempts(mission_id)

    t_start = _parse_iso(mission.get("started_at") or mission.get("created_at"))
    t_end = _parse_iso(mission.get("finished_at"))
    duration_s = round((t_end - t_start).total_seconds(), 1) if (t_start and t_end) else None

    planned = [wp["station_id"] for wp in (route["waypoints"] if route else []) if wp.get("enabled", True)]
    visited = list(mission.get("completed_stations", []))
    skipped = list(mission.get("skipped_stations", []))
    unreachable = list(mission.get("unreachable_stations", []))

    summary = mission.get("summary") or {}
    stops_count = int(summary.get("stops_count", 0))
    reroutes_count = int(summary.get("reroutes_count", 0))
    interventions_count = int(summary.get("interventions_count", 0))

    # Also derive counts from events if summary is sparse (e.g., active mission)
    ev_stops = sum(
        1
        for e in events
        if e["code"] in ("DYNAMIC_OBSTACLE_STOP", "OPERATOR_PAUSE", "OPERATOR_ESTOP", "LOCALIZATION_LOST")
    )
    ev_reroutes = sum(1 for e in events if e["code"] == "DYNAMIC_OBSTACLE_REROUTED")
    ev_interventions = sum(
        1 for e in events if e["code"] in ("INTERVENTION_REQUIRED", "OPERATOR_ESTOP")
    )
    stops_count = max(stops_count, ev_stops)
    reroutes_count = max(reroutes_count, ev_reroutes)
    interventions_count = max(interventions_count, ev_interventions)
    capture_retries = sum(1 for a in attempts if a.get("status") == "retry")

    # Errors grouped by subsystem (navigation, cv, database, comms)
    subsystems: dict[str, list[dict[str, Any]]] = {
        "navigation": [],
        "cv": [],
        "database": [],
        "comms": [],
        "safety": [],
    }
    operator_actions: list[dict[str, Any]] = []

    for e in events:
        cat = e.get("category", "")
        sev = e.get("severity", "info")
        code = e.get("code", "")
        if cat == "operator" or code.startswith("OPERATOR_"):
            operator_actions.append({
                "id": e["id"],
                "code": code,
                "severity": sev,
                "station_id": e.get("station_id"),
                "message": e["message"],
                "actor": e.get("actor", "operator"),
                "created_at": e["created_at"],
            })
        if sev in ("warning", "error", "critical"):
            bucket = None
            if cat in ("navigation", "obstacle"):
                bucket = "navigation"
            elif cat == "cv":
                bucket = "cv"
            elif cat == "database":
                bucket = "database"
            elif cat == "comms":
                bucket = "comms"
            elif cat in ("safety", "threshold", "battery"):
                bucket = "safety"
            if bucket is not None:
                subsystems[bucket].append({
                    "id": e["id"],
                    "code": code,
                    "severity": sev,
                    "station_id": e.get("station_id"),
                    "message": e["message"],
                    "created_at": e["created_at"],
                })

    errors_by_subsystem = {
        k: {"count": len(v), "items": v} for k, v in subsystems.items()
    }

    return {
        "report_type": "mission_execution",
        "mission_id": mission["id"],
        "mission_name": mission["name"],
        "route_id": mission["route_id"],
        "route_name": route["name"] if route else f"Маршрут #{mission['route_id']}",
        "adapter_mode": mission["adapter_mode"],
        "scenario_name": mission["scenario_name"],
        "started_by": mission["started_by"],
        "status": mission["status"],
        "status_ru": get_state_label_ru(mission["status"]),
        "created_at": mission["created_at"],
        "started_at": mission["started_at"],
        "finished_at": mission["finished_at"],
        "duration_s": duration_s,
        "stations": {
            "planned": planned,
            "visited": visited,
            "skipped": skipped,
            "unreachable": unreachable,
        },
        "metrics": {
            "planned_count": len(planned),
            "visited_count": len(visited),
            "skipped_count": len(skipped),
            "unreachable_count": len(unreachable),
            "stops_count": stops_count,
            "reroutes_count": reroutes_count,
            "interventions_count": interventions_count,
            "capture_retries_count": capture_retries,
            "operator_actions_count": len(operator_actions),
            "total_events": len(events),
        },
        "errors_by_subsystem": errors_by_subsystem,
        "operator_actions": operator_actions,
        "attempts": attempts,
    }


# ---------------------------------------------------------------------------
# Report 2: Inspection Report with Previous-Run Delta Comparison (TZ §11.2)
# ---------------------------------------------------------------------------
def build_inspection_report(db: DataService, mission_id: int) -> dict[str, Any] | None:
    mission = db.get_mission(mission_id)
    if mission is None:
        return None
    measurements = db.get_mission_measurements(mission_id)
    prev_mission = db.get_previous_completed_mission(mission_id)
    prev_map: dict[str, dict[str, Any]] = {}
    if prev_mission is not None:
        for pm in db.get_mission_measurements(prev_mission["id"]):
            prev_map[pm["instrument_id"]] = pm

    kpi = {
        "total_instruments": len(measurements),
        "normal": 0,
        "warning": 0,
        "alarm": 0,
        "unreadable": 0,
        "reviewed_confirmed": 0,
        "reviewed_flagged": 0,
        "reviewed_pending": 0,
        "avg_confidence": 0.0,
        "mean_abs_error": None,
    }
    confs: list[float] = []
    errs: list[float] = []

    rows: list[dict[str, Any]] = []
    deviations: list[dict[str, Any]] = []
    unreadable_list: list[dict[str, Any]] = []
    stations_grouped: dict[str, dict[str, Any]] = {}

    for m in measurements:
        t_st = m.get("threshold_status", "unreadable")
        kpi[t_st] = kpi.get(t_st, 0) + 1
        rev = m.get("operator_review_status", "pending")
        if rev == "confirmed":
            kpi["reviewed_confirmed"] += 1
        elif rev == "flagged":
            kpi["reviewed_flagged"] += 1
        else:
            kpi["reviewed_pending"] += 1

        if m["read_status"] == "ok":
            confs.append(float(m.get("confidence", 0.0)))
            if m.get("abs_error") is not None:
                errs.append(float(m["abs_error"]))

        prev_m = prev_map.get(m["instrument_id"])
        prev_val = prev_m["recognized_value"] if (prev_m and prev_m["read_status"] == "ok") else None
        cur_val = m["recognized_value"] if m["read_status"] == "ok" else None
        delta: float | None = None
        trend = "new"
        if cur_val is None:
            trend = "unreadable"
        elif prev_val is not None:
            delta = round(float(cur_val) - float(prev_val), 2)
            eps = 5.0 if m["instrument_type"] == "carbon_dioxide" else 0.3
            if delta > eps:
                trend = "up"
            elif delta < -eps:
                trend = "down"
            else:
                trend = "stable"

        row = {
            "measurement_id": m["id"],
            "station_id": m["station_id"],
            "zone": m.get("zone", ""),
            "zone_label": m.get("zone_label", ""),
            "instrument_id": m["instrument_id"],
            "instrument_type": m["instrument_type"],
            "instrument_type_ru": KIND_RU.get(m["instrument_type"], m["instrument_type"]),
            "recognized_value": cur_val,
            "truth_value": m.get("truth_value"),
            "unit": m["unit"],
            "previous_value": prev_val,
            "delta": delta,
            "trend": trend,
            "confidence": m.get("confidence", 0.0),
            "abs_error": m.get("abs_error"),
            "read_status": m["read_status"],
            "threshold_status": t_st,
            "threshold_status_ru": STATUS_RU.get(t_st, t_st),
            "error_text": m.get("error_text"),
            "attempt_no": m.get("attempt_no", 1),
            "measured_at": m["measured_at"],
            "raw_image_url": m.get("raw_image_url"),
            "annotated_image_url": m.get("annotated_image_url"),
            "operator_review_status": rev,
            "operator_review_status_ru": STATUS_RU.get(rev, rev),
            "operator_note": m.get("operator_note"),
            "reviewed_by": m.get("reviewed_by"),
        }
        rows.append(row)

        if t_st in ("warning", "alarm"):
            deviations.append(row)
        elif t_st == "unreadable" or m["read_status"] != "ok":
            unreadable_list.append(row)

        sg = stations_grouped.setdefault(
            m["station_id"],
            {
                "station_id": m["station_id"],
                "zone": m.get("zone", ""),
                "zone_label": m.get("zone_label", ""),
                "raw_image_url": m.get("raw_image_url"),
                "annotated_image_url": m.get("annotated_image_url"),
                "status": "normal",
                "instruments": [],
            },
        )
        sg["instruments"].append(row)
        # Upgrade station status severity
        order = {"normal": 0, "unreadable": 1, "warning": 2, "alarm": 3}
        if order.get(t_st, 0) > order.get(sg["status"], 0):
            sg["status"] = t_st

    kpi["avg_confidence"] = round(sum(confs) / len(confs), 3) if confs else 0.0
    kpi["mean_abs_error"] = round(sum(errs) / len(errs), 3) if errs else None

    return {
        "report_type": "inspection",
        "mission_id": mission["id"],
        "mission_name": mission["name"],
        "status": mission["status"],
        "status_ru": get_state_label_ru(mission["status"]),
        "started_at": mission["started_at"],
        "finished_at": mission["finished_at"],
        "previous_mission_id": prev_mission["id"] if prev_mission else None,
        "previous_mission_name": prev_mission["name"] if prev_mission else None,
        "kpi": kpi,
        "stations": list(stations_grouped.values()),
        "instruments": rows,
        "deviations": deviations,
        "unreadable": unreadable_list,
    }


# ---------------------------------------------------------------------------
# Presentation-grade Cyrillic PDF Exports (ReportLab)
# ---------------------------------------------------------------------------
def _make_pdf_styles() -> dict[str, ParagraphStyle]:
    f_reg, f_bold = _ensure_cyrillic_fonts()
    base = getSampleStyleSheet()
    return {
        "banner_title": ParagraphStyle(
            "BannerTitle", parent=base["Normal"], fontName=f_bold, fontSize=16, leading=20, textColor=colors.white
        ),
        "banner_sub": ParagraphStyle(
            "BannerSub", parent=base["Normal"], fontName=f_reg, fontSize=9.5, leading=13, textColor=colors.HexColor("#94A3B8")
        ),
        "h2": ParagraphStyle(
            "H2", parent=base["Normal"], fontName=f_bold, fontSize=12, leading=16,
            textColor=colors.HexColor("#0F172A"), spaceBefore=8, spaceAfter=4
        ),
        "cell": ParagraphStyle(
            "Cell", parent=base["Normal"], fontName=f_reg, fontSize=8.2, leading=10.5, textColor=colors.HexColor("#1E293B")
        ),
        "cell_bold": ParagraphStyle(
            "CellBold", parent=base["Normal"], fontName=f_bold, fontSize=8.2, leading=10.5, textColor=colors.HexColor("#0F172A")
        ),
        "th": ParagraphStyle(
            "TH", parent=base["Normal"], fontName=f_bold, fontSize=8.3, leading=10.5, textColor=colors.white
        ),
        "kpi_val": ParagraphStyle(
            "KPIVal", parent=base["Normal"], fontName=f_bold, fontSize=17, leading=20, alignment=1
        ),
        "kpi_lbl": ParagraphStyle(
            "KPILbl", parent=base["Normal"], fontName=f_reg, fontSize=8.0, leading=10, alignment=1,
            textColor=colors.HexColor("#475569")
        ),
    }


def _header_banner(title: str, subtitle: str, width_pt: float, styles: dict[str, ParagraphStyle]) -> Table:
    tbl = Table(
        [[Paragraph(title, styles["banner_title"])], [Paragraph(subtitle, styles["banner_sub"])]],
        colWidths=[width_pt],
    )
    tbl.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, -1), colors.HexColor("#0B1220")),
        ("LINEBELOW", (0, 1), (-1, 1), 3, colors.HexColor("#06B6D4")),
        ("TOPPADDING", (0, 0), (-1, 0), 12),
        ("BOTTOMPADDING", (0, 1), (-1, 1), 10),
        ("LEFTPADDING", (0, 0), (-1, -1), 14),
        ("RIGHTPADDING", (0, 0), (-1, -1), 14),
    ]))
    return tbl


def _status_badge_color(status: str) -> tuple[colors.Color, colors.Color]:
    if status == "normal":
        return colors.HexColor("#DCFCE7"), colors.HexColor("#166534")
    if status == "warning":
        return colors.HexColor("#FEF3C7"), colors.HexColor("#92400E")
    if status == "alarm":
        return colors.HexColor("#FEE2E2"), colors.HexColor("#991B1B")
    return colors.HexColor("#E2E8F0"), colors.HexColor("#475569")


def render_mission_report_pdf(db: DataService, mission_id: int) -> bytes | None:
    report = build_mission_report(db, mission_id)
    if report is None:
        return None
    styles = _make_pdf_styles()
    buf = io.BytesIO()
    doc = SimpleDocTemplate(
        buf,
        pagesize=A4,
        leftMargin=14 * mm,
        rightMargin=14 * mm,
        topMargin=12 * mm,
        bottomMargin=12 * mm,
        title=f"Отчёт о выполнении миссии #{mission_id}",
    )
    w = A4[0] - 28 * mm
    story: list[Any] = []

    dur_str = f"{report['duration_s']:.1f} с" if report["duration_s"] is not None else "в процессе"
    story.append(_header_banner(
        f"ОТЧЁТ О ВЫПОЛНЕНИИ МИССИИ №{mission_id}",
        f"Go2 EDU • Инспекция ЦЕХ-2  |  {report['mission_name']}  |  Итог: {report['status_ru']}",
        w,
        styles,
    ))
    story.append(Spacer(1, 6 * mm))

    # KPI cards
    m = report["metrics"]
    kpi_cards = [
        (f"{m['visited_count']}/{m['planned_count']}", "Пройдено станций", "#10B981"),
        (str(m["stops_count"]), "Остановок", "#F59E0B"),
        (str(m["reroutes_count"]), "Перепланирований", "#06B6D4"),
        (str(m["interventions_count"]), "Вмешательств", "#EF4444" if m["interventions_count"] else "#64748B"),
    ]
    kpi_cells = []
    for val, lbl, hex_c in kpi_cards:
        st_v = ParagraphStyle("kv", parent=styles["kpi_val"], textColor=colors.HexColor(hex_c))
        kpi_cells.append([[Paragraph(val, st_v)], [Paragraph(lbl, styles["kpi_lbl"])]])
    kpi_tbl = Table([[Table(c, colWidths=[w / 4 - 4]) for c in kpi_cells]], colWidths=[w / 4] * 4)
    kpi_tbl.setStyle(TableStyle([
        ("BOX", (0, 0), (0, 0), 0.7, colors.HexColor("#CBD5E1")),
        ("BOX", (1, 0), (1, 0), 0.7, colors.HexColor("#CBD5E1")),
        ("BOX", (2, 0), (2, 0), 0.7, colors.HexColor("#CBD5E1")),
        ("BOX", (3, 0), (3, 0), 0.7, colors.HexColor("#CBD5E1")),
        ("BACKGROUND", (0, 0), (-1, -1), colors.HexColor("#F8FAFC")),
        ("TOPPADDING", (0, 0), (-1, -1), 6),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
    ]))
    story.append(kpi_tbl)
    story.append(Spacer(1, 5 * mm))

    # General details table
    story.append(Paragraph("1. Общие сведения о выполнении (ТЗ §11.1)", styles["h2"]))
    meta_rows = [
        [Paragraph("Параметр", styles["th"]), Paragraph("Значение", styles["th"])],
        [Paragraph("Маршрут", styles["cell_bold"]), Paragraph(report["route_name"], styles["cell"])],
        [Paragraph("Статус миссии", styles["cell_bold"]), Paragraph(f"{report['status_ru']} ({report['status']})", styles["cell"])],
        [Paragraph("Режим / Сценарий", styles["cell_bold"]), Paragraph(f"{report['adapter_mode']} / {report['scenario_name']}", styles["cell"])],
        [Paragraph("Запустил", styles["cell_bold"]), Paragraph(report["started_by"], styles["cell"])],
        [Paragraph("Старт / Финиш / Длительность", styles["cell_bold"]), Paragraph(f"{_fmt_ts_ru(report['started_at'])} — {_fmt_ts_ru(report['finished_at'])} ({dur_str})", styles["cell"])],
        [Paragraph("Пройденные станции", styles["cell_bold"]), Paragraph(", ".join(report["stations"]["visited"]) or "—", styles["cell"])],
        [Paragraph("Пропущенные станции", styles["cell_bold"]), Paragraph(", ".join(report["stations"]["skipped"]) or "Нет", styles["cell"])],
        [Paragraph("Недоступные станции", styles["cell_bold"]), Paragraph(", ".join(report["stations"]["unreachable"]) or "Нет", styles["cell"])],
    ]
    meta_tbl = Table(meta_rows, colWidths=[55 * mm, w - 55 * mm])
    meta_tbl.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#1E293B")),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#F8FAFC")]),
        ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#CBD5E1")),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("TOPPADDING", (0, 0), (-1, -1), 4),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ("LEFTPADDING", (0, 0), (-1, -1), 6),
    ]))
    story.append(meta_tbl)
    story.append(Spacer(1, 5 * mm))

    # Errors grouped by subsystem
    story.append(Paragraph("2. Ошибки и замечания по подсистемам", styles["h2"]))
    sub_labels = {
        "navigation": "Навигация и препятствия",
        "cv": "Компьютерное зрение (CV)",
        "database": "База данных (БД)",
        "comms": "Связь и Outbox",
        "safety": "Безопасность / Пороги / Батарея",
    }
    err_rows = [[
        Paragraph("Подсистема", styles["th"]),
        Paragraph("Кол-во", styles["th"]),
        Paragraph("Ключевые события", styles["th"]),
    ]]
    for key, label in sub_labels.items():
        grp = report["errors_by_subsystem"].get(key, {"count": 0, "items": []})
        msgs = "; ".join(f"[{it['code']}] {it['message']}" for it in grp["items"][:5]) or "Замечаний нет"
        err_rows.append([
            Paragraph(label, styles["cell_bold"]),
            Paragraph(str(grp["count"]), styles["cell"]),
            Paragraph(msgs, styles["cell"]),
        ])
    err_tbl = Table(err_rows, colWidths=[48 * mm, 16 * mm, w - 64 * mm])
    err_tbl.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#1E293B")),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#F8FAFC")]),
        ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#CBD5E1")),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("TOPPADDING", (0, 0), (-1, -1), 4),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ("LEFTPADDING", (0, 0), (-1, -1), 5),
    ]))
    story.append(err_tbl)

    if report["operator_actions"]:
        story.append(Spacer(1, 5 * mm))
        story.append(Paragraph("3. Журнал действий оператора", styles["h2"]))
        op_rows = [[
            Paragraph("Время", styles["th"]),
            Paragraph("Пользователь", styles["th"]),
            Paragraph("Код", styles["th"]),
            Paragraph("Действие", styles["th"]),
        ]]
        for op in report["operator_actions"][:25]:
            op_rows.append([
                Paragraph(_fmt_ts_ru(op["created_at"]), styles["cell"]),
                Paragraph(op["actor"], styles["cell"]),
                Paragraph(op["code"], styles["cell_bold"]),
                Paragraph(op["message"], styles["cell"]),
            ])
        op_tbl = Table(op_rows, colWidths=[34 * mm, 24 * mm, 42 * mm, w - 100 * mm])
        op_tbl.setStyle(TableStyle([
            ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#1E293B")),
            ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#F8FAFC")]),
            ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#CBD5E1")),
            ("TOPPADDING", (0, 0), (-1, -1), 3.5),
            ("BOTTOMPADDING", (0, 0), (-1, -1), 3.5),
        ]))
        story.append(op_tbl)

    doc.build(story)
    return buf.getvalue()


def render_inspection_report_pdf(db: DataService, mission_id: int) -> bytes | None:
    report = build_inspection_report(db, mission_id)
    if report is None:
        return None
    styles = _make_pdf_styles()
    buf = io.BytesIO()
    page_sz = landscape(A4)
    doc = SimpleDocTemplate(
        buf,
        pagesize=page_sz,
        leftMargin=12 * mm,
        rightMargin=12 * mm,
        topMargin=10 * mm,
        bottomMargin=10 * mm,
        title=f"Отчёт об инспекции оборудования — миссия #{mission_id}",
    )
    w = page_sz[0] - 24 * mm
    story: list[Any] = []

    prev_txt = (
        f"Сравнение с обходом №{report['previous_mission_id']}"
        if report["previous_mission_id"]
        else "Базовый обход"
    )
    story.append(_header_banner(
        f"ОТЧЁТ ОБ ИНСПЕКЦИИ ОБОРУДОВАНИЯ — МИССИЯ №{mission_id}",
        f"Go2 EDU • ЦЕХ-2  |  {report['mission_name']}  |  {prev_txt}  |  {_fmt_ts_ru(report['finished_at'] or report['started_at'])}",
        w,
        styles,
    ))
    story.append(Spacer(1, 5 * mm))

    kpi = report["kpi"]
    kpi_cards = [
        (str(kpi["normal"]), "Норма", "#10B981"),
        (str(kpi["warning"]), "Предупреждение", "#F59E0B"),
        (str(kpi["alarm"]), "Авария", "#EF4444"),
        (str(kpi["unreadable"]), "Не прочитано", "#64748B"),
        (f"{int(round(kpi['avg_confidence'] * 100))}%", "Ср. уверенность CV", "#06B6D4"),
    ]
    kpi_cells = []
    for val, lbl, hex_c in kpi_cards:
        st_v = ParagraphStyle("ikv", parent=styles["kpi_val"], textColor=colors.HexColor(hex_c))
        kpi_cells.append([[Paragraph(val, st_v)], [Paragraph(lbl, styles["kpi_lbl"])]])
    kpi_tbl = Table([[Table(c, colWidths=[w / 5 - 4]) for c in kpi_cells]], colWidths=[w / 5] * 5)
    kpi_tbl.setStyle(TableStyle([
        ("GRID", (0, 0), (-1, -1), 0.6, colors.HexColor("#CBD5E1")),
        ("BACKGROUND", (0, 0), (-1, -1), colors.HexColor("#F8FAFC")),
        ("TOPPADDING", (0, 0), (-1, -1), 5),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 5),
    ]))
    story.append(kpi_tbl)
    story.append(Spacer(1, 4 * mm))

    # Deviations & Unreadable highlight with embedded CV-annotated thumbnails
    flagged_items = report["deviations"] + report["unreadable"]
    if flagged_items:
        story.append(Paragraph("1. Выявленные отклонения и непрочитанные приборы", styles["h2"]))
        dev_rows = [[
            Paragraph("Прибор", styles["th"]),
            Paragraph("Станция / Зона", styles["th"]),
            Paragraph("Показание CV", styles["th"]),
            Paragraph("Пред. / Δ", styles["th"]),
            Paragraph("Статус", styles["th"]),
            Paragraph("Проверка оператора", styles["th"]),
        ]]
        dev_style_cmds = [
            ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#0F172A")),
            ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#CBD5E1")),
            ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
            ("TOPPADDING", (0, 0), (-1, -1), 4),
            ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ]
        for r_idx, item in enumerate(flagged_items, start=1):
            val_txt = (
                f"{item['recognized_value']} {item['unit']}"
                if item["recognized_value"] is not None
                else f"НЕ ПРОЧИТАНО ({item.get('error_text') or 'ошибка'})"
            )
            delta_txt = (
                f"{item['previous_value']} ({item['delta']:+g})"
                if (item["previous_value"] is not None and item["delta"] is not None)
                else "—"
            )
            bg_c, fg_c = _status_badge_color(item["threshold_status"])
            st_badge = ParagraphStyle("sb", parent=styles["cell_bold"], textColor=fg_c, alignment=1)
            dev_rows.append([
                Paragraph(item["instrument_id"], styles["cell_bold"]),
                Paragraph(f"{item['station_id']} • {item['zone_label']}", styles["cell"]),
                Paragraph(val_txt, styles["cell_bold"]),
                Paragraph(delta_txt, styles["cell"]),
                Paragraph(item["threshold_status_ru"], st_badge),
                Paragraph(f"{item['operator_review_status_ru']}" + (f": {item['operator_note']}" if item.get("operator_note") else ""), styles["cell"]),
            ])
            dev_style_cmds.append(("BACKGROUND", (4, r_idx), (4, r_idx), bg_c))

        dev_tbl = Table(dev_rows, colWidths=[24 * mm, 44 * mm, 48 * mm, 36 * mm, 32 * mm, w - 184 * mm])
        dev_tbl.setStyle(TableStyle(dev_style_cmds))
        story.append(dev_tbl)

        # Embed up to 3 annotated CV station thumbnails for deviations/unreadable
        thumb_stations: list[tuple[str, Path]] = []
        seen_st: set[str] = set()
        for item in flagged_items:
            sid = item["station_id"]
            if sid in seen_st:
                continue
            ann_url = item.get("annotated_image_url") or ""
            if ann_url.startswith("/api/v1/media/"):
                rel = ann_url[len("/api/v1/media/"):]
                fpath = db.media_dir / rel
                if fpath.is_file():
                    seen_st.add(sid)
                    thumb_stations.append((f"{sid} ({item['instrument_id']} — {item['threshold_status_ru']})", fpath))
            if len(thumb_stations) >= 3:
                break

        if thumb_stations:
            story.append(Spacer(1, 3 * mm))
            thumb_w = min(84 * mm, (w - 10 * mm) / len(thumb_stations))
            thumb_h = thumb_w * 9.0 / 16.0
            img_row = [RLImage(str(p), width=thumb_w, height=thumb_h) for _, p in thumb_stations]
            cap_row = [Paragraph(cap, styles["kpi_lbl"]) for cap, _ in thumb_stations]
            t_tbl = Table([img_row, cap_row], colWidths=[w / len(thumb_stations)] * len(thumb_stations))
            t_tbl.setStyle(TableStyle([
                ("ALIGN", (0, 0), (-1, -1), "CENTER"),
                ("TOPPADDING", (0, 0), (-1, -1), 3),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
            ]))
            story.append(t_tbl)
        story.append(Spacer(1, 4 * mm))

    # Full 64-instrument table
    story.append(Paragraph(f"2. Полная ведомость измерений ({len(report['instruments'])} приборов)", styles["h2"]))
    tbl_rows = [[
        Paragraph("Станция", styles["th"]),
        Paragraph("Прибор", styles["th"]),
        Paragraph("Тип", styles["th"]),
        Paragraph("CV значение", styles["th"]),
        Paragraph("Пред. обход", styles["th"]),
        Paragraph("Δ Дельта", styles["th"]),
        Paragraph("Увер.", styles["th"]),
        Paragraph("Статус", styles["th"]),
        Paragraph("Проверка", styles["th"]),
    ]]
    tbl_cmds: list[Any] = [
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#1E293B")),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#F8FAFC")]),
        ("GRID", (0, 0), (-1, -1), 0.35, colors.HexColor("#CBD5E1")),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), 2.5),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 2.5),
    ]
    for idx, item in enumerate(report["instruments"], start=1):
        val_s = f"{item['recognized_value']} {item['unit']}" if item["recognized_value"] is not None else "—"
        prev_s = f"{item['previous_value']} {item['unit']}" if item["previous_value"] is not None else "—"
        delta_s = f"{item['delta']:+g}" if item["delta"] is not None else "—"
        conf_s = f"{int(round(item['confidence'] * 100))}%"
        bg_c, fg_c = _status_badge_color(item["threshold_status"])
        st_p = ParagraphStyle("ts", parent=styles["cell_bold"], textColor=fg_c, alignment=1)
        tbl_rows.append([
            Paragraph(f"{item['station_id']}", styles["cell_bold"]),
            Paragraph(item["instrument_id"], styles["cell_bold"]),
            Paragraph(item["instrument_type_ru"], styles["cell"]),
            Paragraph(val_s, styles["cell"]),
            Paragraph(prev_s, styles["cell"]),
            Paragraph(delta_s, styles["cell"]),
            Paragraph(conf_s, styles["cell"]),
            Paragraph(item["threshold_status_ru"], st_p),
            Paragraph(item["operator_review_status_ru"], styles["cell"]),
        ])
        tbl_cmds.append(("BACKGROUND", (7, idx), (7, idx), bg_c))

    full_tbl = Table(
        tbl_rows,
        colWidths=[20 * mm, 22 * mm, 32 * mm, 34 * mm, 32 * mm, 22 * mm, 18 * mm, 34 * mm, w - 214 * mm],
        repeatRows=1,
    )
    full_tbl.setStyle(TableStyle(tbl_cmds))
    story.append(full_tbl)

    doc.build(story)
    return buf.getvalue()


# ---------------------------------------------------------------------------
# UTF-8 BOM CSV Exports (for Russian Excel)
# ---------------------------------------------------------------------------
def render_mission_report_csv(db: DataService, mission_id: int) -> bytes | None:
    report = build_mission_report(db, mission_id)
    if report is None:
        return None
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(["Раздел", "Поле / Подсистема", "Код", "Станция", "Значение / Сообщение", "Время"])
    writer.writerow(["Миссия", "ID", "", "", report["mission_id"], report["created_at"]])
    writer.writerow(["Миссия", "Название", "", "", report["mission_name"], report["started_at"] or ""])
    writer.writerow(["Миссия", "Статус", report["status"], "", report["status_ru"], report["finished_at"] or ""])
    writer.writerow(["Миссия", "Длительность (с)", "", "", report["duration_s"] or "", ""])
    writer.writerow(["Станции", "Пройдены", "", "", " ".join(report["stations"]["visited"]), ""])
    writer.writerow(["Станции", "Пропущены", "", "", " ".join(report["stations"]["skipped"]), ""])
    writer.writerow(["Станции", "Недоступны", "", "", " ".join(report["stations"]["unreachable"]), ""])
    writer.writerow(["Метрики", "Остановки", "", "", report["metrics"]["stops_count"], ""])
    writer.writerow(["Метрики", "Перепланирования", "", "", report["metrics"]["reroutes_count"], ""])
    writer.writerow(["Метрики", "Вмешательства", "", "", report["metrics"]["interventions_count"], ""])
    for sub, grp in report["errors_by_subsystem"].items():
        for it in grp["items"]:
            writer.writerow(["Ошибка", sub, it["code"], it.get("station_id") or "", it["message"], it["created_at"]])
    for op in report["operator_actions"]:
        writer.writerow(["Оператор", op["actor"], op["code"], op.get("station_id") or "", op["message"], op["created_at"]])
    return buf.getvalue().encode("utf-8-sig")


def render_inspection_report_csv(db: DataService, mission_id: int) -> bytes | None:
    report = build_inspection_report(db, mission_id)
    if report is None:
        return None
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow([
        "ID миссии",
        "Станция",
        "Зона",
        "Прибор",
        "Тип",
        "Распознано (CV)",
        "Эталон (симуляция)",
        "Ед. изм.",
        "Пред. значение",
        "Дельта",
        "Тренд",
        "Уверенность",
        "Статус чтения",
        "Пороговый статус",
        "Ошибка",
        "Проверка оператора",
        "Комментарий",
        "Время измерения",
        "URL кадра CV",
    ])
    for it in report["instruments"]:
        writer.writerow([
            report["mission_id"],
            it["station_id"],
            it["zone_label"],
            it["instrument_id"],
            it["instrument_type_ru"],
            "" if it["recognized_value"] is None else it["recognized_value"],
            "" if it["truth_value"] is None else it["truth_value"],
            it["unit"],
            "" if it["previous_value"] is None else it["previous_value"],
            "" if it["delta"] is None else it["delta"],
            it["trend"],
            it["confidence"],
            it["read_status"],
            it["threshold_status_ru"],
            it.get("error_text") or "",
            it["operator_review_status_ru"],
            it.get("operator_note") or "",
            it["measured_at"],
            it.get("annotated_image_url") or "",
        ])
    return buf.getvalue().encode("utf-8-sig")
