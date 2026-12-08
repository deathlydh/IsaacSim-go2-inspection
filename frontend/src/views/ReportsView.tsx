import React, { useEffect, useState } from 'react';
import {
  AlertOctagon,
  AlertTriangle,
  ArrowDownRight,
  ArrowUpRight,
  CheckCircle2,
  Download,
  Eye,
  FileBarChart2,
  FileSpreadsheet,
  FileText,
  Loader2,
  Minus,
} from 'lucide-react';
import { api } from '../api/client';
import {
  InstrumentIcon,
  MissionStateBadge,
  ReviewBadge,
  ThresholdBadge,
  getInstrumentTypeName,
} from '../components/StatusBadges';
import {
  ADAPTER_MODE_META,
  formatDuration,
  formatInstrumentValue,
  formatTimestamp,
  getErrorLabelRu,
} from '../constants/factory';
import { useApp } from '../context/AppContext';
import type {
  AdapterMode,
  InspectionReport,
  MissionExecutionReport,
} from '../types/api';

export const ReportsView: React.FC = () => {
  const { missions, setLightbox, openInstrumentHistory } = useApp();

  const [selectedMissionId, setSelectedMissionId] = useState<number | null>(null);
  const [tab, setTab] = useState<'execution' | 'inspection'>('inspection');
  const [missionReport, setMissionReport] = useState<MissionExecutionReport | null>(null);
  const [inspectionReport, setInspectionReport] = useState<InspectionReport | null>(null);
  const [loading, setLoading] = useState(false);

  // Pick newest completed or latest mission by default
  useEffect(() => {
    if (selectedMissionId !== null || missions.length === 0) return;
    const completed = missions.find((m) =>
      ['completed_success', 'completed_with_warnings', 'completed_with_error'].includes(m.status)
    );
    setSelectedMissionId((completed ?? missions[0]).id);
  }, [missions, selectedMissionId]);

  useEffect(() => {
    if (!selectedMissionId) return;
    let cancelled = false;
    setLoading(true);
    Promise.allSettled([
      api.getMissionReport(selectedMissionId),
      api.getInspectionReport(selectedMissionId),
    ]).then(([mRes, iRes]) => {
      if (cancelled) return;
      setMissionReport(mRes.status === 'fulfilled' ? mRes.value : null);
      setInspectionReport(iRes.status === 'fulfilled' ? iRes.value : null);
      setLoading(false);
    });
    return () => {
      cancelled = true;
    };
  }, [selectedMissionId]);

  const activeKind = tab === 'execution' ? 'mission' : 'inspection';

  return (
    <div className="space-y-4">
      {/* Header & Mission Selector + PDF/CSV Export Buttons */}
      <div className="scada-card rounded-2xl px-5 py-4 flex items-center justify-between flex-wrap gap-3">
        <div className="flex items-center gap-3">
          <div className="w-9 h-9 rounded-xl bg-cyan-500/15 border border-cyan-500/30 flex items-center justify-center">
            <FileBarChart2 className="w-[18px] h-[18px] text-cyan-300" />
          </div>
          <div>
            <h1 className="text-base font-bold text-white">
              Отчётность инспекций (ТЗ §11)
            </h1>
            <p className="text-xs text-slate-400">
              Отчёт о выполнении миссии (§11.1) и отчёт об инспекции с дельтой по прошлому обходу (§11.2)
            </p>
          </div>
        </div>

        <div className="flex items-center flex-wrap gap-2">
          <select
            value={selectedMissionId ?? ''}
            onChange={(e) => setSelectedMissionId(Number(e.target.value))}
            className="px-3 py-2 rounded-lg bg-[#0B1120] border border-slate-700 text-xs text-slate-100 min-w-[230px]"
          >
            {missions.length === 0 && <option value="">Нет доступных миссий</option>}
            {missions.map((m) => (
              <option key={m.id} value={m.id}>
                Миссия #{m.id} — {m.name} ({m.status_ru})
              </option>
            ))}
          </select>

          {selectedMissionId && (
            <>
              <a
                href={api.getReportDownloadUrl(activeKind, selectedMissionId, 'pdf')}
                download
                className="inline-flex items-center gap-1.5 px-3.5 py-2 rounded-lg bg-cyan-600 hover:bg-cyan-500 text-white text-xs font-bold shadow-glowCyan transition-colors"
              >
                <FileText className="w-3.5 h-3.5" />
                <span>Скачать PDF</span>
                <Download className="w-3 h-3 opacity-80" />
              </a>

              <a
                href={api.getReportDownloadUrl(activeKind, selectedMissionId, 'csv')}
                download
                className="inline-flex items-center gap-1.5 px-3.5 py-2 rounded-lg bg-slate-800 hover:bg-slate-700 text-slate-100 text-xs font-semibold border border-slate-700 transition-colors"
              >
                <FileSpreadsheet className="w-3.5 h-3.5 text-emerald-400" />
                <span>Скачать CSV</span>
                <Download className="w-3 h-3 opacity-80" />
              </a>
            </>
          )}
        </div>
      </div>

      {/* Report Tabs */}
      <div className="inline-flex rounded-xl bg-[#0D1426] p-1 border border-slate-800">
        <button
          type="button"
          onClick={() => setTab('execution')}
          className={`px-4 py-2 rounded-lg text-xs font-semibold transition-colors ${
            tab === 'execution'
              ? 'bg-cyan-600 text-white shadow'
              : 'text-slate-400 hover:text-slate-200'
          }`}
        >
          Отчёт о выполнении миссии (§11.1)
        </button>
        <button
          type="button"
          onClick={() => setTab('inspection')}
          className={`px-4 py-2 rounded-lg text-xs font-semibold transition-colors ${
            tab === 'inspection'
              ? 'bg-cyan-600 text-white shadow'
              : 'text-slate-400 hover:text-slate-200'
          }`}
        >
          Отчёт об инспекции 64 КИП (§11.2)
        </button>
      </div>

      {loading ? (
        <div className="scada-card rounded-2xl py-16 flex items-center justify-center text-slate-400 gap-2 text-xs">
          <Loader2 className="w-5 h-5 animate-spin text-cyan-400" />
          <span>Формирование отчёта по миссии #{selectedMissionId}...</span>
        </div>
      ) : tab === 'execution' ? (
        /* TAB 1: MISSION EXECUTION REPORT (§11.1) */
        missionReport ? (
          <div className="space-y-4">
            {/* Timings & Outcome Header */}
            <div className="scada-card rounded-2xl p-5 grid grid-cols-1 md:grid-cols-4 gap-4">
              <div>
                <div className="text-[11px] text-slate-400">Итог миссии</div>
                <div className="mt-1.5">
                  <MissionStateBadge
                    state={missionReport.status}
                    labelOverride={missionReport.status_ru}
                  />
                </div>
                <div className="text-[11px] text-slate-400 mt-2">
                  Маршрут: <strong className="text-slate-200">{missionReport.route_name}</strong>
                </div>
              </div>

              <div>
                <div className="text-[11px] text-slate-400">Старт / Завершение</div>
                <div className="font-mono-num text-xs text-slate-200 mt-1.5">
                  Старт: {formatTimestamp(missionReport.started_at, true)}
                </div>
                <div className="font-mono-num text-xs text-slate-200 mt-1">
                  Финиш: {formatTimestamp(missionReport.finished_at, true)}
                </div>
              </div>

              <div>
                <div className="text-[11px] text-slate-400">Длительность</div>
                <div className="font-mono-num text-xl font-bold text-cyan-300 mt-1">
                  {formatDuration(missionReport.duration_s)}
                </div>
                <div className="text-[11px] text-slate-400 mt-1">
                  Режим:{' '}
                  {ADAPTER_MODE_META[missionReport.adapter_mode as AdapterMode]?.ru ??
                    missionReport.adapter_mode}
                </div>
              </div>

              <div>
                <div className="text-[11px] text-slate-400">Запустил / Сценарий</div>
                <div className="text-xs font-semibold text-slate-200 mt-1.5">
                  {missionReport.started_by || 'operator'}
                </div>
                <div className="text-[11px] text-slate-400 font-mono mt-1">
                  {missionReport.scenario_name || 'Штатный обход'}
                </div>
              </div>
            </div>

            {/* Counters grid */}
            <div className="grid grid-cols-2 md:grid-cols-3 xl:grid-cols-6 gap-3">
              {[
                { label: 'Остановки', val: missionReport.counters.stops, tone: 'text-amber-300' },
                { label: 'Перепланирования', val: missionReport.counters.reroutes, tone: 'text-cyan-300' },
                { label: 'Вмешательства', val: missionReport.counters.interventions, tone: 'text-red-300' },
                { label: 'Повторы CV', val: missionReport.counters.retries, tone: 'text-slate-200' },
                { label: 'Циклы зарядки', val: missionReport.counters.charging_cycles, tone: 'text-emerald-300' },
                { label: 'Буфер Outbox', val: missionReport.counters.outbox_buffered, tone: 'text-violet-300' },
              ].map((c) => (
                <div key={c.label} className="scada-card rounded-xl p-3.5 text-center">
                  <div className={`font-mono-num text-2xl font-bold ${c.tone}`}>{c.val}</div>
                  <div className="text-[11px] text-slate-400 mt-1">{c.label}</div>
                </div>
              ))}
            </div>

            {/* Station Chips: Visited / Skipped / Unreachable */}
            <div className="scada-card rounded-2xl p-4 grid grid-cols-1 md:grid-cols-3 gap-4">
              <div>
                <div className="text-xs font-bold text-emerald-300 mb-2">
                  Пройденные станции ({missionReport.visited_stations.length})
                </div>
                <div className="flex flex-wrap gap-1.5">
                  {missionReport.visited_stations.length === 0 ? (
                    <span className="text-xs text-slate-500">Нет</span>
                  ) : (
                    missionReport.visited_stations.map((s) => (
                      <span
                        key={s}
                        className="px-2 py-0.5 rounded bg-emerald-500/15 border border-emerald-500/35 font-mono text-xs text-emerald-200"
                      >
                        {s}
                      </span>
                    ))
                  )}
                </div>
              </div>

              <div>
                <div className="text-xs font-bold text-amber-300 mb-2">
                  Пропущенные станции ({missionReport.skipped_stations.length})
                </div>
                <div className="flex flex-wrap gap-1.5">
                  {missionReport.skipped_stations.length === 0 ? (
                    <span className="text-xs text-slate-500">Нет пропущенных</span>
                  ) : (
                    missionReport.skipped_stations.map((s) => (
                      <span
                        key={s}
                        className="px-2 py-0.5 rounded bg-amber-500/15 border border-amber-500/35 font-mono text-xs text-amber-200"
                      >
                        {s}
                      </span>
                    ))
                  )}
                </div>
              </div>

              <div>
                <div className="text-xs font-bold text-red-300 mb-2">
                  Недоступные станции ({missionReport.unreachable_stations.length})
                </div>
                <div className="flex flex-wrap gap-1.5">
                  {missionReport.unreachable_stations.length === 0 ? (
                    <span className="text-xs text-slate-500">Нет недоступных</span>
                  ) : (
                    missionReport.unreachable_stations.map((s) => (
                      <span
                        key={s}
                        className="px-2 py-0.5 rounded bg-red-500/15 border border-red-500/35 font-mono text-xs text-red-200"
                      >
                        {s}
                      </span>
                    ))
                  )}
                </div>
              </div>
            </div>

            {/* Errors grouped by subsystem */}
            <div className="scada-card rounded-2xl p-4 space-y-3">
              <h2 className="text-sm font-bold text-white">
                Ошибки и инциденты по подсистемам
              </h2>
              <div className="grid grid-cols-1 md:grid-cols-2 gap-3">
                {[
                  { key: 'navigation' as const, title: 'Навигация и локализация' },
                  { key: 'cv' as const, title: 'Компьютерное зрение (CV / Quality Gate)' },
                  { key: 'database' as const, title: 'База данных (SQLite WAL)' },
                  { key: 'comms' as const, title: 'Связь и буфер Outbox' },
                ].map(({ key, title }) => {
                  const list = missionReport.errors_by_subsystem[key];
                  return (
                    <div
                      key={key}
                      className="rounded-xl bg-[#0B1120] border border-slate-800 p-3 space-y-2"
                    >
                      <div className="flex items-center justify-between">
                        <span className="text-xs font-semibold text-slate-200">{title}</span>
                        <span
                          className={`px-2 py-0.5 rounded-full font-mono-num text-[11px] font-bold ${
                            list.length > 0
                              ? 'bg-amber-500/20 text-amber-300'
                              : 'bg-emerald-500/15 text-emerald-300'
                          }`}
                        >
                          {list.length}
                        </span>
                      </div>
                      {list.length === 0 ? (
                        <div className="text-[11px] text-slate-500 flex items-center gap-1.5">
                          <CheckCircle2 className="w-3.5 h-3.5 text-emerald-500/80" />
                          <span>Без ошибок</span>
                        </div>
                      ) : (
                        <div className="space-y-1.5 max-h-36 overflow-y-auto">
                          {list.map((err, i) => (
                            <div
                              key={`${err.code}-${i}`}
                              className="text-[11px] rounded-lg bg-slate-900/90 border border-slate-800 px-2.5 py-1.5"
                            >
                              <div className="flex items-center justify-between font-mono text-[10px] text-amber-300">
                                <span>
                                  {err.code}
                                  {err.station_id ? ` • ${err.station_id}` : ''}
                                </span>
                                <span className="text-slate-500">
                                  {formatTimestamp(err.created_at)}
                                </span>
                              </div>
                              <div className="text-slate-300 mt-0.5">{err.message}</div>
                            </div>
                          ))}
                        </div>
                      )}
                    </div>
                  );
                })}
              </div>
            </div>
          </div>
        ) : (
          <div className="scada-card rounded-2xl py-12 text-center text-xs text-slate-500">
            Выберите миссию для просмотра отчёта о выполнении (§11.1).
          </div>
        )
      ) : /* TAB 2: INSPECTION REPORT (§11.2) */
      inspectionReport ? (
        <div className="space-y-4">
          {/* KPI Strip */}
          <div className="grid grid-cols-2 md:grid-cols-3 xl:grid-cols-6 gap-3">
            {[
              { label: 'Всего приборов', val: inspectionReport.summary.total, tone: 'text-slate-100' },
              { label: 'Норма', val: inspectionReport.summary.normal, tone: 'text-emerald-400' },
              { label: 'Предупреждение', val: inspectionReport.summary.warning, tone: 'text-amber-400' },
              { label: 'Авария', val: inspectionReport.summary.alarm, tone: 'text-red-400' },
              { label: 'Не прочитано', val: inspectionReport.summary.unreadable, tone: 'text-slate-300' },
              { label: 'Подтверждено', val: inspectionReport.summary.confirmed, tone: 'text-cyan-300' },
            ].map((k) => (
              <div key={k.label} className="scada-card rounded-xl p-3.5 text-center">
                <div className={`font-mono-num text-2xl font-bold ${k.tone}`}>{k.val}</div>
                <div className="text-[11px] text-slate-400 mt-1">{k.label}</div>
              </div>
            ))}
          </div>

          {/* Deviations & Unreadable Highlight Block */}
          {(inspectionReport.deviations.length > 0 || inspectionReport.unreadable.length > 0) && (
            <div className="grid grid-cols-1 lg:grid-cols-2 gap-4">
              <div className="scada-card rounded-2xl p-4 border-red-500/25">
                <div className="flex items-center gap-2 mb-3">
                  <AlertOctagon className="w-4 h-4 text-red-400" />
                  <h3 className="text-sm font-bold text-white">
                    Отклонения от порогов ({inspectionReport.deviations.length})
                  </h3>
                </div>
                {inspectionReport.deviations.length === 0 ? (
                  <div className="text-xs text-slate-500">Все приборы в норме.</div>
                ) : (
                  <div className="space-y-2 max-h-56 overflow-y-auto pr-1">
                    {inspectionReport.deviations.map((d, i) => (
                      <div
                        key={`${d.instrument_id}-${i}`}
                        className="rounded-xl bg-[#0B1221] border border-slate-800 px-3 py-2 flex items-center justify-between gap-2 text-xs"
                      >
                        <div className="flex items-center gap-2">
                          <InstrumentIcon type={d.instrument_type} className="w-4 h-4" />
                          <div>
                            <button
                              type="button"
                              onClick={() => openInstrumentHistory(d.instrument_id)}
                              className="font-mono font-bold text-white hover:text-cyan-300"
                            >
                              {d.instrument_id}
                            </button>
                            <span className="text-slate-400 ml-1.5">{d.zone_label}</span>
                          </div>
                        </div>
                        <div className="flex items-center gap-2">
                          <span className="font-mono-num font-bold text-white">
                            {formatInstrumentValue(d.recognized_value, d.instrument_type)} {d.unit}
                          </span>
                          <ThresholdBadge status={d.threshold_status} compact />
                        </div>
                      </div>
                    ))}
                  </div>
                )}
              </div>

              <div className="scada-card rounded-2xl p-4 border-amber-500/25">
                <div className="flex items-center gap-2 mb-3">
                  <AlertTriangle className="w-4 h-4 text-amber-400" />
                  <h3 className="text-sm font-bold text-white">
                    Непрочитанные приборы ({inspectionReport.unreadable.length})
                  </h3>
                </div>
                {inspectionReport.unreadable.length === 0 ? (
                  <div className="text-xs text-slate-500">Все приборы достоверно распознаны.</div>
                ) : (
                  <div className="space-y-2 max-h-56 overflow-y-auto pr-1">
                    {inspectionReport.unreadable.map((u, i) => (
                      <div
                        key={`${u.instrument_id}-${i}`}
                        className="rounded-xl bg-[#0B1221] border border-slate-800 px-3 py-2 flex items-center justify-between gap-2 text-xs"
                      >
                        <div>
                          <span className="font-mono font-bold text-white">{u.instrument_id}</span>
                          <span className="text-slate-400 ml-1.5">({u.station_id})</span>
                        </div>
                        <span className="text-amber-300 text-[11px]">
                          {getErrorLabelRu(u.error_text) || 'Качество ниже порога'}
                        </span>
                      </div>
                    ))}
                  </div>
                )}
              </div>
            </div>
          )}

          {/* Full 64-Instrument Table with Delta vs Previous Run */}
          <div className="scada-card rounded-2xl overflow-hidden">
            <div className="px-4 py-3 border-b border-slate-800 flex items-center justify-between flex-wrap gap-2">
              <div>
                <h3 className="text-sm font-bold text-white">
                  Ведомость показаний приборов ({inspectionReport.items.length})
                </h3>
                <p className="text-[11px] text-slate-400">
                  {inspectionReport.previous_mission_id
                    ? `Сравнение дельты Δ с предыдущим обходом: Миссия #${inspectionReport.previous_mission_id}${
                        inspectionReport.previous_mission_name
                          ? ` (${inspectionReport.previous_mission_name})`
                          : ''
                      }`
                    : 'Первый завершённый обход — базовые показания для последующих сравнений.'}
                </p>
              </div>
            </div>

            <div className="overflow-x-auto">
              <table className="w-full text-left border-collapse">
                <thead>
                  <tr className="bg-[#0B1120] border-b border-slate-800 text-[11px] font-semibold text-slate-400 uppercase tracking-wider">
                    <th className="px-3 py-2.5">Фото</th>
                    <th className="px-3 py-2.5">Станция / Прибор</th>
                    <th className="px-3 py-2.5">Текущее (CV)</th>
                    <th className="px-3 py-2.5">Пред. значение</th>
                    <th className="px-3 py-2.5">Дельта Δ</th>
                    <th className="px-3 py-2.5">Увер.</th>
                    <th className="px-3 py-2.5">Статус</th>
                    <th className="px-3 py-2.5">Проверка</th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-slate-800/75 text-xs">
                  {inspectionReport.items.map((row, idx) => {
                    const deltaColor =
                      row.delta === null
                        ? 'text-slate-500'
                        : Math.abs(row.delta) < 0.05
                          ? 'text-slate-400'
                          : row.delta > 0
                            ? 'text-amber-300'
                            : 'text-cyan-300';

                    return (
                      <tr key={`${row.instrument_id}-${idx}`} className="hover:bg-slate-800/35">
                        <td className="px-3 py-2">
                          {row.annotated_image_url || row.raw_image_url ? (
                            <button
                              type="button"
                              onClick={() =>
                                setLightbox({
                                  title: `${row.instrument_id} • Отчёт миссии #${inspectionReport.mission_id}`,
                                  subtitle: `${row.station_id} • ${row.zone_label}`,
                                  rawUrl: row.raw_image_url,
                                  annotatedUrl: row.annotated_image_url,
                                  initialMode: 'annotated',
                                })
                              }
                              className="group relative w-14 h-9 rounded overflow-hidden border border-slate-700 bg-black block"
                            >
                              <img
                                src={row.annotated_image_url || row.raw_image_url || ''}
                                alt={row.instrument_id}
                                className="w-full h-full object-cover"
                                loading="lazy"
                              />
                              <div className="absolute inset-0 bg-black/0 group-hover:bg-black/45 flex items-center justify-center">
                                <Eye className="w-3.5 h-3.5 text-white opacity-0 group-hover:opacity-100" />
                              </div>
                            </button>
                          ) : (
                            <span className="text-slate-600">—</span>
                          )}
                        </td>

                        <td className="px-3 py-2">
                          <div className="flex items-center gap-2">
                            <InstrumentIcon type={row.instrument_type} className="w-3.5 h-3.5" />
                            <div>
                              <button
                                type="button"
                                onClick={() => openInstrumentHistory(row.instrument_id)}
                                className="font-mono font-bold text-slate-100 hover:text-cyan-300"
                              >
                                {row.instrument_id}
                              </button>
                              <span className="text-slate-400 ml-1.5">{row.station_id}</span>
                              <div className="text-[11px] text-slate-500">
                                {getInstrumentTypeName(row.instrument_type)} • {row.zone_label}
                              </div>
                            </div>
                          </div>
                        </td>

                        <td className="px-3 py-2 font-mono-num font-bold text-white">
                          {row.recognized_value !== null
                            ? `${formatInstrumentValue(row.recognized_value, row.instrument_type)} ${row.unit}`
                            : getErrorLabelRu(row.error_text) || '—'}
                        </td>

                        <td className="px-3 py-2 font-mono-num text-slate-400">
                          {row.previous_value !== null
                            ? `${formatInstrumentValue(row.previous_value, row.instrument_type)} ${row.unit}`
                            : '—'}
                        </td>

                        <td className={`px-3 py-2 font-mono-num font-semibold ${deltaColor}`}>
                          {row.delta !== null ? (
                            <span className="inline-flex items-center gap-1">
                              {row.trend === 'up' && <ArrowUpRight className="w-3.5 h-3.5" />}
                              {row.trend === 'down' && <ArrowDownRight className="w-3.5 h-3.5" />}
                              {row.trend === 'flat' && <Minus className="w-3 h-3" />}
                              <span>
                                {row.delta > 0 ? '+' : ''}
                                {formatInstrumentValue(row.delta, row.instrument_type)}
                              </span>
                            </span>
                          ) : (
                            '—'
                          )}
                        </td>

                        <td className="px-3 py-2 font-mono-num text-slate-300">
                          {row.confidence !== null ? `${Math.round(row.confidence * 100)}%` : '—'}
                        </td>

                        <td className="px-3 py-2">
                          <ThresholdBadge status={row.threshold_status} compact />
                        </td>

                        <td className="px-3 py-2">
                          <ReviewBadge status={row.operator_review_status} />
                        </td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
            </div>
          </div>
        </div>
      ) : (
        <div className="scada-card rounded-2xl py-12 text-center text-xs text-slate-500">
          Выберите миссию для просмотра отчёта об инспекции (§11.2).
        </div>
      )}
    </div>
  );
};
