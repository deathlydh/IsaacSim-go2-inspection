import React, { useEffect, useMemo, useState } from 'react';
import {
  Area,
  CartesianGrid,
  ComposedChart,
  Line,
  ReferenceArea,
  ReferenceLine,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts';
import { Camera, Eye, Loader2, Search, TrendingUp } from 'lucide-react';
import { api } from '../api/client';
import {
  InstrumentIcon,
  ThresholdBadge,
  getInstrumentTypeName,
} from '../components/StatusBadges';
import {
  DEFAULT_THRESHOLDS,
  THRESHOLD_META,
  ZONE_META,
  formatInstrumentValue,
  formatTimestamp,
  getErrorLabelRu,
} from '../constants/factory';
import { useApp } from '../context/AppContext';
import type { InstrumentHistoryData, ThresholdStatus, ZoneCode } from '../types/api';

interface ChartPoint {
  index: number;
  label: string;
  fullTime: string;
  missionId: number;
  value: number | null;
  truth: number | null;
  confidence: number | null;
  thresholdStatus: ThresholdStatus;
  errorText: string | null;
}

export const InstrumentHistoryView: React.FC = () => {
  const {
    stations,
    thresholds,
    selectedInstrumentId,
    setLightbox,
  } = useApp();

  const [search, setSearch] = useState('');
  const [zoneFilter, setZoneFilter] = useState<string>('');
  const [activeId, setActiveId] = useState<string>(selectedInstrumentId ?? 'P03G');
  const [history, setHistory] = useState<InstrumentHistoryData | null>(null);
  const [loading, setLoading] = useState(false);

  useEffect(() => {
    if (selectedInstrumentId) {
      setActiveId(selectedInstrumentId);
    }
  }, [selectedInstrumentId]);

  useEffect(() => {
    let cancelled = false;
    setLoading(true);
    api
      .getInstrumentHistory(activeId, 100)
      .then((data) => {
        if (!cancelled) setHistory(data);
      })
      .catch(() => {
        if (!cancelled) setHistory(null);
      })
      .finally(() => {
        if (!cancelled) setLoading(false);
      });
    return () => {
      cancelled = true;
    };
  }, [activeId]);

  const groupedStations = useMemo(() => {
    const q = search.trim().toLowerCase();
    return stations
      .filter((st) => !zoneFilter || st.zone === zoneFilter)
      .map((st) => ({
        station: st,
        instruments: st.instruments.filter((inst) => {
          if (!q) return true;
          return (
            inst.id.toLowerCase().includes(q) ||
            st.id.toLowerCase().includes(q) ||
            st.zone_label.toLowerCase().includes(q) ||
            getInstrumentTypeName(inst.kind).toLowerCase().includes(q)
          );
        }),
      }))
      .filter((g) => g.instruments.length > 0);
  }, [search, stations, zoneFilter]);

  const activeFallback = useMemo(() => {
    for (const st of stations) {
      const found = st.instruments.find((i) => i.id === activeId);
      if (found) return { station: st, inst: found };
    }
    return null;
  }, [activeId, stations]);

  const activeInst = history?.instrument ?? activeFallback?.inst;
  const activeType = activeInst?.kind ?? 'temperature';
  const activeUnit = activeInst?.unit ?? '°C';
  const th =
    history?.thresholds ??
    thresholds.find((t) => t.instrument_type === activeType) ??
    DEFAULT_THRESHOLDS.find((t) => t.instrument_type === activeType) ??
    DEFAULT_THRESHOLDS[0];

  const chartData = useMemo<ChartPoint[]>(() => {
    if (!history) return [];
    return history.measurements.map((m, idx) => ({
      index: idx + 1,
      label: `M#${m.mission_id} ${formatTimestamp(m.measured_at)}`,
      fullTime: formatTimestamp(m.measured_at, true),
      missionId: m.mission_id,
      value: m.recognized_value,
      truth: m.truth_value,
      confidence: m.confidence,
      thresholdStatus: m.threshold_status,
      errorText: m.error_text ?? null,
    }));
  }, [history]);

  // Compute safe Y domain so threshold bands are always clearly visible
  const yDomain = useMemo<[number, number]>(() => {
    const vals = chartData
      .flatMap((d) => [d.value, d.truth])
      .filter((v): v is number => v !== null && !Number.isNaN(v));
    const minVal = vals.length > 0 ? Math.min(...vals) : th.norm_min;
    const maxVal = vals.length > 0 ? Math.max(...vals) : th.norm_max;
    const lo = Math.max(0, Math.floor(Math.min(minVal, th.warn_min, th.norm_min) * 0.85));
    const hi = Math.ceil(Math.max(maxVal, th.alarm_high * 1.18, th.warn_max * 1.15));
    return [lo, hi > lo ? hi : lo + 10];
  }, [chartData, th]);

  // Derive status transitions if backend did not provide them
  const transitions = useMemo(() => {
    if (history?.status_transitions && history.status_transitions.length > 0) {
      return history.status_transitions;
    }
    if (!history) return [];
    const list: Array<{
      measured_at: string;
      from_status: string | null;
      to_status: ThresholdStatus;
      value: number | null;
      mission_id: number;
    }> = [];
    let prev: ThresholdStatus | null = null;
    for (const m of history.measurements) {
      if (m.threshold_status !== prev) {
        list.push({
          measured_at: m.measured_at,
          from_status: prev,
          to_status: m.threshold_status,
          value: m.recognized_value,
          mission_id: m.mission_id,
        });
        prev = m.threshold_status;
      }
    }
    return list.reverse();
  }, [history]);

  const photoMeasurements = useMemo(
    () =>
      (history?.measurements ?? []).filter(
        (m) => m.annotated_image_url || m.raw_image_url
      ),
    [history]
  );

  return (
    <div className="grid grid-cols-1 xl:grid-cols-12 gap-4">
      {/* Left: Fast Searchable 64-Instrument Picker */}
      <aside className="xl:col-span-3 scada-card rounded-2xl p-3.5 flex flex-col max-h-[calc(100vh-6rem)] min-h-[580px]">
        <div className="space-y-2 pb-3 border-b border-slate-800">
          <div className="text-xs font-bold text-slate-100">
            Выбор прибора (64 КИП)
          </div>
          <div className="relative">
            <Search className="w-3.5 h-3.5 text-slate-500 absolute left-2.5 top-2.5" />
            <input
              type="text"
              value={search}
              onChange={(e) => setSearch(e.target.value)}
              placeholder="Поиск: P03G, E01, Газ..."
              className="w-full pl-8 pr-3 py-1.5 rounded-lg bg-[#090D16] border border-slate-700/80 text-xs text-slate-100 placeholder:text-slate-500"
            />
          </div>
          <div className="flex flex-wrap gap-1">
            <button
              type="button"
              onClick={() => setZoneFilter('')}
              className={`px-2 py-0.5 rounded text-[10px] font-medium border ${
                zoneFilter === ''
                  ? 'bg-cyan-500/20 border-cyan-400/40 text-cyan-200'
                  : 'bg-slate-900 border-slate-800 text-slate-400'
              }`}
            >
              Все
            </button>
            {(Object.keys(ZONE_META) as ZoneCode[]).map((z) => (
              <button
                key={z}
                type="button"
                onClick={() => setZoneFilter(z)}
                className={`px-2 py-0.5 rounded text-[10px] font-medium border ${
                  zoneFilter === z
                    ? 'bg-cyan-500/20 border-cyan-400/40 text-cyan-200'
                    : 'bg-slate-900 border-slate-800 text-slate-400'
                }`}
              >
                {ZONE_META[z].short}
              </button>
            ))}
          </div>
        </div>

        <div className="flex-1 overflow-y-auto mt-2.5 space-y-3 pr-1">
          {groupedStations.map(({ station, instruments }) => (
            <div key={station.id} className="space-y-1">
              <div className="px-1.5 flex items-center justify-between text-[10px] font-semibold uppercase tracking-wider text-slate-500">
                <span>
                  {station.id} • {station.zone_label}
                </span>
              </div>
              {instruments.map((inst) => {
                const selected = inst.id === activeId;
                return (
                  <button
                    key={inst.id}
                    type="button"
                    onClick={() => setActiveId(inst.id)}
                    className={`w-full px-2.5 py-1.5 rounded-lg border flex items-center justify-between gap-2 text-left transition-colors ${
                      selected
                        ? 'bg-cyan-500/15 border-cyan-400/45 text-white'
                        : 'bg-[#0C1324] border-slate-800/80 hover:border-slate-700 text-slate-300'
                    }`}
                  >
                    <div className="flex items-center gap-2 min-w-0">
                      <InstrumentIcon type={inst.kind} className="w-3.5 h-3.5 shrink-0" />
                      <span className="font-mono text-xs font-bold">{inst.id}</span>
                      <span className="text-[11px] text-slate-400 truncate">
                        {getInstrumentTypeName(inst.kind)}
                      </span>
                    </div>
                    <span
                      className="w-2 h-2 rounded-full shrink-0"
                      style={{
                        backgroundColor: inst.latest_threshold_status
                          ? THRESHOLD_META[inst.latest_threshold_status]?.color ?? '#64748B'
                          : '#475569',
                      }}
                    />
                  </button>
                );
              })}
            </div>
          ))}
        </div>
      </aside>

      {/* Right: Chart + Threshold Bands + Status Log + Photo Strip */}
      <div className="xl:col-span-9 space-y-4">
        {/* Instrument Header */}
        <div className="scada-card rounded-2xl p-4 flex items-center justify-between flex-wrap gap-3">
          <div className="flex items-center gap-3">
            <div className="w-10 h-10 rounded-xl bg-slate-900 border border-slate-700 flex items-center justify-center">
              <InstrumentIcon type={activeType} className="w-5 h-5" />
            </div>
            <div>
              <div className="flex items-center gap-2">
                <h1 className="text-base font-bold text-white font-mono">{activeId}</h1>
                <span className="text-sm font-semibold text-slate-200">
                  {getInstrumentTypeName(activeType)}
                </span>
                <ThresholdBadge status={activeInst?.latest_threshold_status} compact />
              </div>
              <p className="text-xs text-slate-400 mt-0.5">
                Станция {activeInst?.station_id ?? activeId.slice(0, 3)} •{' '}
                {activeFallback?.station.zone_label ?? 'ЦЕХ-2'} • Ед. изм.: {activeUnit} • Норма:{' '}
                <span className="font-mono-num text-emerald-300">
                  [{th.norm_min}..{th.norm_max}]
                </span>
                , Пред.:{' '}
                <span className="font-mono-num text-amber-300">
                  [{th.warn_min}..{th.warn_max}]
                </span>
                , Авария:{' '}
                <span className="font-mono-num text-red-300">&gt;{th.alarm_high}</span>
              </p>
            </div>
          </div>

          <div className="text-right font-mono-num">
            <div className="text-2xl font-bold text-white">
              {formatInstrumentValue(activeInst?.latest_value, activeType)}{' '}
              <span className="text-xs font-normal text-slate-400">{activeUnit}</span>
            </div>
            <div className="text-[11px] text-slate-400">
              Измерений в истории: {history?.measurements.length ?? 0}
            </div>
          </div>
        </div>

        {/* Recharts Area/Line Chart with Threshold Bands */}
        <div className="scada-card rounded-2xl p-4">
          <div className="flex items-center justify-between mb-3 flex-wrap gap-2">
            <div className="flex items-center gap-2">
              <TrendingUp className="w-4 h-4 text-cyan-400" />
              <h2 className="text-sm font-bold text-slate-100">
                Динамика показаний во времени с пороговыми зонами
              </h2>
            </div>
            <div className="flex items-center gap-3 text-[11px] text-slate-400">
              <span className="inline-flex items-center gap-1">
                <span className="w-3 h-2 rounded-sm bg-emerald-500/35 border border-emerald-500/60" />
                Норма
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="w-3 h-2 rounded-sm bg-amber-500/35 border border-amber-500/60" />
                Предупреждение
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="w-3 h-2 rounded-sm bg-red-500/35 border border-red-500/60" />
                Авария
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="w-3 h-0.5 bg-cyan-400" />
                CV
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="w-3 h-0.5 bg-violet-400 border-b border-dashed" />
                Эталон (симуляция)
              </span>
            </div>
          </div>

          {loading ? (
            <div className="h-[300px] flex items-center justify-center text-slate-400 gap-2 text-xs">
              <Loader2 className="w-5 h-5 animate-spin text-cyan-400" />
              <span>Загрузка истории прибора {activeId}...</span>
            </div>
          ) : chartData.length === 0 ? (
            <div className="h-[300px] flex items-center justify-center text-slate-500 text-xs">
              Нет сохранённых измерений по прибору {activeId}. Запустите обход цеха.
            </div>
          ) : (
            <div className="h-[310px] w-full">
              <ResponsiveContainer width="100%" height="100%">
                <ComposedChart data={chartData} margin={{ top: 10, right: 20, left: 0, bottom: 5 }}>
                  <defs>
                    <linearGradient id="cvAreaGrad" x1="0" y1="0" x2="0" y2="1">
                      <stop offset="0%" stopColor="#06B6D4" stopOpacity={0.35} />
                      <stop offset="100%" stopColor="#06B6D4" stopOpacity={0.02} />
                    </linearGradient>
                  </defs>

                  <CartesianGrid strokeDasharray="3 3" stroke="rgba(148,163,184,0.12)" />

                  {/* Colored horizontal threshold bands */}
                  {th.alarm_low > yDomain[0] && (
                    <ReferenceArea
                      y1={yDomain[0]}
                      y2={th.alarm_low}
                      fill="#EF4444"
                      fillOpacity={0.1}
                    />
                  )}
                  {th.warn_min < th.norm_min && (
                    <ReferenceArea
                      y1={Math.max(yDomain[0], th.warn_min)}
                      y2={th.norm_min}
                      fill="#F59E0B"
                      fillOpacity={0.1}
                    />
                  )}
                  <ReferenceArea
                    y1={Math.max(yDomain[0], th.norm_min)}
                    y2={Math.min(yDomain[1], th.norm_max)}
                    fill="#10B981"
                    fillOpacity={0.1}
                  />
                  {th.warn_max > th.norm_max && (
                    <ReferenceArea
                      y1={th.norm_max}
                      y2={Math.min(yDomain[1], th.warn_max)}
                      fill="#F59E0B"
                      fillOpacity={0.12}
                    />
                  )}
                  {th.alarm_high < yDomain[1] && (
                    <ReferenceArea
                      y1={th.alarm_high}
                      y2={yDomain[1]}
                      fill="#EF4444"
                      fillOpacity={0.14}
                    />
                  )}

                  <ReferenceLine y={th.norm_max} stroke="#10B981" strokeDasharray="4 4" strokeOpacity={0.65} />
                  <ReferenceLine y={th.alarm_high} stroke="#EF4444" strokeDasharray="4 4" strokeOpacity={0.8} />

                  <XAxis
                    dataKey="label"
                    tick={{ fill: '#94A3B8', fontSize: 11 }}
                    stroke="#334155"
                  />
                  <YAxis
                    domain={yDomain}
                    tick={{ fill: '#94A3B8', fontSize: 11 }}
                    stroke="#334155"
                    unit={` ${activeUnit}`}
                    width={68}
                  />

                  <Tooltip
                    content={({ active, payload }) => {
                      if (!active || !payload || payload.length === 0) return null;
                      const pt = payload[0].payload as ChartPoint;
                      return (
                        <div className="rounded-xl bg-[#0D1426]/95 border border-slate-700 px-3.5 py-2.5 shadow-2xl text-xs space-y-1">
                          <div className="font-mono-num text-[11px] text-slate-400">
                            {pt.fullTime} • Миссия #{pt.missionId}
                          </div>
                          <div className="flex items-center justify-between gap-4">
                            <span className="text-slate-300">Распознано (CV):</span>
                            <span className="font-mono-num font-bold text-cyan-300">
                              {pt.value !== null
                                ? `${formatInstrumentValue(pt.value, activeType)} ${activeUnit}`
                                : 'Не прочитано'}
                            </span>
                          </div>
                          {pt.truth !== null && (
                            <div className="flex items-center justify-between gap-4">
                              <span className="text-slate-400">Эталон (симуляция):</span>
                              <span className="font-mono-num text-violet-300">
                                {formatInstrumentValue(pt.truth, activeType)} {activeUnit}
                              </span>
                            </div>
                          )}
                          <div className="flex items-center justify-between gap-4 pt-1 border-t border-slate-800">
                            <ThresholdBadge status={pt.thresholdStatus} compact />
                            {pt.confidence !== null && (
                              <span className="font-mono-num text-[11px] text-slate-400">
                                Увер. {Math.round(pt.confidence * 100)}%
                              </span>
                            )}
                          </div>
                          {pt.errorText && (
                            <div className="text-[11px] text-amber-300">
                              {getErrorLabelRu(pt.errorText)}
                            </div>
                          )}
                        </div>
                      );
                    }}
                  />

                  <Area
                    type="monotone"
                    dataKey="value"
                    name="Распознано (CV)"
                    stroke="#06B6D4"
                    strokeWidth={2.5}
                    fill="url(#cvAreaGrad)"
                    connectNulls={false}
                    dot={{ r: 4, fill: '#06B6D4', stroke: '#090D16', strokeWidth: 2 }}
                    activeDot={{ r: 6, fill: '#22D3EE', stroke: '#FFFFFF', strokeWidth: 2 }}
                  />
                  <Line
                    type="monotone"
                    dataKey="truth"
                    name="Эталон (симуляция)"
                    stroke="#A78BFA"
                    strokeWidth={1.6}
                    strokeDasharray="5 4"
                    dot={{ r: 2.5, fill: '#A78BFA' }}
                    connectNulls
                  />
                </ComposedChart>
              </ResponsiveContainer>
            </div>
          )}
        </div>

        {/* Bottom split: Status Transition Log + Chronological Photo Strip */}
        <div className="grid grid-cols-1 lg:grid-cols-12 gap-4">
          {/* Status transition log */}
          <div className="lg:col-span-5 scada-card rounded-2xl p-4">
            <h3 className="text-sm font-bold text-slate-100 mb-3">
              Журнал переходов статуса
            </h3>
            {transitions.length === 0 ? (
              <div className="text-xs text-slate-500 py-4 text-center">
                Переходов статуса не зафиксировано.
              </div>
            ) : (
              <div className="space-y-2 max-h-56 overflow-y-auto pr-1">
                {transitions.map((tr, idx) => (
                  <div
                    key={`${tr.measured_at}-${idx}`}
                    className="rounded-xl bg-[#0B1221] border border-slate-800 px-3 py-2 flex items-center justify-between gap-2 text-xs"
                  >
                    <div>
                      <div className="flex items-center gap-1.5">
                        <ThresholdBadge status={tr.to_status} compact />
                        <span className="font-mono-num text-slate-200 font-semibold">
                          {tr.value !== null
                            ? `${formatInstrumentValue(tr.value, activeType)} ${activeUnit}`
                            : 'Не прочитано'}
                        </span>
                      </div>
                      <div className="text-[10px] text-slate-500 font-mono-num mt-1">
                        {formatTimestamp(tr.measured_at, true)} • Миссия #{tr.mission_id}
                      </div>
                    </div>
                  </div>
                ))}
              </div>
            )}
          </div>

          {/* Chronological Photo Strip */}
          <div className="lg:col-span-7 scada-card rounded-2xl p-4">
            <h3 className="text-sm font-bold text-slate-100 mb-3">
              Хронологическая лента кадров щита ({photoMeasurements.length})
            </h3>
            {photoMeasurements.length === 0 ? (
              <div className="py-8 text-center text-xs text-slate-500 flex flex-col items-center gap-1.5">
                <Camera className="w-5 h-5 text-slate-600" />
                <span>Нет сохранённых фотографий для прибора {activeId}</span>
              </div>
            ) : (
              <div className="flex gap-3 overflow-x-auto pb-2">
                {photoMeasurements.map((m) => (
                  <button
                    key={m.id}
                    type="button"
                    onClick={() =>
                      setLightbox({
                        title: `${m.instrument_id} — Миссия #${m.mission_id}`,
                        subtitle: formatTimestamp(m.measured_at, true),
                        rawUrl: m.raw_image_url,
                        annotatedUrl: m.annotated_image_url,
                        initialMode: 'annotated',
                        metadata: [
                          {
                            label: 'Значение CV',
                            value:
                              m.recognized_value !== null
                                ? `${formatInstrumentValue(m.recognized_value, m.instrument_type)} ${m.unit}`
                                : 'Не прочитано',
                          },
                          {
                            label: 'Уверенность',
                            value: m.confidence !== null ? `${Math.round(m.confidence * 100)}%` : '—',
                          },
                        ],
                      })
                    }
                    className="group shrink-0 w-44 rounded-xl overflow-hidden bg-[#0A101F] border border-slate-800 hover:border-cyan-400/50 text-left transition-colors"
                  >
                    <div className="relative aspect-[16/10] bg-black">
                      <img
                        src={m.annotated_image_url || m.raw_image_url || ''}
                        alt={m.instrument_id}
                        className="w-full h-full object-cover"
                        loading="lazy"
                      />
                      <div className="absolute inset-0 bg-black/0 group-hover:bg-black/40 flex items-center justify-center transition-colors">
                        <Eye className="w-4 h-4 text-white opacity-0 group-hover:opacity-100" />
                      </div>
                    </div>
                    <div className="p-2 space-y-1">
                      <div className="flex items-center justify-between text-xs">
                        <span className="font-mono-num font-bold text-slate-100">
                          {formatInstrumentValue(m.recognized_value, m.instrument_type)} {m.unit}
                        </span>
                        <span className="font-mono-num text-[10px] text-slate-400">
                          M#{m.mission_id}
                        </span>
                      </div>
                      <div className="text-[10px] text-slate-500 font-mono-num">
                        {formatTimestamp(m.measured_at, true)}
                      </div>
                    </div>
                  </button>
                ))}
              </div>
            )}
          </div>
        </div>
      </div>
    </div>
  );
};
