import React, { useCallback, useEffect, useState } from 'react';
import {
  Camera,
  Check,
  Eye,
  Filter,
  Flag,
  LayoutGrid,
  Loader2,
  RefreshCw,
  Table as TableIcon,
  TrendingUp,
} from 'lucide-react';
import { api } from '../api/client';
import {
  InstrumentIcon,
  ReviewBadge,
  ThresholdBadge,
  getInstrumentTypeName,
} from '../components/StatusBadges';
import {
  ZONE_META,
  formatInstrumentValue,
  formatTimestamp,
  getErrorLabelRu,
} from '../constants/factory';
import { useApp } from '../context/AppContext';
import type { Measurement, ReviewStatus, ZoneCode } from '../types/api';

export const ResultsView: React.FC = () => {
  const {
    missions,
    stations,
    setLightbox,
    openInstrumentHistory,
    pushToast,
  } = useApp();

  const [viewMode, setViewMode] = useState<'table' | 'gallery'>('table');
  const [missionId, setMissionId] = useState<string>('');
  const [zone, setZone] = useState<string>('');
  const [stationId, setStationId] = useState<string>('');
  const [instrumentType, setInstrumentType] = useState<string>('');
  const [thresholdStatus, setThresholdStatus] = useState<string>('');
  const [readStatus, setReadStatus] = useState<string>('');
  const [reviewStatus, setReviewStatus] = useState<string>('');

  const [rows, setRows] = useState<Measurement[]>([]);
  const [loading, setLoading] = useState(true);
  const [reviewingId, setReviewingId] = useState<number | null>(null);
  const [flagModalItem, setFlagModalItem] = useState<Measurement | null>(null);
  const [flagNote, setFlagNote] = useState('');

  const loadData = useCallback(async () => {
    setLoading(true);
    try {
      const list = await api.getMeasurements({
        mission_id: missionId || undefined,
        zone: zone || undefined,
        station_id: stationId || undefined,
        instrument_type: instrumentType || undefined,
        threshold_status: thresholdStatus || undefined,
        read_status: readStatus || undefined,
        review_status: reviewStatus || undefined,
        limit: 400,
      });
      setRows(list);
    } catch {
      setRows([]);
    } finally {
      setLoading(false);
    }
  }, [instrumentType, missionId, readStatus, reviewStatus, stationId, thresholdStatus, zone]);

  useEffect(() => {
    void loadData();
  }, [loadData]);

  const handleReview = async (item: Measurement, status: ReviewStatus, note = '') => {
    setReviewingId(item.id);
    try {
      const updated = await api.reviewMeasurement(item.id, status, note);
      setRows((prev) => prev.map((r) => (r.id === item.id ? { ...r, ...updated } : r)));
      pushToast({
        type: 'success',
        title:
          status === 'confirmed'
            ? `Показание ${item.instrument_id} подтверждено`
            : `Добавлено замечание по ${item.instrument_id}`,
        detail: note || undefined,
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка сохранения проверки',
        detail: err instanceof Error ? err.message : 'Нет связи с сервером',
      });
    } finally {
      setReviewingId(null);
      setFlagModalItem(null);
      setFlagNote('');
    }
  };

  const openPhoto = (m: Measurement) => {
    setLightbox({
      title: `Прибор ${m.instrument_id} • Станция ${m.station_id}`,
      subtitle: `${m.zone_label ?? ''} • Миссия #${m.mission_id} • ${formatTimestamp(m.measured_at, true)}`,
      rawUrl: m.raw_image_url,
      annotatedUrl: m.annotated_image_url,
      initialMode: 'annotated',
      metadata: [
        {
          label: 'Распознано (CV)',
          value:
            m.recognized_value !== null
              ? `${formatInstrumentValue(m.recognized_value, m.instrument_type)} ${m.unit}`
              : 'Не прочитано',
        },
        {
          label: 'Эталон (симуляция)',
          value:
            m.truth_value !== null
              ? `${formatInstrumentValue(m.truth_value, m.instrument_type)} ${m.unit}`
              : '—',
        },
        {
          label: 'Уверенность CV',
          value: m.confidence !== null ? `${Math.round(m.confidence * 100)}%` : '—',
        },
        { label: 'Попытка', value: `#${m.attempt_no}` },
        ...(m.error_text ? [{ label: 'Отказ CV', value: getErrorLabelRu(m.error_text) }] : []),
      ],
    });
  };

  const resetFilters = () => {
    setMissionId('');
    setZone('');
    setStationId('');
    setInstrumentType('');
    setThresholdStatus('');
    setReadStatus('');
    setReviewStatus('');
  };

  return (
    <div className="space-y-4">
      {/* Header & View Switcher */}
      <div className="scada-card rounded-2xl px-5 py-3.5 flex items-center justify-between flex-wrap gap-3">
        <div>
          <h1 className="text-base font-bold text-white">
            Результаты инспекций и фотоархив CV
          </h1>
          <p className="text-xs text-slate-400">
            Сравнение распознанных показаний CV с симуляционным эталоном, верификация оператором и просмотр разметки
          </p>
        </div>

        <div className="flex items-center gap-2">
          <div className="inline-flex rounded-lg bg-slate-900 p-0.5 border border-slate-700/80">
            <button
              type="button"
              onClick={() => setViewMode('table')}
              className={`inline-flex items-center gap-1.5 px-3 py-1.5 rounded-md text-xs font-medium transition-colors ${
                viewMode === 'table'
                  ? 'bg-cyan-600 text-white'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <TableIcon className="w-3.5 h-3.5" />
              <span>Таблица</span>
            </button>
            <button
              type="button"
              onClick={() => setViewMode('gallery')}
              className={`inline-flex items-center gap-1.5 px-3 py-1.5 rounded-md text-xs font-medium transition-colors ${
                viewMode === 'gallery'
                  ? 'bg-cyan-600 text-white'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <LayoutGrid className="w-3.5 h-3.5" />
              <span>Галерея карточек</span>
            </button>
          </div>

          <button
            type="button"
            onClick={() => void loadData()}
            className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 text-xs text-slate-200 border border-slate-700"
          >
            <RefreshCw className={`w-3.5 h-3.5 ${loading ? 'animate-spin text-cyan-400' : ''}`} />
            <span>Обновить</span>
          </button>
        </div>
      </div>

      {/* Rich Filters Bar */}
      <div className="scada-card rounded-2xl p-3.5">
        <div className="flex items-center gap-2 mb-2.5 text-xs font-semibold text-slate-300">
          <Filter className="w-3.5 h-3.5 text-cyan-400" />
          <span>Фильтры выборки</span>
          <span className="font-mono-num text-[11px] text-slate-500 ml-auto">
            Найдено записей: {rows.length}
          </span>
          <button
            type="button"
            onClick={resetFilters}
            className="text-[11px] text-cyan-400 hover:text-cyan-300 underline-offset-2 hover:underline"
          >
            Сбросить все
          </button>
        </div>

        <div className="grid grid-cols-2 sm:grid-cols-4 xl:grid-cols-7 gap-2">
          <select
            value={missionId}
            onChange={(e) => setMissionId(e.target.value)}
            className="px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700/80 text-xs text-slate-200"
          >
            <option value="">Все миссии</option>
            {missions.map((m) => (
              <option key={m.id} value={String(m.id)}>
                #{m.id} — {m.name}
              </option>
            ))}
          </select>

          <select
            value={zone}
            onChange={(e) => setZone(e.target.value)}
            className="px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700/80 text-xs text-slate-200"
          >
            <option value="">Все зоны</option>
            {(Object.keys(ZONE_META) as ZoneCode[]).map((z) => (
              <option key={z} value={z}>
                {ZONE_META[z].ru}
              </option>
            ))}
          </select>

          <select
            value={stationId}
            onChange={(e) => setStationId(e.target.value)}
            className="px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700/80 text-xs text-slate-200"
          >
            <option value="">Все станции (16)</option>
            {stations.map((s) => (
              <option key={s.id} value={s.id}>
                {s.id} ({s.zone_label})
              </option>
            ))}
          </select>

          <select
            value={instrumentType}
            onChange={(e) => setInstrumentType(e.target.value)}
            className="px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700/80 text-xs text-slate-200"
          >
            <option value="">Все типы КИП</option>
            <option value="temperature">Температура (°C)</option>
            <option value="gas">Газ CH₄ (% LEL)</option>
            <option value="humidity">Влажность (% RH)</option>
            <option value="carbon_dioxide">CO₂ (ppm)</option>
          </select>

          <select
            value={thresholdStatus}
            onChange={(e) => setThresholdStatus(e.target.value)}
            className="px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700/80 text-xs text-slate-200"
          >
            <option value="">Все пороги</option>
            <option value="normal">Норма</option>
            <option value="warning">Предупреждение</option>
            <option value="alarm">Авария</option>
            <option value="unreadable">Не прочитано</option>
          </select>

          <select
            value={readStatus}
            onChange={(e) => setReadStatus(e.target.value)}
            className="px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700/80 text-xs text-slate-200"
          >
            <option value="">Статус чтения</option>
            <option value="ok">Прочитано (OK)</option>
            <option value="unreadable">Нечитаемо</option>
            <option value="not_found">Не найдено</option>
          </select>

          <select
            value={reviewStatus}
            onChange={(e) => setReviewStatus(e.target.value)}
            className="px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700/80 text-xs text-slate-200"
          >
            <option value="">Проверка оператора</option>
            <option value="pending">Ожидает проверки</option>
            <option value="confirmed">Подтверждено</option>
            <option value="flagged">С замечанием</option>
          </select>
        </div>
      </div>

      {/* Content */}
      {loading && rows.length === 0 ? (
        <div className="scada-card rounded-2xl py-16 flex flex-col items-center justify-center text-slate-400 gap-2">
          <Loader2 className="w-6 h-6 animate-spin text-cyan-400" />
          <span className="text-xs">Загрузка измерений из SQLite WAL...</span>
        </div>
      ) : rows.length === 0 ? (
        <div className="scada-card rounded-2xl py-14 text-center text-xs text-slate-500">
          По выбранным фильтрам измерений не найдено. Сбросьте фильтры или запустите инспекцию.
        </div>
      ) : viewMode === 'table' ? (
        <div className="scada-card rounded-2xl overflow-hidden">
          <div className="overflow-x-auto">
            <table className="w-full text-left border-collapse">
              <thead>
                <tr className="bg-[#0B1120] border-b border-slate-800 text-[11px] font-semibold text-slate-400 uppercase tracking-wider">
                  <th className="px-3 py-2.5">Фото</th>
                  <th className="px-3 py-2.5">Прибор / Станция</th>
                  <th className="px-3 py-2.5">Распознано (CV)</th>
                  <th className="px-3 py-2.5">
                    <span className="inline-flex items-center gap-1">
                      Эталон
                      <span className="px-1 py-0.5 rounded bg-violet-500/20 text-violet-300 text-[9px] font-bold normal-case">
                        Симуляция
                      </span>
                    </span>
                  </th>
                  <th className="px-3 py-2.5">Ошибка</th>
                  <th className="px-3 py-2.5">Увер.</th>
                  <th className="px-3 py-2.5">Поп.</th>
                  <th className="px-3 py-2.5">Статус</th>
                  <th className="px-3 py-2.5">Проверка оператора</th>
                </tr>
              </thead>
              <tbody className="divide-y divide-slate-800/75 text-xs">
                {rows.map((m) => (
                  <tr key={m.id} className="hover:bg-slate-800/35 transition-colors">
                    <td className="px-3 py-2">
                      {m.annotated_image_url || m.raw_image_url ? (
                        <button
                          type="button"
                          onClick={() => openPhoto(m)}
                          className="group relative w-16 h-10 rounded-md overflow-hidden border border-slate-700 bg-black block"
                          title="Открыть фото с переключением Оригинал ↔ Разметка CV"
                        >
                          <img
                            src={m.annotated_image_url || m.raw_image_url || ''}
                            alt={m.instrument_id}
                            className="w-full h-full object-cover"
                            loading="lazy"
                          />
                          <div className="absolute inset-0 bg-black/0 group-hover:bg-black/45 flex items-center justify-center transition-colors">
                            <Eye className="w-3.5 h-3.5 text-white opacity-0 group-hover:opacity-100" />
                          </div>
                        </button>
                      ) : (
                        <div className="w-16 h-10 rounded-md bg-slate-900 border border-slate-800 flex items-center justify-center text-slate-600">
                          <Camera className="w-3.5 h-3.5" />
                        </div>
                      )}
                    </td>

                    <td className="px-3 py-2">
                      <div className="flex items-center gap-2">
                        <InstrumentIcon type={m.instrument_type} className="w-4 h-4 shrink-0" />
                        <div>
                          <div className="flex items-center gap-1.5">
                            <button
                              type="button"
                              onClick={() => openInstrumentHistory(m.instrument_id)}
                              className="font-mono font-bold text-slate-100 hover:text-cyan-300 transition-colors"
                            >
                              {m.instrument_id}
                            </button>
                            <span className="px-1.5 py-0.5 rounded bg-slate-800 font-mono text-[10px] text-slate-300">
                              {m.station_id}
                            </span>
                            <span className="text-[10px] text-slate-500 font-mono-num">
                              M#{m.mission_id}
                            </span>
                          </div>
                          <div className="text-[11px] text-slate-400">
                            {getInstrumentTypeName(m.instrument_type)} • {m.zone_label} •{' '}
                            {formatTimestamp(m.measured_at)}
                          </div>
                        </div>
                      </div>
                    </td>

                    <td className="px-3 py-2 font-mono-num font-bold text-sm text-white">
                      {m.recognized_value !== null ? (
                        <>
                          {formatInstrumentValue(m.recognized_value, m.instrument_type)}{' '}
                          <span className="text-xs font-normal text-slate-400">{m.unit}</span>
                        </>
                      ) : (
                        <span className="text-xs text-slate-400 font-normal">
                          {getErrorLabelRu(m.error_text) || 'Не прочитано'}
                        </span>
                      )}
                    </td>

                    <td className="px-3 py-2 font-mono-num text-slate-300">
                      {m.truth_value !== null
                        ? `${formatInstrumentValue(m.truth_value, m.instrument_type)} ${m.unit}`
                        : '—'}
                    </td>

                    <td className="px-3 py-2 font-mono-num text-slate-400">
                      {m.abs_error !== null ? `±${m.abs_error.toFixed(2)}` : '—'}
                    </td>

                    <td className="px-3 py-2 font-mono-num">
                      {m.confidence !== null ? (
                        <span
                          className={
                            m.confidence >= 0.9
                              ? 'text-emerald-300'
                              : m.confidence >= 0.75
                                ? 'text-amber-300'
                                : 'text-red-300'
                          }
                        >
                          {Math.round(m.confidence * 100)}%
                        </span>
                      ) : (
                        '—'
                      )}
                    </td>

                    <td className="px-3 py-2 font-mono-num text-slate-400">#{m.attempt_no}</td>

                    <td className="px-3 py-2">
                      <ThresholdBadge status={m.threshold_status} compact />
                    </td>

                    <td className="px-3 py-2">
                      <div className="flex items-center gap-1.5 flex-wrap">
                        <ReviewBadge status={m.operator_review_status} />
                        <button
                          type="button"
                          disabled={reviewingId === m.id}
                          onClick={() => void handleReview(m, 'confirmed')}
                          className="p-1 rounded bg-emerald-500/15 hover:bg-emerald-500/30 border border-emerald-500/35 text-emerald-300"
                          title="Подтвердить показание"
                        >
                          <Check className="w-3.5 h-3.5" />
                        </button>
                        <button
                          type="button"
                          disabled={reviewingId === m.id}
                          onClick={() => {
                            setFlagModalItem(m);
                            setFlagNote(m.operator_note ?? '');
                          }}
                          className="p-1 rounded bg-amber-500/15 hover:bg-amber-500/30 border border-amber-500/35 text-amber-300"
                          title="Пометить с замечанием"
                        >
                          <Flag className="w-3.5 h-3.5" />
                        </button>
                      </div>
                      {m.operator_note && (
                        <div className="text-[10px] text-amber-300/90 mt-1 max-w-[200px] truncate">
                          Заметка: {m.operator_note}
                        </div>
                      )}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </div>
      ) : (
        /* Card Gallery View */
        <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 xl:grid-cols-4 gap-3.5">
          {rows.map((m) => (
            <div
              key={m.id}
              className="scada-card rounded-2xl overflow-hidden flex flex-col border border-slate-800 hover:border-cyan-500/40 transition-colors"
            >
              <button
                type="button"
                onClick={() => openPhoto(m)}
                className="group relative aspect-[16/10] bg-[#060A12] w-full overflow-hidden"
              >
                {m.annotated_image_url || m.raw_image_url ? (
                  <img
                    src={m.annotated_image_url || m.raw_image_url || ''}
                    alt={m.instrument_id}
                    className="w-full h-full object-cover"
                    loading="lazy"
                  />
                ) : (
                  <div className="w-full h-full flex items-center justify-center text-slate-600">
                    <Camera className="w-7 h-7" />
                  </div>
                )}
                <div className="absolute top-2 left-2 px-2 py-0.5 rounded bg-black/75 border border-white/10 font-mono text-[11px] font-bold text-white">
                  {m.instrument_id} • {m.station_id}
                </div>
                <div className="absolute top-2 right-2">
                  <ThresholdBadge status={m.threshold_status} compact />
                </div>
              </button>

              <div className="p-3.5 flex-1 flex flex-col justify-between gap-2.5">
                <div>
                  <div className="flex items-baseline justify-between">
                    <div className="font-mono-num text-xl font-bold text-white">
                      {formatInstrumentValue(m.recognized_value, m.instrument_type)}{' '}
                      <span className="text-xs font-normal text-slate-400">{m.unit}</span>
                    </div>
                    <span className="font-mono-num text-xs text-cyan-300">
                      {m.confidence !== null ? `${Math.round(m.confidence * 100)}%` : '—'}
                    </span>
                  </div>
                  <div className="text-[11px] text-slate-400 mt-1 flex items-center justify-between">
                    <span>
                      Эталон{' '}
                      <span className="text-violet-300">(симуляция)</span>:{' '}
                      <strong className="font-mono-num text-slate-200">
                        {m.truth_value !== null
                          ? `${formatInstrumentValue(m.truth_value, m.instrument_type)} ${m.unit}`
                          : '—'}
                      </strong>
                    </span>
                    <span className="font-mono-num">Поп. #{m.attempt_no}</span>
                  </div>
                  {m.error_text && (
                    <div className="text-[11px] text-amber-300 mt-1">
                      {getErrorLabelRu(m.error_text)}
                    </div>
                  )}
                </div>

                <div className="pt-2 border-t border-slate-800/80 flex items-center justify-between gap-1.5">
                  <button
                    type="button"
                    onClick={() => openInstrumentHistory(m.instrument_id)}
                    className="inline-flex items-center gap-1 text-[11px] text-cyan-300 hover:text-cyan-200"
                  >
                    <TrendingUp className="w-3.5 h-3.5" />
                    <span>История</span>
                  </button>

                  <div className="flex items-center gap-1.5">
                    <button
                      type="button"
                      disabled={reviewingId === m.id}
                      onClick={() => void handleReview(m, 'confirmed')}
                      className="inline-flex items-center gap-1 px-2 py-1 rounded-md bg-emerald-500/15 hover:bg-emerald-500/25 border border-emerald-500/35 text-emerald-300 text-[11px] font-medium"
                    >
                      <Check className="w-3 h-3" />
                      <span>Подтв.</span>
                    </button>
                    <button
                      type="button"
                      disabled={reviewingId === m.id}
                      onClick={() => {
                        setFlagModalItem(m);
                        setFlagNote(m.operator_note ?? '');
                      }}
                      className="inline-flex items-center gap-1 px-2 py-1 rounded-md bg-amber-500/15 hover:bg-amber-500/25 border border-amber-500/35 text-amber-300 text-[11px] font-medium"
                    >
                      <Flag className="w-3 h-3" />
                      <span>Замеч.</span>
                    </button>
                  </div>
                </div>
              </div>
            </div>
          ))}
        </div>
      )}

      {/* Operator Flag Note Modal */}
      {flagModalItem && (
        <div className="fixed inset-0 z-50 flex items-center justify-center p-4">
          <div
            className="absolute inset-0 bg-black/70 backdrop-blur-sm"
            onClick={() => setFlagModalItem(null)}
          />
          <div className="relative w-full max-w-md rounded-2xl bg-[#11192C] border border-slate-700 p-5 shadow-2xl space-y-4">
            <div>
              <h3 className="text-sm font-bold text-white">
                Замечание оператора — {flagModalItem.instrument_id}
              </h3>
              <p className="text-xs text-slate-400 mt-0.5">
                Укажите комментарий для журнала аудита и отчёта об инспекции.
              </p>
            </div>
            <textarea
              rows={3}
              value={flagNote}
              onChange={(e) => setFlagNote(e.target.value)}
              placeholder="Например: Проверить калибровку датчика на следующей смене..."
              className="w-full px-3 py-2 rounded-xl bg-[#090D16] border border-slate-700 text-xs text-slate-100"
            />
            <div className="flex justify-end gap-2">
              <button
                type="button"
                onClick={() => setFlagModalItem(null)}
                className="px-3 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 text-xs text-slate-300"
              >
                Отмена
              </button>
              <button
                type="button"
                onClick={() => void handleReview(flagModalItem, 'flagged', flagNote)}
                className="px-4 py-1.5 rounded-lg bg-amber-600 hover:bg-amber-500 text-xs font-bold text-white"
              >
                Сохранить замечание
              </button>
            </div>
          </div>
        </div>
      )}
    </div>
  );
};
