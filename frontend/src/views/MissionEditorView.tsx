import React, { useEffect, useMemo, useState } from 'react';
import {
  ArrowDown,
  ArrowUp,
  CheckSquare,
  Loader2,
  RotateCcw,
  Route as RouteIcon,
  Save,
  Square,
} from 'lucide-react';
import { api } from '../api/client';
import { FactoryMapCanvas } from '../components/FactoryMapCanvas';
import { FALLBACK_STATIONS } from '../constants/factory';
import { useApp } from '../context/AppContext';
import type { RouteItem, RouteWaypoint } from '../types/api';

function buildDefaultWaypoints(): RouteWaypoint[] {
  return FALLBACK_STATIONS.map((s, idx) => ({
    station_id: s.id,
    order_index: idx,
    x: s.stop_x,
    y: s.stop_y,
    yaw_deg: s.stop_yaw_deg,
    camera_pitch_deg: 0,
    camera_yaw_deg: 0,
    expected_instruments: s.instruments.map((i) => i.id),
    max_retries: 2,
    settle_time_s: 0.5,
    enabled: true,
  }));
}

export const MissionEditorView: React.FC = () => {
  const { mapData, stations, telemetry, pushToast } = useApp();

  const [routes, setRoutes] = useState<RouteItem[]>([]);
  const [routeId, setRouteId] = useState<number>(1);
  const [waypoints, setWaypoints] = useState<RouteWaypoint[]>(buildDefaultWaypoints);
  const [selectedIndex, setSelectedIndex] = useState<number>(0);
  const [loading, setLoading] = useState(true);
  const [saving, setSaving] = useState(false);
  const [dirty, setDirty] = useState(false);

  const loadRoutes = async () => {
    setLoading(true);
    try {
      const list = await api.getRoutes();
      if (list.length > 0) {
        setRoutes(list);
        const def = list.find((r) => r.is_default) ?? list[0];
        setRouteId(def.id);
        setWaypoints(def.waypoints.length > 0 ? def.waypoints : buildDefaultWaypoints());
        setDirty(false);
      }
    } catch {
      // keep fallback waypoints
    } finally {
      setLoading(false);
    }
  };

  useEffect(() => {
    void loadRoutes();
  }, []);

  const selectedWp = waypoints[selectedIndex] ?? waypoints[0];
  const selectedStation = stations.find((s) => s.id === selectedWp?.station_id);

  // Estimate total Euclidean polyline distance dock -> enabled waypoints -> dock
  const totalDistanceM = useMemo(() => {
    const enabled = waypoints.filter((w) => w.enabled);
    if (enabled.length === 0) return 0;
    const pts: [number, number][] = [
      mapData.dock_xy,
      ...enabled.map((w) => [w.x, w.y] as [number, number]),
      mapData.dock_xy,
    ];
    let dist = 0;
    for (let i = 1; i < pts.length; i += 1) {
      dist += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
    }
    return dist;
  }, [mapData.dock_xy, waypoints]);

  const enabledCount = waypoints.filter((w) => w.enabled).length;

  const updateSelected = (patch: Partial<RouteWaypoint>) => {
    setWaypoints((prev) =>
      prev.map((wp, i) => (i === selectedIndex ? { ...wp, ...patch } : wp))
    );
    setDirty(true);
  };

  const moveWaypoint = (idx: number, delta: -1 | 1) => {
    const target = idx + delta;
    if (target < 0 || target >= waypoints.length) return;
    setWaypoints((prev) => {
      const copy = [...prev];
      const [item] = copy.splice(idx, 1);
      copy.splice(target, 0, item);
      return copy.map((w, i) => ({ ...w, order_index: i }));
    });
    setSelectedIndex(target);
    setDirty(true);
  };

  const toggleExpectedInstrument = (instId: string) => {
    if (!selectedWp) return;
    const exists = selectedWp.expected_instruments.includes(instId);
    const next = exists
      ? selectedWp.expected_instruments.filter((x) => x !== instId)
      : [...selectedWp.expected_instruments, instId];
    updateSelected({ expected_instruments: next });
  };

  const handleSave = async () => {
    setSaving(true);
    try {
      const updated = await api.updateRouteWaypoints(routeId, waypoints);
      if (updated.waypoints.length > 0) {
        setWaypoints(updated.waypoints);
      }
      setDirty(false);
      pushToast({
        type: 'success',
        title: 'Маршрут сохранён в единой БД',
        detail: `Активных точек: ${enabledCount} из ${waypoints.length}. Запись добавлена в журнал аудита.`,
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка сохранения маршрута',
        detail: err instanceof Error ? err.message : 'Сервер недоступен',
      });
    } finally {
      setSaving(false);
    }
  };

  const allStationInstruments = useMemo(() => {
    if (selectedStation && selectedStation.instruments.length > 0) {
      return selectedStation.instruments.map((i) => i.id);
    }
    if (!selectedWp) return [];
    const st = selectedWp.station_id;
    return [`${st}T`, `${st}G`, `${st}H`, `${st}C`];
  }, [selectedStation, selectedWp]);

  return (
    <div className="space-y-4">
      {/* Header */}
      <div className="scada-card rounded-2xl px-5 py-3.5 flex items-center justify-between flex-wrap gap-3">
        <div className="flex items-center gap-3">
          <div className="w-9 h-9 rounded-xl bg-cyan-500/15 border border-cyan-500/30 flex items-center justify-center">
            <RouteIcon className="w-[18px] h-[18px] text-cyan-300" />
          </div>
          <div>
            <h1 className="text-base font-bold text-white">
              Редактор маршрута инспекции
            </h1>
            <p className="text-xs text-slate-400">
              Порядок обхода 16 станций, позы остановки и камеры, чек-лист приборов, повторы и стабилизация
            </p>
          </div>
        </div>

        <div className="flex items-center gap-2">
          {routes.length > 1 && (
            <select
              value={routeId}
              onChange={(e) => {
                const id = Number(e.target.value);
                setRouteId(id);
                const found = routes.find((r) => r.id === id);
                if (found) {
                  setWaypoints(found.waypoints);
                  setSelectedIndex(0);
                  setDirty(false);
                }
              }}
              className="px-3 py-2 rounded-lg bg-slate-900 border border-slate-700 text-xs text-slate-200"
            >
              {routes.map((r) => (
                <option key={r.id} value={r.id}>
                  {r.name}
                </option>
              ))}
            </select>
          )}

          <button
            type="button"
            onClick={() => void loadRoutes()}
            className="inline-flex items-center gap-1.5 px-3 py-2 rounded-lg bg-slate-800 hover:bg-slate-700 text-xs font-medium text-slate-200 border border-slate-700"
          >
            <RotateCcw className="w-3.5 h-3.5" />
            <span>Сбросить</span>
          </button>

          <button
            type="button"
            disabled={saving}
            onClick={handleSave}
            className="inline-flex items-center gap-1.5 px-4 py-2 rounded-lg bg-cyan-600 hover:bg-cyan-500 disabled:opacity-60 text-white text-xs font-bold shadow-glowCyan transition-colors"
          >
            {saving ? <Loader2 className="w-3.5 h-3.5 animate-spin" /> : <Save className="w-3.5 h-3.5" />}
            <span>{dirty ? 'Сохранить изменения *' : 'Сохранить маршрут'}</span>
          </button>
        </div>
      </div>

      {/* Main 3-zone grid: Waypoint List | Selected Waypoint Form | Live 2D Route Preview */}
      <div className="grid grid-cols-1 xl:grid-cols-12 gap-4">
        {/* Left: Ordered list of 16 waypoints */}
        <div className="xl:col-span-4 scada-card rounded-2xl p-3.5 flex flex-col max-h-[650px]">
          <div className="flex items-center justify-between px-1 pb-2.5 border-b border-slate-800">
            <span className="text-xs font-bold text-slate-200">
              Контрольные точки ({enabledCount}/{waypoints.length})
            </span>
            {loading && <Loader2 className="w-3.5 h-3.5 animate-spin text-cyan-400" />}
          </div>

          <div className="flex-1 overflow-y-auto mt-2 space-y-1.5 pr-1">
            {waypoints.map((wp, idx) => {
              const active = idx === selectedIndex;
              const st = stations.find((s) => s.id === wp.station_id);
              return (
                <div
                  key={`${wp.station_id}-${idx}`}
                  onClick={() => setSelectedIndex(idx)}
                  className={`flex items-center justify-between gap-2 px-2.5 py-2 rounded-xl border cursor-pointer transition-all ${
                    active
                      ? 'bg-cyan-500/15 border-cyan-400/45'
                      : 'bg-[#0C1324] border-slate-800/80 hover:border-slate-700'
                  } ${!wp.enabled ? 'opacity-55' : ''}`}
                >
                  <div className="flex items-center gap-2 min-w-0">
                    <button
                      type="button"
                      onClick={(e) => {
                        e.stopPropagation();
                        setWaypoints((prev) =>
                          prev.map((item, i) =>
                            i === idx ? { ...item, enabled: !item.enabled } : item
                          )
                        );
                        setDirty(true);
                      }}
                      className="text-cyan-400 hover:text-cyan-300"
                      title={wp.enabled ? 'Отключить точку' : 'Включить точку'}
                    >
                      {wp.enabled ? (
                        <CheckSquare className="w-4 h-4" />
                      ) : (
                        <Square className="w-4 h-4 text-slate-500" />
                      )}
                    </button>

                    <span className="w-6 h-6 rounded-md bg-slate-900 border border-slate-700/80 font-mono-num text-[11px] font-bold text-cyan-300 flex items-center justify-center shrink-0">
                      {idx + 1}
                    </span>

                    <div className="min-w-0">
                      <div className="flex items-center gap-1.5">
                        <span className="font-mono text-xs font-bold text-slate-100">
                          {wp.station_id}
                        </span>
                        <span className="text-[11px] text-slate-400 truncate">
                          {st?.zone_label ?? ''}
                        </span>
                      </div>
                      <div className="font-mono-num text-[10px] text-slate-500">
                        ({wp.x.toFixed(2)}, {wp.y.toFixed(2)}) • {wp.yaw_deg}° • {wp.expected_instruments.length} приб.
                      </div>
                    </div>
                  </div>

                  <div className="flex items-center gap-0.5 shrink-0">
                    <button
                      type="button"
                      disabled={idx === 0}
                      onClick={(e) => {
                        e.stopPropagation();
                        moveWaypoint(idx, -1);
                      }}
                      className="p-1 rounded hover:bg-slate-800 text-slate-400 hover:text-white disabled:opacity-25"
                      title="Переместить выше"
                    >
                      <ArrowUp className="w-3.5 h-3.5" />
                    </button>
                    <button
                      type="button"
                      disabled={idx === waypoints.length - 1}
                      onClick={(e) => {
                        e.stopPropagation();
                        moveWaypoint(idx, 1);
                      }}
                      className="p-1 rounded hover:bg-slate-800 text-slate-400 hover:text-white disabled:opacity-25"
                      title="Переместить ниже"
                    >
                      <ArrowDown className="w-3.5 h-3.5" />
                    </button>
                  </div>
                </div>
              );
            })}
          </div>
        </div>

        {/* Center + Right: Form + Live 2D Route Trajectory */}
        <div className="xl:col-span-8 flex flex-col gap-4">
          {/* Live 2D Trajectory Preview */}
          <div className="scada-card rounded-2xl p-4">
            <div className="flex items-center justify-between mb-2.5 flex-wrap gap-2">
              <div>
                <h2 className="text-sm font-bold text-slate-100">
                  Предпросмотр траектории обхода (1 → {enabledCount})
                </h2>
                <p className="text-[11px] text-slate-400">
                  Кликните на точку на карте для редактирования параметров съёмки
                </p>
              </div>
              <div className="flex items-center gap-3 text-xs font-mono-num">
                <span className="px-2.5 py-1 rounded-lg bg-slate-900 border border-slate-800 text-cyan-300">
                  Точек: {enabledCount}
                </span>
                <span className="px-2.5 py-1 rounded-lg bg-slate-900 border border-slate-800 text-slate-200">
                  Оценка пути: ~{totalDistanceM.toFixed(1)} м
                </span>
              </div>
            </div>

            <div className="h-[310px]">
              <FactoryMapCanvas
                mapData={mapData}
                stations={stations}
                telemetry={telemetry}
                editorWaypoints={waypoints}
                selectedStationId={selectedWp?.station_id}
                onSelectStation={(stId) => {
                  const foundIdx = waypoints.findIndex((w) => w.station_id === stId);
                  if (foundIdx >= 0) setSelectedIndex(foundIdx);
                }}
                interactive
              />
            </div>
          </div>

          {/* Selected Waypoint Editor Form */}
          {selectedWp && (
            <div className="scada-card rounded-2xl p-4 space-y-4">
              <div className="flex items-center justify-between border-b border-slate-800 pb-3">
                <div>
                  <h3 className="text-sm font-bold text-white">
                    Параметры точки #{selectedIndex + 1} — Станция {selectedWp.station_id}
                  </h3>
                  <p className="text-xs text-slate-400">
                    {selectedStation?.zone_label} • {selectedStation?.mount}
                  </p>
                </div>
                <label className="inline-flex items-center gap-2 text-xs font-medium text-slate-200 cursor-pointer">
                  <input
                    type="checkbox"
                    checked={selectedWp.enabled}
                    onChange={(e) => updateSelected({ enabled: e.target.checked })}
                    className="rounded border-slate-600 bg-slate-900 text-cyan-500"
                  />
                  <span>Включена в маршрут</span>
                </label>
              </div>

              <div className="grid grid-cols-2 md:grid-cols-4 gap-3">
                <label className="space-y-1">
                  <span className="text-[11px] text-slate-400">Координата X (м)</span>
                  <input
                    type="number"
                    step="0.05"
                    value={selectedWp.x}
                    onChange={(e) => updateSelected({ x: Number(e.target.value) })}
                    className="w-full px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700 font-mono-num text-xs text-slate-100"
                  />
                </label>
                <label className="space-y-1">
                  <span className="text-[11px] text-slate-400">Координата Y (м)</span>
                  <input
                    type="number"
                    step="0.05"
                    value={selectedWp.y}
                    onChange={(e) => updateSelected({ y: Number(e.target.value) })}
                    className="w-full px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700 font-mono-num text-xs text-slate-100"
                  />
                </label>
                <label className="space-y-1">
                  <span className="text-[11px] text-slate-400">Курс робота Yaw (°)</span>
                  <input
                    type="number"
                    step="5"
                    value={selectedWp.yaw_deg}
                    onChange={(e) => updateSelected({ yaw_deg: Number(e.target.value) })}
                    className="w-full px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700 font-mono-num text-xs text-slate-100"
                  />
                </label>
                <label className="space-y-1">
                  <span className="text-[11px] text-slate-400">Стабилизация (с)</span>
                  <input
                    type="number"
                    step="0.1"
                    min="0"
                    max="10"
                    value={selectedWp.settle_time_s}
                    onChange={(e) => updateSelected({ settle_time_s: Number(e.target.value) })}
                    className="w-full px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700 font-mono-num text-xs text-slate-100"
                  />
                </label>

                <label className="space-y-1">
                  <span className="text-[11px] text-slate-400">Наклон камеры Pitch (°)</span>
                  <input
                    type="number"
                    step="1"
                    min="-30"
                    max="30"
                    value={selectedWp.camera_pitch_deg}
                    onChange={(e) => updateSelected({ camera_pitch_deg: Number(e.target.value) })}
                    className="w-full px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700 font-mono-num text-xs text-slate-100"
                  />
                </label>
                <label className="space-y-1">
                  <span className="text-[11px] text-slate-400">Поворот камеры Yaw (°)</span>
                  <input
                    type="number"
                    step="1"
                    min="-45"
                    max="45"
                    value={selectedWp.camera_yaw_deg}
                    onChange={(e) => updateSelected({ camera_yaw_deg: Number(e.target.value) })}
                    className="w-full px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700 font-mono-num text-xs text-slate-100"
                  />
                </label>
                <label className="space-y-1">
                  <span className="text-[11px] text-slate-400">Макс. повторов съёмки</span>
                  <input
                    type="number"
                    step="1"
                    min="0"
                    max="5"
                    value={selectedWp.max_retries}
                    onChange={(e) => updateSelected({ max_retries: Number(e.target.value) })}
                    className="w-full px-2.5 py-1.5 rounded-lg bg-[#0B1120] border border-slate-700 font-mono-num text-xs text-slate-100"
                  />
                </label>
              </div>

              {/* Expected instruments checklist */}
              <div>
                <div className="text-[11px] text-slate-400 mb-2">
                  Ожидаемые приборы на контрольной точке (чек-лист CV):
                </div>
                <div className="flex items-center flex-wrap gap-2">
                  {allStationInstruments.map((instId) => {
                    const checked = selectedWp.expected_instruments.includes(instId);
                    return (
                      <button
                        key={instId}
                        type="button"
                        onClick={() => toggleExpectedInstrument(instId)}
                        className={`inline-flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg border font-mono text-xs transition-colors ${
                          checked
                            ? 'bg-cyan-500/15 border-cyan-400/45 text-cyan-200'
                            : 'bg-slate-900 border-slate-800 text-slate-500 hover:text-slate-300'
                        }`}
                      >
                        {checked ? (
                          <CheckSquare className="w-3.5 h-3.5 text-cyan-400" />
                        ) : (
                          <Square className="w-3.5 h-3.5" />
                        )}
                        <span>{instId}</span>
                      </button>
                    );
                  })}
                </div>
              </div>
            </div>
          )}
        </div>
      </div>
    </div>
  );
};
