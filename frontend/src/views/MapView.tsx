import React, { useEffect, useMemo, useState } from 'react';
import {
  Camera,
  Eye,
  Layers,
  MapPin,
  Radar,
  Route,
  ShieldAlert,
  Tag,
  TrendingUp,
  X,
} from 'lucide-react';
import { FactoryMapCanvas, type MapLayerOptions } from '../components/FactoryMapCanvas';
import {
  InstrumentIcon,
  MissionStateBadge,
  ThresholdBadge,
  getInstrumentTypeName,
} from '../components/StatusBadges';
import { formatInstrumentValue, formatTimestamp, getErrorLabelRu } from '../constants/factory';
import { useApp } from '../context/AppContext';

export const MapView: React.FC = () => {
  const {
    mapData,
    stations,
    telemetry,
    focusedMapStationId,
    setFocusedMapStationId,
    openInstrumentHistory,
    setLightbox,
  } = useApp();

  const [layers, setLayers] = useState<MapLayerOptions>({
    showSlam: false,
    showRoutes: true,
    showLidar: true,
    showZoneLabels: true,
  });

  const [selectedId, setSelectedId] = useState<string | null>(focusedMapStationId ?? 'P03');

  useEffect(() => {
    if (focusedMapStationId) {
      setSelectedId(focusedMapStationId);
      setFocusedMapStationId(null);
    }
  }, [focusedMapStationId, setFocusedMapStationId]);

  const selectedStation = useMemo(
    () => stations.find((s) => s.id === selectedId) ?? null,
    [selectedId, stations]
  );

  const toggleLayer = (key: keyof MapLayerOptions) => {
    setLayers((prev) => ({ ...prev, [key]: !prev[key] }));
  };

  return (
    <div className="h-[calc(100vh-5.5rem)] min-h-[600px] flex flex-col gap-3">
      {/* Top Map Toolbar */}
      <div className="scada-card rounded-xl px-4 py-2.5 flex items-center justify-between flex-wrap gap-3 shrink-0">
        <div className="flex items-center gap-3">
          <div>
            <h1 className="text-sm font-bold text-white flex items-center gap-2">
              <span>Интерактивная карта цеха • ЦЕХ-2 (34×22 м)</span>
              <MissionStateBadge
                state={telemetry.mission_state}
                labelOverride={telemetry.mission_state_ru}
                size="sm"
              />
            </h1>
            <p className="text-[11px] text-slate-400">
              Колесо мыши — масштаб, перетаскивание — панорамирование, клик по станции — карточка приборов.
            </p>
          </div>
        </div>

        {/* Layer toggles */}
        <div className="flex items-center gap-1.5 flex-wrap">
          {[
            { key: 'showSlam' as const, label: 'SLAM-карта', icon: Layers },
            { key: 'showRoutes' as const, label: 'Маршруты', icon: Route },
            { key: 'showLidar' as const, label: 'LiDAR /scan', icon: Radar },
            { key: 'showZoneLabels' as const, label: 'Подписи зон', icon: Tag },
          ].map(({ key, label, icon: Icon }) => {
            const active = layers[key];
            return (
              <button
                key={key}
                type="button"
                onClick={() => toggleLayer(key)}
                className={`inline-flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors ${
                  active
                    ? 'bg-cyan-500/15 border-cyan-400/40 text-cyan-200'
                    : 'bg-slate-900/80 border-slate-800 text-slate-400 hover:text-slate-200'
                }`}
              >
                <Icon className="w-3.5 h-3.5" />
                <span>{label}</span>
              </button>
            );
          })}
        </div>
      </div>

      {/* Main Split: 60 FPS Map Canvas + Station Side Inspector */}
      <div className="flex-1 min-h-0 flex gap-3.5">
        <div className="flex-1 min-w-0 relative flex flex-col gap-2">
          {/* Dynamic obstacle alert ribbon */}
          {telemetry.safety.obstacle_detected && (
            <div className="rounded-xl bg-red-950/85 border border-red-500/50 px-4 py-2.5 flex items-center justify-between gap-3 shadow-glowRed shrink-0">
              <div className="flex items-center gap-2.5">
                <ShieldAlert className="w-5 h-5 text-red-400 animate-pulse shrink-0" />
                <div className="text-xs">
                  <span className="font-bold text-red-200">
                    ДИНАМИЧЕСКОЕ ПРЕПЯТСТВИЕ НА МАРШРУТЕ
                  </span>
                  <span className="text-red-300/90 ml-2">
                    Остановка на безопасной дистанции{' '}
                    <strong className="font-mono-num">
                      {telemetry.safety.obstacle_distance_m?.toFixed(2) ?? '1.05'} м
                    </strong>{' '}
                    (≥ 1.0 м).{' '}
                    {telemetry.safety.rerouting
                      ? 'Выполняется объезд по южному коридору!'
                      : 'После 10.0 с активируется южный обход.'}
                  </span>
                </div>
              </div>
              <div className="px-3 py-1 rounded-lg bg-red-600/90 text-white font-mono-num text-xs font-bold shrink-0">
                Ожидание: {telemetry.safety.obstacle_wait_elapsed_s.toFixed(1)} /{' '}
                {telemetry.safety.obstacle_wait_limit_s.toFixed(1)} с
              </div>
            </div>
          )}

          <div className="flex-1 min-h-0">
            <FactoryMapCanvas
              mapData={mapData}
              stations={stations}
              telemetry={telemetry}
              layers={layers}
              selectedStationId={selectedId}
              onSelectStation={(id) => setSelectedId(id)}
              interactive
            />
          </div>

          {/* Map Legend bar */}
          <div className="scada-card-flat rounded-xl px-3.5 py-2 flex items-center justify-between flex-wrap gap-3 text-[11px] text-slate-400 shrink-0">
            <div className="flex items-center flex-wrap gap-4">
              <span className="inline-flex items-center gap-1.5">
                <span className="w-2.5 h-2.5 rounded-full bg-emerald-500" /> Норма
              </span>
              <span className="inline-flex items-center gap-1.5">
                <span className="w-2.5 h-2.5 rounded-full bg-amber-500" /> Предупреждение
              </span>
              <span className="inline-flex items-center gap-1.5">
                <span className="w-2.5 h-2.5 rounded-full bg-red-500" /> Авария
              </span>
              <span className="inline-flex items-center gap-1.5">
                <span className="w-2.5 h-2.5 rounded-full bg-slate-400" /> Не прочитано
              </span>
              <span className="inline-flex items-center gap-1.5">
                <span className="w-4 h-0.5 bg-cyan-400 inline-block" /> Основной маршрут
              </span>
              <span className="inline-flex items-center gap-1.5">
                <span className="w-4 h-0.5 bg-amber-400 border-b border-dashed inline-block" /> Южный обход
              </span>
            </div>
            <div className="font-mono-num text-slate-300">
              Док: [{mapData.dock_xy[0].toFixed(1)}, {mapData.dock_xy[1].toFixed(1)}] • Go2: [
              {telemetry.robot.x.toFixed(2)}, {telemetry.robot.y.toFixed(2)}]
            </div>
          </div>
        </div>

        {/* Sleek Station Side Inspector Card */}
        {selectedStation && (
          <aside className="w-[340px] shrink-0 scada-card rounded-2xl flex flex-col overflow-hidden">
            <div className="px-4 py-3.5 border-b border-slate-800 flex items-start justify-between gap-2 bg-gradient-to-r from-cyan-500/10 to-transparent">
              <div>
                <div className="flex items-center gap-2">
                  <span className="font-mono text-base font-bold text-white">
                    Станция {selectedStation.id}
                  </span>
                  <span className="px-1.5 py-0.5 rounded bg-slate-800 border border-slate-700 font-mono-num text-[10px] text-cyan-300">
                    Tag #{selectedStation.tag_id}
                  </span>
                </div>
                <div className="text-xs text-slate-400 mt-0.5">
                  {selectedStation.zone_label} • {selectedStation.mount}
                </div>
              </div>
              <button
                type="button"
                onClick={() => setSelectedId(null)}
                className="p-1 rounded-lg text-slate-400 hover:text-white hover:bg-slate-800"
                aria-label="Закрыть инспектор станции"
              >
                <X className="w-4 h-4" />
              </button>
            </div>

            <div className="flex-1 overflow-y-auto p-4 space-y-4">
              {/* Thumbnail preview */}
              <div className="rounded-xl overflow-hidden bg-[#070B14] border border-slate-800">
                {selectedStation.latest_annotated_image_url || selectedStation.latest_raw_image_url ? (
                  <button
                    type="button"
                    onClick={() =>
                      setLightbox({
                        title: `Станция ${selectedStation.id} — Последний кадр щита`,
                        subtitle: `${selectedStation.zone_label} • ${formatTimestamp(selectedStation.latest_captured_at, true)}`,
                        rawUrl: selectedStation.latest_raw_image_url,
                        annotatedUrl: selectedStation.latest_annotated_image_url,
                        initialMode: 'annotated',
                        metadata: [
                          { label: 'Станция', value: selectedStation.id },
                          { label: 'AprilTag', value: `tag36h11 #${selectedStation.tag_id}` },
                          {
                            label: 'Точка съёмки',
                            value: `(${selectedStation.stop_x.toFixed(2)}, ${selectedStation.stop_y.toFixed(2)}) • ${selectedStation.stop_yaw_deg}°`,
                          },
                        ],
                      })
                    }
                    className="group relative block w-full aspect-[16/9]"
                  >
                    <img
                      src={
                        selectedStation.latest_annotated_image_url ||
                        selectedStation.latest_raw_image_url ||
                        ''
                      }
                      alt={`Станция ${selectedStation.id}`}
                      className="w-full h-full object-cover"
                    />
                    <div className="absolute inset-0 bg-black/0 group-hover:bg-black/40 transition-colors flex items-center justify-center">
                      <span className="opacity-0 group-hover:opacity-100 transition-opacity inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-slate-900/90 text-xs font-semibold text-white border border-cyan-400/40">
                        <Eye className="w-3.5 h-3.5 text-cyan-400" />
                        Открыть фото CV
                      </span>
                    </div>
                  </button>
                ) : (
                  <div className="aspect-[16/9] flex flex-col items-center justify-center text-slate-500 text-xs gap-1.5">
                    <Camera className="w-6 h-6 text-slate-600" />
                    <span>Нет сохранённого кадра станции</span>
                  </div>
                )}
                <div className="px-3 py-1.5 bg-slate-900/80 border-t border-slate-800/80 flex items-center justify-between text-[11px] text-slate-400 font-mono-num">
                  <span className="flex items-center gap-1">
                    <MapPin className="w-3 h-3 text-cyan-400" />
                    ({selectedStation.stop_x.toFixed(2)}, {selectedStation.stop_y.toFixed(2)})
                  </span>
                  <span>{formatTimestamp(selectedStation.latest_captured_at, true)}</span>
                </div>
              </div>

              {/* 4 Instruments */}
              <div className="space-y-2">
                <div className="text-[11px] font-semibold uppercase tracking-wider text-slate-400">
                  Приборы на щите ({selectedStation.instruments.length})
                </div>
                {selectedStation.instruments.map((inst) => (
                  <div
                    key={inst.id}
                    className="rounded-xl bg-[#0C1324] border border-slate-800/90 hover:border-cyan-500/35 p-3 transition-colors"
                  >
                    <div className="flex items-center justify-between gap-2">
                      <div className="flex items-center gap-2 min-w-0">
                        <InstrumentIcon type={inst.kind} className="w-4 h-4 shrink-0" />
                        <div className="min-w-0">
                          <div className="flex items-center gap-1.5">
                            <span className="font-mono text-xs font-bold text-slate-100">
                              {inst.id}
                            </span>
                            <span className="text-[11px] text-slate-400 truncate">
                              {getInstrumentTypeName(inst.kind)}
                            </span>
                          </div>
                        </div>
                      </div>
                      <ThresholdBadge status={inst.latest_threshold_status} compact />
                    </div>

                    <div className="mt-2 flex items-baseline justify-between gap-2">
                      <div className="font-mono-num text-lg font-bold text-white">
                        {formatInstrumentValue(inst.latest_value, inst.kind)}{' '}
                        <span className="text-xs font-normal text-slate-400">{inst.unit}</span>
                      </div>
                      <div className="flex items-center gap-2">
                        {inst.latest_confidence !== null && inst.latest_confidence !== undefined && (
                          <span className="font-mono-num text-[11px] text-slate-400">
                            CV {Math.round(inst.latest_confidence * 100)}%
                          </span>
                        )}
                        <button
                          type="button"
                          onClick={() => openInstrumentHistory(inst.id)}
                          className="inline-flex items-center gap-1 px-2 py-1 rounded bg-slate-800 hover:bg-cyan-600/30 text-[11px] text-cyan-300 border border-slate-700 hover:border-cyan-500/40 transition-colors"
                        >
                          <TrendingUp className="w-3 h-3" />
                          <span>История</span>
                        </button>
                      </div>
                    </div>

                    {inst.latest_error_text && (
                      <div className="mt-1.5 text-[11px] text-amber-300/90">
                        Причина: {getErrorLabelRu(inst.latest_error_text)}
                      </div>
                    )}
                  </div>
                ))}
              </div>
            </div>
          </aside>
        )}
      </div>
    </div>
  );
};
