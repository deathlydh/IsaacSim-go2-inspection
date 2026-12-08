import React, { useCallback, useEffect, useState } from 'react';
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  BatteryCharging,
  CheckCircle2,
  Eye,
  Gamepad2,
  Image as ImageIcon,
  Map as MapIcon,
  OctagonAlert,
  Pause,
  Play,
  Radar,
  RotateCcw,
  RotateCw,
  ShieldAlert,
  SkipForward,
  Square,
  Wrench,
  XCircle,
} from 'lucide-react';
import { api } from '../api/client';
import { CameraFeed } from '../components/CameraFeed';
import { FactoryMapCanvas, type MapLayerOptions } from '../components/FactoryMapCanvas';
import { SimModeSeedControl, formatSimModeRu } from '../components/SimModeSeedControl';
import {
  InstrumentIcon,
  MissionStateBadge,
  SeverityBadge,
  ThresholdBadge,
  getInstrumentTypeName,
} from '../components/StatusBadges';
import {
  STEP_RU,
  formatInstrumentValue,
  formatTimestamp,
  getErrorLabelRu,
} from '../constants/factory';
import { useApp } from '../context/AppContext';

const MINI_MAP_LAYERS: MapLayerOptions = {
  showSlam: false,
  showRoutes: true,
  showLidar: true,
  showZoneLabels: true,
};

export const ActiveMissionView: React.FC = () => {
  const {
    telemetry,
    systemStatus,
    mapData,
    stations,
    events,
    setActiveView,
    openStationOnMap,
    pushToast,
    refreshMissions,
    refreshStatus,
    triggerEstop,
    clearEstop,
    startQuickInspection,
    setLightbox,
    openInstrumentHistory,
    activeMissionSeed,
    activeMissionSimMode,
  } = useApp();

  const [analysisImgMode, setAnalysisImgMode] = useState<'annotated' | 'raw'>('annotated');
  const [teleopKeyboardEnabled, setTeleopKeyboardEnabled] = useState(false);
  const [activeTeleopKey, setActiveTeleopKey] = useState<string | null>(null);
  const [cmdBusy, setCmdBusy] = useState<string | null>(null);

  const missionId = telemetry.mission_id;
  const state = telemetry.mission_state;
  const isTerminalOrIdle = [
    'idle',
    'created',
    'awaiting_manual_start',
    'cancelled',
    'completed_success',
    'completed_with_warnings',
    'completed_with_error',
  ].includes(state);

  const isPaused = state === 'paused';
  const isIntervention = state === 'intervention_required';
  const isActive = !isTerminalOrIdle;

  const runMissionAction = async (
    key: string,
    fn: () => Promise<unknown>,
    successTitle: string
  ) => {
    setCmdBusy(key);
    try {
      await fn();
      pushToast({ type: 'success', title: successTitle });
      void refreshMissions();
      void refreshStatus();
    } catch (err) {
      pushToast({
        type: 'error',
        title: `Ошибка команды «${successTitle}»`,
        detail: err instanceof Error ? err.message : 'Нет ответа от сервера',
      });
    } finally {
      setCmdBusy(null);
    }
  };

  const handleStart = async () => {
    if (missionId && (state === 'created' || state === 'awaiting_manual_start')) {
      await runMissionAction('start', () => api.startMission(missionId), 'Миссия запущена');
    } else {
      setCmdBusy('start');
      try {
        await startQuickInspection();
      } finally {
        setCmdBusy(null);
      }
    }
  };

  const sendTeleop = useCallback(
    async (vx: number, vy: number, wz: number, label?: string) => {
      if (telemetry.safety.estop_active) {
        pushToast({
          type: 'warning',
          title: 'Телеоперация заблокирована (E-STOP)',
          detail: 'Сначала сбросьте аппаратную защёлку E-STOP.',
        });
        return;
      }
      setActiveTeleopKey(label ?? null);
      try {
        await api.sendTeleop({ vx, vy, wz, duration_s: 0.35 });
      } catch (err) {
        pushToast({
          type: 'warning',
          title: 'Команда телеоперации не принята',
          detail: err instanceof Error ? err.message : 'Поставьте миссию на паузу для ручного управления',
        });
      } finally {
        window.setTimeout(() => setActiveTeleopKey(null), 220);
      }
    },
    [pushToast, telemetry.safety.estop_active]
  );

  // Live Keyboard capture (WASD / Arrows / Q / E / Space) when armed
  useEffect(() => {
    if (!teleopKeyboardEnabled) return;
    const onKeyDown = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement | null;
      if (target && ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName)) return;
      const k = e.key.toLowerCase();
      if (k === 'w' || e.key === 'ArrowUp') {
        e.preventDefault();
        void sendTeleop(0.45, 0, 0, 'fwd');
      } else if (k === 's' || e.key === 'ArrowDown') {
        e.preventDefault();
        void sendTeleop(-0.35, 0, 0, 'back');
      } else if (k === 'a' || e.key === 'ArrowLeft') {
        e.preventDefault();
        void sendTeleop(0, 0.3, 0, 'left');
      } else if (k === 'd' || e.key === 'ArrowRight') {
        e.preventDefault();
        void sendTeleop(0, -0.3, 0, 'right');
      } else if (k === 'q') {
        e.preventDefault();
        void sendTeleop(0, 0, 0.55, 'rotL');
      } else if (k === 'e') {
        e.preventDefault();
        void sendTeleop(0, 0, -0.55, 'rotR');
      } else if (e.code === 'Space') {
        e.preventDefault();
        void sendTeleop(0, 0, 0, 'stop');
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [sendTeleop, teleopKeyboardEnabled]);

  const analysis = telemetry.last_station_analysis;
  const analysisImgUrl =
    analysisImgMode === 'annotated'
      ? analysis?.annotated_image_url || analysis?.raw_image_url
      : analysis?.raw_image_url || analysis?.annotated_image_url;

  const recentEvents = events.slice(0, 40);

  return (
    <div className="space-y-4">
      {/* Row 1: Side-by-side Live Camera Feed + Compact Live 2D/LiDAR Factory Mini-Map */}
      <div className="grid grid-cols-1 lg:grid-cols-12 gap-4 items-stretch">
        <div className="lg:col-span-6 min-w-0">
          <CameraFeed className="h-full" />
        </div>

        <div className="lg:col-span-6 min-w-0 rounded-xl overflow-hidden bg-[#060A12] border border-slate-800/90 flex flex-col">
          {/* Mini-Map Top HUD Bar */}
          <div className="px-3 py-2 bg-[#0D1526]/95 border-b border-slate-800/80 flex items-center justify-between gap-2 min-w-0">
            <div className="flex items-center gap-2 min-w-0">
              <MapIcon className="w-3.5 h-3.5 text-cyan-400 shrink-0" />
              <span className="text-xs font-semibold text-slate-100 truncate">
                Карта цеха • LiDAR 360°
              </span>
              <span
                className={`inline-flex items-center gap-1 px-1.5 py-0.5 rounded border text-[10px] font-mono-num whitespace-nowrap ${
                  telemetry.lidar_points.length > 0
                    ? 'bg-cyan-500/15 border-cyan-400/35 text-cyan-200'
                    : 'bg-slate-800/80 border-slate-700 text-slate-400'
                }`}
                title="Точки реального 360° LiDAR-скана на карте"
              >
                <Radar className="w-3 h-3" />
                <span>{telemetry.lidar_points.length}</span>
              </span>
            </div>

            <div className="flex items-center gap-1.5 shrink-0">
              <span className="hidden sm:inline-flex px-2 py-0.5 rounded bg-slate-900/90 border border-slate-700/80 text-[10px] font-mono-num text-cyan-300 whitespace-nowrap">
                X {telemetry.robot.x.toFixed(1)} · Y {telemetry.robot.y.toFixed(1)} ·{' '}
                {Math.round(telemetry.robot.yaw_deg)}°
              </span>
              <button
                type="button"
                onClick={() => setActiveView('map')}
                className="inline-flex items-center gap-1 px-2 py-1 rounded-md bg-slate-800/80 hover:bg-slate-700 border border-slate-700 text-[11px] font-medium text-cyan-300 whitespace-nowrap transition-colors"
                title="Открыть полную интерактивную карту цеха"
              >
                <span>Карта</span>
                <ArrowRight className="w-3 h-3" />
              </button>
            </div>
          </div>

          {/* Live FactoryMapCanvas */}
          <div className="relative flex-1 min-h-[245px] lg:min-h-[260px]">
            <FactoryMapCanvas
              mapData={mapData}
              stations={stations}
              telemetry={telemetry}
              layers={MINI_MAP_LAYERS}
              selectedStationId={telemetry.progress.current_station_id}
              onSelectStation={(stId) => openStationOnMap(stId)}
              compact
              interactive
              className="border-0 rounded-none h-full"
            />
          </div>

          {/* Compact Legend & Walk Status Footer */}
          <div className="px-3 py-1.5 bg-[#0D1526]/95 border-t border-slate-800/80 flex items-center justify-between gap-2 text-[10px] text-slate-400">
            <div className="flex items-center gap-2.5 flex-wrap">
              <span className="inline-flex items-center gap-1">
                <span className="w-2 h-2 rounded-sm bg-sky-400" />
                <span>Go2</span>
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="w-3 h-0.5 bg-cyan-300" />
                <span>Путь</span>
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="w-1.5 h-1.5 rounded-full bg-cyan-400" />
                <span>LiDAR</span>
              </span>
              <span className="hidden sm:inline text-slate-500">16 станций</span>
            </div>
            <div className="flex items-center gap-2 font-mono-num shrink-0">
              {telemetry.progress.current_station_id && (
                <span className="px-1.5 py-0.5 rounded bg-cyan-500/15 border border-cyan-400/35 text-cyan-200 font-semibold">
                  Цель: {telemetry.progress.current_station_id}
                </span>
              )}
              {systemStatus.active_mode === 'isaac' && systemStatus.isaac_sim.connected && (
                <span className="text-emerald-300">
                  {systemStatus.isaac_sim.walk_status && systemStatus.isaac_sim.walk_status !== 'idle'
                    ? `3D: ${systemStatus.isaac_sim.walk_status}`
                    : '3D готов'}
                </span>
              )}
            </div>
          </div>
        </div>
      </div>

      {/* Row 2: Mission Analysis & Event Stream (Left) + Controls & 16-Station Tracker (Right) */}
      <div className="grid grid-cols-1 xl:grid-cols-12 gap-4">
        {/* LEFT COLUMN (7 cols): Last Station Analysis + Event Stream */}
        <div className="xl:col-span-7 space-y-4">
          {/* Last Station Analysis Card */}
          <div className="scada-card rounded-2xl p-4 space-y-3.5">
            <div className="flex items-center justify-between flex-wrap gap-2">
              <div>
                <h2 className="text-sm font-bold text-white flex items-center gap-2">
                  <span>Последний анализ станции</span>
                  {analysis?.station_id && (
                    <span className="px-2 py-0.5 rounded bg-cyan-500/15 border border-cyan-400/35 font-mono text-xs text-cyan-200">
                      {analysis.station_id}
                    </span>
                  )}
                </h2>
                <p className="text-[11px] text-slate-400 mt-0.5">
                  {analysis?.captured_at
                    ? `Захват кадра: ${formatTimestamp(analysis.captured_at, true)} • 4 прибора на щите`
                    : 'После подхода к ближайшей станции здесь появятся распознанные показания CV.'}
                </p>
              </div>

              {analysis && (analysis.raw_image_url || analysis.annotated_image_url) && (
                <div className="inline-flex rounded-lg bg-slate-900 p-0.5 border border-slate-700/80">
                  <button
                    type="button"
                    onClick={() => setAnalysisImgMode('raw')}
                    className={`inline-flex items-center gap-1 px-2.5 py-1 rounded-md text-[11px] font-medium transition-colors ${
                      analysisImgMode === 'raw'
                        ? 'bg-cyan-600 text-white'
                        : 'text-slate-400 hover:text-slate-200'
                    }`}
                  >
                    <ImageIcon className="w-3 h-3" />
                    <span>Оригинал</span>
                  </button>
                  <button
                    type="button"
                    onClick={() => setAnalysisImgMode('annotated')}
                    className={`inline-flex items-center gap-1 px-2.5 py-1 rounded-md text-[11px] font-medium transition-colors ${
                      analysisImgMode === 'annotated'
                        ? 'bg-cyan-600 text-white'
                        : 'text-slate-400 hover:text-slate-200'
                    }`}
                  >
                    <Eye className="w-3 h-3" />
                    <span>Разметка CV</span>
                  </button>
                </div>
              )}
            </div>

            {analysis ? (
              <div className="grid grid-cols-1 md:grid-cols-12 gap-3.5">
                {/* Station snapshot thumbnail */}
                {analysisImgUrl && (
                  <button
                    type="button"
                    onClick={() =>
                      setLightbox({
                        title: `Анализ станции ${analysis.station_id}`,
                        subtitle: `Кадр ${formatTimestamp(analysis.captured_at, true)}`,
                        rawUrl: analysis.raw_image_url,
                        annotatedUrl: analysis.annotated_image_url,
                        initialMode: analysisImgMode,
                      })
                    }
                    className="md:col-span-5 group relative rounded-xl overflow-hidden bg-[#060A12] border border-slate-800 aspect-[16/10] md:aspect-auto"
                  >
                    <img
                      src={analysisImgUrl}
                      alt={`Станция ${analysis.station_id}`}
                      className="w-full h-full object-cover"
                    />
                    <div className="absolute inset-0 bg-black/0 group-hover:bg-black/45 transition-colors flex items-center justify-center">
                      <span className="opacity-0 group-hover:opacity-100 text-xs font-semibold text-white bg-slate-950/90 px-2.5 py-1 rounded-lg border border-cyan-400/40">
                        Увеличить кадр
                      </span>
                    </div>
                  </button>
                )}

                {/* 4 Recognized instrument cards */}
                <div
                  className={`${
                    analysisImgUrl ? 'md:col-span-7' : 'md:col-span-12'
                  } grid grid-cols-2 gap-2.5`}
                >
                  {analysis.readings.map((r) => (
                    <button
                      key={r.instrument_id}
                      type="button"
                      onClick={() => openInstrumentHistory(r.instrument_id)}
                      className="text-left rounded-xl bg-[#0B1222] border border-slate-800 hover:border-cyan-500/40 p-2.5 transition-colors"
                    >
                      <div className="flex items-center justify-between gap-1">
                        <div className="flex items-center gap-1.5 min-w-0">
                          <InstrumentIcon type={r.instrument_type} className="w-3.5 h-3.5 shrink-0" />
                          <span className="font-mono text-xs font-bold text-slate-100">
                            {r.instrument_id}
                          </span>
                        </div>
                        <ThresholdBadge status={r.threshold_status} compact />
                      </div>

                      <div className="mt-1.5 flex items-baseline justify-between gap-1">
                        <span className="font-mono-num text-xl font-bold text-white">
                          {formatInstrumentValue(r.value, r.instrument_type)}
                          <span className="text-[11px] font-normal text-slate-400 ml-1">
                            {r.unit}
                          </span>
                        </span>
                        <span className="font-mono-num text-[11px] text-cyan-300/90">
                          {r.confidence !== null ? `${Math.round(r.confidence * 100)}%` : '—'}
                        </span>
                      </div>

                      <div className="text-[10px] text-slate-500 mt-0.5 truncate">
                        {r.error
                          ? `Отказ CV: ${getErrorLabelRu(r.error)}`
                          : getInstrumentTypeName(r.instrument_type)}
                      </div>
                    </button>
                  ))}
                </div>
              </div>
            ) : (
              <div className="rounded-xl bg-[#0B1221] border border-dashed border-slate-800 py-8 text-center text-xs text-slate-500">
                Запустите инспекцию или любой демо-сценарий — результаты анализа щитов появятся здесь в реальном времени.
              </div>
            )}
          </div>
        </div>

        {/* RIGHT COLUMN (5 cols): Mission State + 16-station tracker + Operator Controls + Teleop */}
        <div className="xl:col-span-5 space-y-4">
          {/* Status + 16-Station Progress Tracker */}
          <div className="scada-card rounded-2xl p-4 space-y-3.5">
            <div className="flex items-start justify-between gap-2">
              <div>
                <div className="flex items-center gap-2 flex-wrap">
                  <MissionStateBadge
                    state={telemetry.mission_state}
                    labelOverride={telemetry.mission_state_ru}
                  />
                  {missionId && (
                    <span className="font-mono-num text-xs text-slate-400">
                      #{missionId}
                    </span>
                  )}
                  {activeMissionSeed !== null && (
                    <span className="px-2 py-0.5 rounded-md bg-slate-900 border border-cyan-500/35 font-mono-num text-[11px] text-cyan-200">
                      Seed: {activeMissionSeed}
                    </span>
                  )}
                  {activeMissionSimMode && (
                    <span className="px-2 py-0.5 rounded-md bg-slate-800/80 border border-slate-700 text-[11px] text-slate-300">
                      {formatSimModeRu(activeMissionSimMode)}
                    </span>
                  )}
                </div>
                <div className="text-xs text-slate-400 mt-1.5">
                  {telemetry.progress.current_step
                    ? STEP_RU[telemetry.progress.current_step] ?? telemetry.progress.current_step
                    : 'Готов к запуску маршрута'}
                </div>
              </div>
              <div className="text-right font-mono-num">
                <div className="text-lg font-bold text-cyan-300">
                  {telemetry.progress.completed}/{telemetry.progress.total}
                </div>
                <div className="text-[10px] text-slate-500">станций</div>
              </div>
            </div>

            {/* 16 station pills */}
            <div className="grid grid-cols-4 sm:grid-cols-8 xl:grid-cols-4 gap-1.5">
              {stations.map((st, idx) => {
                const isCurrent = telemetry.progress.current_station_id === st.id;
                const isUnreachable =
                  telemetry.progress.unreachable_station_ids?.includes(st.id) ||
                  st.status === 'unreachable';
                const isDone =
                  telemetry.progress.completed_station_ids?.includes(st.id) ||
                  (!telemetry.progress.completed_station_ids &&
                    idx < telemetry.progress.completed);

                let cls = 'bg-[#0C1324] border-slate-800 text-slate-400';
                if (isCurrent) {
                  cls =
                    'bg-cyan-500/20 border-cyan-400 text-cyan-100 shadow-glowCyan animate-pulse';
                } else if (isUnreachable) {
                  cls = 'bg-orange-500/20 border-orange-400/50 text-orange-200';
                } else if (isDone) {
                  if (st.status === 'alarm') {
                    cls = 'bg-red-500/20 border-red-500/45 text-red-200';
                  } else if (st.status === 'warning') {
                    cls = 'bg-amber-500/20 border-amber-500/45 text-amber-200';
                  } else {
                    cls = 'bg-emerald-500/15 border-emerald-500/40 text-emerald-200';
                  }
                }

                return (
                  <div
                    key={st.id}
                    className={`px-2 py-1.5 rounded-lg border font-mono text-xs font-semibold flex items-center justify-between ${cls}`}
                    title={`${st.id} • ${st.zone_label}`}
                  >
                    <span>{st.id}</span>
                    {isDone && !isUnreachable && (
                      <CheckCircle2 className="w-3 h-3 shrink-0 opacity-85" />
                    )}
                    {isUnreachable && <XCircle className="w-3 h-3 shrink-0" />}
                  </div>
                );
              })}
            </div>
          </div>

          {/* Separated Operator Control Panel (TZ §10 & §12) */}
          <div className="scada-card rounded-2xl p-4 space-y-3">
            <div className="text-xs font-bold uppercase tracking-wider text-slate-400">
              Управление миссией (разделённые команды)
            </div>

            <SimModeSeedControl compact showActiveSeed={false} />

            {/* Intervention banner when required */}
            {isIntervention && missionId && (
              <div className="rounded-xl bg-red-950/60 border border-red-500/50 p-3 space-y-2.5">
                <div className="flex items-start gap-2">
                  <ShieldAlert className="w-4 h-4 text-red-400 shrink-0 mt-0.5" />
                  <div className="text-xs text-red-200">
                    <strong>Требуется вмешательство оператора!</strong>{' '}
                    {telemetry.safety.estop_active
                      ? 'Сначала сбросьте защёлку E-STOP, затем выберите действие.'
                      : 'Выберите действие для безопасного продолжения миссии.'}
                  </div>
                </div>
                <div className="flex flex-wrap gap-2">
                  {telemetry.safety.estop_active && (
                    <button
                      type="button"
                      onClick={clearEstop}
                      className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-emerald-600 hover:bg-emerald-500 text-white text-xs font-bold"
                    >
                      <RotateCcw className="w-3.5 h-3.5" />
                      <span>Сбросить E-STOP</span>
                    </button>
                  )}
                  <button
                    type="button"
                    disabled={cmdBusy !== null || telemetry.safety.estop_active}
                    onClick={() =>
                      runMissionAction(
                        'resolve-retry',
                        () => api.resolveIntervention(missionId, 'retry'),
                        'Повторная попытка на точке'
                      )
                    }
                    className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-cyan-600 hover:bg-cyan-500 disabled:opacity-45 text-white text-xs font-semibold"
                  >
                    <Wrench className="w-3.5 h-3.5" />
                    <span>Разрешить (повтор)</span>
                  </button>
                  <button
                    type="button"
                    disabled={cmdBusy !== null || telemetry.safety.estop_active}
                    onClick={() =>
                      runMissionAction(
                        'resolve-skip',
                        () => api.resolveIntervention(missionId, 'skip_station'),
                        'Станция пропущена, маршрут продолжен'
                      )
                    }
                    className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-amber-600/85 hover:bg-amber-500 disabled:opacity-45 text-white text-xs font-semibold"
                  >
                    <SkipForward className="w-3.5 h-3.5" />
                    <span>Пропустить точку</span>
                  </button>
                  <button
                    type="button"
                    disabled={cmdBusy !== null || telemetry.safety.estop_active}
                    onClick={() =>
                      runMissionAction(
                        'resolve-resume',
                        () => api.resolveIntervention(missionId, 'resume'),
                        'Миссия возобновлена'
                      )
                    }
                    className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-emerald-600/85 hover:bg-emerald-500 disabled:opacity-45 text-white text-xs font-semibold"
                  >
                    <Play className="w-3.5 h-3.5" />
                    <span>Продолжить</span>
                  </button>
                </div>
              </div>
            )}

            {/* Primary lifecycle buttons */}
            <div className="grid grid-cols-2 sm:grid-cols-3 gap-2">
              <button
                type="button"
                disabled={cmdBusy !== null || (isActive && !isTerminalOrIdle)}
                onClick={handleStart}
                className="inline-flex items-center justify-center gap-1.5 px-3 py-2.5 rounded-xl bg-emerald-600 hover:bg-emerald-500 disabled:opacity-40 text-white text-xs font-bold transition-colors"
              >
                <Play className="w-3.5 h-3.5 fill-current" />
                <span>Старт</span>
              </button>

              <button
                type="button"
                disabled={cmdBusy !== null || !missionId || !isActive || isPaused}
                onClick={() =>
                  missionId &&
                  runMissionAction('pause', () => api.pauseMission(missionId), 'Миссия приостановлена')
                }
                className="inline-flex items-center justify-center gap-1.5 px-3 py-2.5 rounded-xl bg-slate-800 hover:bg-slate-700 disabled:opacity-40 text-slate-100 text-xs font-semibold border border-slate-700 transition-colors"
              >
                <Pause className="w-3.5 h-3.5" />
                <span>Пауза</span>
              </button>

              <button
                type="button"
                disabled={cmdBusy !== null || !missionId || !isPaused}
                onClick={() =>
                  missionId &&
                  runMissionAction('resume', () => api.resumeMission(missionId), 'Миссия продолжена')
                }
                className="inline-flex items-center justify-center gap-1.5 px-3 py-2.5 rounded-xl bg-cyan-600 hover:bg-cyan-500 disabled:opacity-40 text-white text-xs font-bold transition-colors"
              >
                <Play className="w-3.5 h-3.5" />
                <span>Продолжить</span>
              </button>

              <button
                type="button"
                disabled={cmdBusy !== null || !missionId || !isActive}
                onClick={() =>
                  missionId &&
                  runMissionAction(
                    'charge',
                    () => api.returnToCharge(missionId),
                    'Команда возврата на зарядку отправлена'
                  )
                }
                className="inline-flex items-center justify-center gap-1.5 px-3 py-2.5 rounded-xl bg-violet-600/20 hover:bg-violet-600/35 disabled:opacity-40 text-violet-200 text-xs font-semibold border border-violet-500/40 transition-colors"
              >
                <BatteryCharging className="w-3.5 h-3.5" />
                <span>На зарядку</span>
              </button>

              {/* Standard Cancel (distinct amber outline, NEVER mixed with E-STOP!) */}
              <button
                type="button"
                disabled={cmdBusy !== null || !missionId || !isActive}
                onClick={() =>
                  missionId &&
                  runMissionAction('cancel', () => api.cancelMission(missionId), 'Штатная отмена миссии')
                }
                className="sm:col-span-2 inline-flex items-center justify-center gap-1.5 px-3 py-2.5 rounded-xl bg-amber-500/10 hover:bg-amber-500/20 disabled:opacity-40 text-amber-300 text-xs font-semibold border border-amber-500/45 transition-colors"
              >
                <Square className="w-3.5 h-3.5" />
                <span>Штатная отмена маршрута</span>
              </button>
            </div>

            {/* Hardware-style SAFE STOP (E-STOP) clearly separated */}
            <div className="pt-2 border-t border-slate-800/80">
              {telemetry.safety.estop_active ? (
                <div className="flex gap-2">
                  <div className="flex-1 estop-switch-latched py-2.5 px-3 rounded-xl text-white text-xs font-extrabold flex items-center justify-center gap-2">
                    <OctagonAlert className="w-4 h-4" />
                    <span>E-STOP ЗАЩЁЛКНУТ</span>
                  </div>
                  <button
                    type="button"
                    onClick={clearEstop}
                    className="px-4 py-2.5 rounded-xl bg-emerald-600 hover:bg-emerald-500 text-white text-xs font-bold border border-emerald-400/40"
                  >
                    Сбросить E-STOP
                  </button>
                </div>
              ) : (
                <button
                  type="button"
                  onClick={triggerEstop}
                  className="w-full estop-switch py-2.5 px-4 rounded-xl text-white text-xs font-extrabold tracking-wide flex items-center justify-center gap-2 active:scale-[0.99] transition-all"
                >
                  <OctagonAlert className="w-4 h-4" />
                  <span>БЕЗОПАСНАЯ ОСТАНОВКА (E-STOP)</span>
                </button>
              )}
            </div>
          </div>

          {/* Manual Teleoperation Pad + Keyboard Capture */}
          <div className="scada-card rounded-2xl p-4 space-y-3">
            <div className="flex items-center justify-between gap-2">
              <div className="flex items-center gap-2">
                <Gamepad2 className="w-4 h-4 text-cyan-400" />
                <span className="text-xs font-bold text-slate-100">
                  Ручное управление (Teleop)
                </span>
              </div>

              <button
                type="button"
                onClick={() => setTeleopKeyboardEnabled((v) => !v)}
                className={`px-2.5 py-1 rounded-lg border text-[11px] font-semibold transition-colors ${
                  teleopKeyboardEnabled
                    ? 'bg-cyan-500/20 border-cyan-400/50 text-cyan-200'
                    : 'bg-slate-900 border-slate-700 text-slate-400 hover:text-slate-200'
                }`}
              >
                Клавиатура WASD: {teleopKeyboardEnabled ? 'ВКЛ' : 'ВЫКЛ'}
              </button>
            </div>

            <div className="grid grid-cols-12 gap-3 items-center">
              {/* Directional pad */}
              <div className="col-span-7 grid grid-cols-3 gap-1.5">
                <button
                  type="button"
                  onClick={() => void sendTeleop(0, 0, 0.55, 'rotL')}
                  className={`py-2.5 rounded-xl border text-xs font-semibold flex flex-col items-center justify-center transition-all ${
                    activeTeleopKey === 'rotL'
                      ? 'bg-cyan-500 text-slate-950 border-cyan-300'
                      : 'bg-[#0C1324] hover:bg-slate-800 border-slate-700/80 text-slate-200'
                  }`}
                  title="Поворот влево (Q)"
                >
                  <RotateCcw className="w-4 h-4" />
                  <span className="text-[9px] text-slate-400 font-mono mt-0.5">Q</span>
                </button>
                <button
                  type="button"
                  onClick={() => void sendTeleop(0.45, 0, 0, 'fwd')}
                  className={`py-2.5 rounded-xl border text-xs font-semibold flex flex-col items-center justify-center transition-all ${
                    activeTeleopKey === 'fwd'
                      ? 'bg-cyan-500 text-slate-950 border-cyan-300'
                      : 'bg-[#0C1324] hover:bg-slate-800 border-slate-700/80 text-slate-200'
                  }`}
                  title="Вперёд (W / ↑)"
                >
                  <ArrowUp className="w-4 h-4" />
                  <span className="text-[9px] text-slate-400 font-mono mt-0.5">W</span>
                </button>
                <button
                  type="button"
                  onClick={() => void sendTeleop(0, 0, -0.55, 'rotR')}
                  className={`py-2.5 rounded-xl border text-xs font-semibold flex flex-col items-center justify-center transition-all ${
                    activeTeleopKey === 'rotR'
                      ? 'bg-cyan-500 text-slate-950 border-cyan-300'
                      : 'bg-[#0C1324] hover:bg-slate-800 border-slate-700/80 text-slate-200'
                  }`}
                  title="Поворот вправо (E)"
                >
                  <RotateCw className="w-4 h-4" />
                  <span className="text-[9px] text-slate-400 font-mono mt-0.5">E</span>
                </button>

                <button
                  type="button"
                  onClick={() => void sendTeleop(0, 0.3, 0, 'left')}
                  className={`py-2.5 rounded-xl border text-xs font-semibold flex flex-col items-center justify-center transition-all ${
                    activeTeleopKey === 'left'
                      ? 'bg-cyan-500 text-slate-950 border-cyan-300'
                      : 'bg-[#0C1324] hover:bg-slate-800 border-slate-700/80 text-slate-200'
                  }`}
                  title="Шаг влево (A / ←)"
                >
                  <ArrowLeft className="w-4 h-4" />
                  <span className="text-[9px] text-slate-400 font-mono mt-0.5">A</span>
                </button>
                <button
                  type="button"
                  onClick={() => void sendTeleop(0, 0, 0, 'stop')}
                  className="py-2.5 rounded-xl border border-amber-500/45 bg-amber-500/15 hover:bg-amber-500/25 text-amber-200 text-[11px] font-bold flex flex-col items-center justify-center"
                  title="Стоп (Пробел)"
                >
                  <span>СТОП</span>
                  <span className="text-[9px] text-amber-300/80 font-mono">SPACE</span>
                </button>
                <button
                  type="button"
                  onClick={() => void sendTeleop(0, -0.3, 0, 'right')}
                  className={`py-2.5 rounded-xl border text-xs font-semibold flex flex-col items-center justify-center transition-all ${
                    activeTeleopKey === 'right'
                      ? 'bg-cyan-500 text-slate-950 border-cyan-300'
                      : 'bg-[#0C1324] hover:bg-slate-800 border-slate-700/80 text-slate-200'
                  }`}
                  title="Шаг вправо (D / →)"
                >
                  <ArrowRight className="w-4 h-4" />
                  <span className="text-[9px] text-slate-400 font-mono mt-0.5">D</span>
                </button>

                <div />
                <button
                  type="button"
                  onClick={() => void sendTeleop(-0.35, 0, 0, 'back')}
                  className={`py-2.5 rounded-xl border text-xs font-semibold flex flex-col items-center justify-center transition-all ${
                    activeTeleopKey === 'back'
                      ? 'bg-cyan-500 text-slate-950 border-cyan-300'
                      : 'bg-[#0C1324] hover:bg-slate-800 border-slate-700/80 text-slate-200'
                  }`}
                  title="Назад (S / ↓)"
                >
                  <ArrowDown className="w-4 h-4" />
                  <span className="text-[9px] text-slate-400 font-mono mt-0.5">S</span>
                </button>
                <div />
              </div>

              {/* Live Velocity Gauges */}
              <div className="col-span-5 space-y-2.5">
                <div className="rounded-xl bg-[#0B1120] border border-slate-800 p-2.5">
                  <div className="flex justify-between text-[11px] text-slate-400">
                    <span>Линейная vx</span>
                    <span className="font-mono-num text-cyan-300 font-bold">
                      {telemetry.robot.vx.toFixed(2)} м/с
                    </span>
                  </div>
                  <div className="mt-1.5 h-1.5 rounded-full bg-slate-800 overflow-hidden">
                    <div
                      className="h-full bg-cyan-400 transition-all"
                      style={{ width: `${Math.min(100, Math.abs(telemetry.robot.vx) * 125)}%` }}
                    />
                  </div>
                </div>

                <div className="rounded-xl bg-[#0B1120] border border-slate-800 p-2.5">
                  <div className="flex justify-between text-[11px] text-slate-400">
                    <span>Угловая wz</span>
                    <span className="font-mono-num text-sky-300 font-bold">
                      {telemetry.robot.wz.toFixed(2)} рад/с
                    </span>
                  </div>
                  <div className="mt-1.5 h-1.5 rounded-full bg-slate-800 overflow-hidden">
                    <div
                      className="h-full bg-sky-400 transition-all"
                      style={{ width: `${Math.min(100, Math.abs(telemetry.robot.wz) * 90)}%` }}
                    />
                  </div>
                </div>

                <div className="text-[10px] text-slate-500 leading-snug">
                  Каждая команда телеоперации записывается в журнал аудита (actor).
                </div>
              </div>
            </div>
          </div>
        </div>
      </div>

      {/* Bottom Real-Time Event & Operator Action Stream */}
      <div className="scada-card rounded-2xl p-4">
        <div className="flex items-center justify-between mb-2.5">
          <h2 className="text-sm font-bold text-slate-100">
            Лента событий миссии и действий оператора (WS /ws/events)
          </h2>
          <span className="font-mono-num text-[11px] text-slate-400">
            Показано {recentEvents.length} последних событий
          </span>
        </div>

        <div className="max-h-56 overflow-y-auto divide-y divide-slate-800/75 font-sans">
          {recentEvents.length === 0 ? (
            <div className="py-6 text-center text-xs text-slate-500">
              Событий пока нет.
            </div>
          ) : (
            recentEvents.map((ev) => (
              <div
                key={ev.id}
                className="py-1.5 flex items-center justify-between gap-3 text-xs hover:bg-slate-800/30 px-1.5 rounded"
              >
                <div className="flex items-center gap-2 min-w-0">
                  <span className="font-mono-num text-[11px] text-slate-500 shrink-0 w-16">
                    {formatTimestamp(ev.created_at)}
                  </span>
                  <SeverityBadge severity={ev.severity} />
                  {ev.station_id && (
                    <span className="px-1.5 py-0.5 rounded bg-slate-800 font-mono text-[11px] text-cyan-300 shrink-0">
                      {ev.station_id}
                    </span>
                  )}
                  <span className="text-slate-200 truncate">{ev.message}</span>
                </div>
                <div className="flex items-center gap-2 shrink-0 text-[11px] font-mono text-slate-500">
                  <span className="hidden lg:inline">{ev.code}</span>
                  <span className="px-1.5 py-0.5 rounded bg-slate-900 border border-slate-800 text-slate-400">
                    {ev.actor}
                  </span>
                </div>
              </div>
            ))
          )}
        </div>
      </div>
    </div>
  );
};
