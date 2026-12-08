import React, { useMemo, useState } from 'react';
import {
  Activity,
  AlertOctagon,
  AlertTriangle,
  ArrowRight,
  BatteryCharging,
  Box,
  CheckCircle2,
  Compass,
  HelpCircle,
  Loader2,
  Play,
  Radio,
  Sparkles,
  Wifi,
  WifiOff,
} from 'lucide-react';
import { CameraFeed } from '../components/CameraFeed';
import { FactoryMapCanvas } from '../components/FactoryMapCanvas';
import { SimModeSeedControl, formatSimModeRu } from '../components/SimModeSeedControl';
import { MissionStateBadge, SeverityBadge } from '../components/StatusBadges';
import { STEP_RU, formatTimestamp } from '../constants/factory';
import { useApp } from '../context/AppContext';

export const OverviewView: React.FC = () => {
  const {
    telemetry,
    systemStatus,
    stations,
    mapData,
    events,
    missions,
    setActiveView,
    openStationOnMap,
    startQuickInspection,
    setDemoDrawerOpen,
    activeMissionSeed,
    activeMissionSimMode,
  } = useApp();

  const [starting, setStarting] = useState(false);

  const stats = useMemo(() => {
    let total = 0;
    let normal = 0;
    let warning = 0;
    let alarm = 0;
    let unreadable = 0;
    for (const st of stations) {
      const req = st.instruments.filter((i) => i.required !== false);
      const list = req.length > 0 ? req : st.instruments;
      for (const inst of list) {
        total += 1;
        if (inst.latest_threshold_status === 'normal') normal += 1;
        else if (inst.latest_threshold_status === 'warning') warning += 1;
        else if (inst.latest_threshold_status === 'alarm') alarm += 1;
        else if (inst.latest_threshold_status === 'unreadable') unreadable += 1;
      }
    }
    const denom = Math.max(total, 64);
    return { total: denom, normal, warning, alarm, unreadable };
  }, [stations]);

  const isRunning = [
    'preparing',
    'running',
    'paused',
    'waiting_for_clear_path',
    'intervention_required',
    'returning_to_charge',
    'charging',
    'resuming_unfinished',
  ].includes(telemetry.mission_state);

  const handlePrimaryCta = async () => {
    if (isRunning) {
      setActiveView('mission');
      return;
    }
    setStarting(true);
    try {
      await startQuickInspection();
    } finally {
      setStarting(false);
    }
  };

  const progressPct =
    telemetry.progress.total > 0
      ? Math.round((telemetry.progress.completed / telemetry.progress.total) * 100)
      : 0;

  const latestMission = missions[0];
  const recentAlerts = events.slice(0, 8);
  const isaacConnected = systemStatus.isaac_sim.connected;
  const isaacLaunching = !isaacConnected && Boolean(systemStatus.isaac_sim.launching);
  const nav2Running = systemStatus.ros2_nav2.nav2_running;
  const isIsaacMode = systemStatus.active_mode === 'isaac';

  return (
    <div className="space-y-4">
      {/* Hero Robot & Mission Status Card */}
      <div className="scada-card rounded-2xl p-5 relative overflow-hidden">
        <div className="pointer-events-none absolute -right-24 -top-24 w-72 h-72 rounded-full bg-cyan-500/10 blur-3xl" />

        <div className="relative flex flex-col lg:flex-row lg:items-center justify-between gap-5">
          {/* Left hero info */}
          <div className="space-y-3 min-w-0 flex-1">
            <div className="flex items-center flex-wrap gap-2.5">
              <MissionStateBadge
                state={telemetry.mission_state}
                labelOverride={telemetry.mission_state_ru}
                size="lg"
              />
              {isIsaacMode ? (
                <span
                  className={`inline-flex items-center gap-1.5 px-2.5 py-1 rounded-full border text-xs font-semibold ${
                    isaacConnected
                      ? 'bg-emerald-500/15 border-emerald-400/45 text-emerald-200'
                      : isaacLaunching
                        ? 'bg-cyan-500/15 border-cyan-400/45 text-cyan-200'
                        : 'bg-slate-800/90 border-amber-400/40 text-amber-200'
                  }`}
                >
                  {isaacLaunching ? (
                    <Loader2 className="w-3.5 h-3.5 animate-spin text-cyan-300" />
                  ) : (
                    <Box className="w-3.5 h-3.5" />
                  )}
                  <span>
                    {isaacConnected
                      ? nav2Running
                        ? 'Isaac Sim 3D • ROS 2 Nav2 + PTZ'
                        : 'Isaac Sim 3D • Прямая походка robot_lab + PTZ'
                      : isaacLaunching
                        ? 'Запускается Isaac Sim 3D…'
                        : `Isaac Sim 6.1 • Порт ${systemStatus.isaac_sim.port} офлайн`}
                  </span>
                </span>
              ) : isaacLaunching ? (
                <span className="inline-flex items-center gap-1.5 px-2.5 py-1 rounded-full bg-cyan-500/15 border border-cyan-400/45 text-xs font-semibold text-cyan-200">
                  <Loader2 className="w-3.5 h-3.5 animate-spin text-cyan-300" />
                  <span>Запускается Isaac Sim 3D…</span>
                </span>
              ) : (
                <span className="inline-flex items-center gap-1.5 px-2.5 py-1 rounded-full bg-amber-500/15 border border-amber-400/40 text-xs font-semibold text-amber-200">
                  <Box className="w-3.5 h-3.5" />
                  <span>
                    {systemStatus.active_mode === 'mock'
                      ? 'Автономный стенд (без 3D)'
                      : 'Unitree Go2 EDU (Sim-to-Real)'}
                  </span>
                </span>
              )}
              {telemetry.mission_id && (
                <span className="px-2.5 py-1 rounded-full bg-slate-800/90 border border-slate-700/80 text-xs font-mono-num text-slate-300">
                  Миссия #{telemetry.mission_id}
                </span>
              )}
              {activeMissionSeed !== null && (
                <span className="px-2.5 py-1 rounded-full bg-slate-900/90 border border-cyan-500/30 text-xs font-mono-num text-cyan-200">
                  Seed: {activeMissionSeed}
                </span>
              )}
              {activeMissionSimMode && (
                <span className="px-2.5 py-1 rounded-full bg-slate-800/80 border border-slate-700/80 text-xs text-slate-300">
                  {formatSimModeRu(activeMissionSimMode)}
                </span>
              )}
              {telemetry.progress.current_station_id && (
                <span className="px-2.5 py-1 rounded-full bg-cyan-500/15 border border-cyan-500/30 text-xs font-mono text-cyan-200">
                  Текущая точка: {telemetry.progress.current_station_id}
                </span>
              )}
            </div>

            <div>
              <h1 className="text-xl font-bold text-white tracking-tight">
                Автономный инспекционный комплекс Unitree Go2 EDU • ЦЕХ-2
              </h1>
              <p className="text-xs text-slate-400 mt-1">
                {telemetry.progress.current_step
                  ? `Текущий этап: ${STEP_RU[telemetry.progress.current_step] ?? telemetry.progress.current_step}`
                  : latestMission
                    ? `Последняя миссия: ${latestMission.name} (${latestMission.completed_stations}/${latestMission.total_stations ?? 16} станций)`
                    : 'Готов к запуску автономного обхода 16 станций (64 обязательных прибора КИП).'}
              </p>
            </div>

            {/* Progress bar + quick status strip */}
            <div className="grid grid-cols-1 sm:grid-cols-3 gap-3 pt-1">
              {/* Battery / Dock */}
              <div className="rounded-xl bg-[#0B1221] border border-slate-800/90 px-3.5 py-2.5">
                <div className="flex items-center justify-between text-[11px] text-slate-400 mb-1">
                  <span className="flex items-center gap-1.5">
                    <BatteryCharging className="w-3.5 h-3.5 text-emerald-400" />
                    Энергия / Док
                  </span>
                  <span className="font-mono-num text-slate-200 font-semibold">
                    {telemetry.battery.pct.toFixed(0)}%
                  </span>
                </div>
                <div className="h-1.5 rounded-full bg-slate-800 overflow-hidden">
                  <div
                    className={`h-full rounded-full transition-all duration-500 ${
                      telemetry.battery.pct <= 20
                        ? 'bg-red-500'
                        : telemetry.battery.pct <= 35
                          ? 'bg-amber-400'
                          : 'bg-emerald-400'
                    }`}
                    style={{ width: `${Math.min(100, Math.max(0, telemetry.battery.pct))}%` }}
                  />
                </div>
                <div className="text-[10px] text-slate-400 mt-1.5 flex justify-between font-mono-num">
                  <span>
                    {telemetry.battery.charging
                      ? 'Заряжается'
                      : telemetry.battery.docked
                        ? 'На док-станции'
                        : 'На маршруте'}
                  </span>
                  <span>
                    {telemetry.battery.voltage_v.toFixed(1)} В • ~{telemetry.battery.remaining_min} мин
                  </span>
                </div>
              </div>

              {/* Connection & Localization */}
              <div className="rounded-xl bg-[#0B1221] border border-slate-800/90 px-3.5 py-2.5">
                <div className="flex items-center justify-between text-[11px] text-slate-400 mb-1.5">
                  <span className="flex items-center gap-1.5">
                    <Compass className="w-3.5 h-3.5 text-cyan-400" />
                    Локализация и связь
                  </span>
                  {telemetry.comms.ui_link_up ? (
                    <Wifi className="w-3.5 h-3.5 text-emerald-400" />
                  ) : (
                    <WifiOff className="w-3.5 h-3.5 text-amber-400 animate-pulse" />
                  )}
                </div>
                <div className="flex items-center justify-between text-xs font-medium">
                  <span className={telemetry.robot.localization_ok ? 'text-emerald-300' : 'text-red-300'}>
                    {telemetry.robot.localization_ok ? 'Локализация стабильна' : 'Потеря локализации'}
                  </span>
                  <span className="font-mono-num text-[11px] text-slate-400">
                    σ={telemetry.robot.localization_cov.toFixed(2)}
                  </span>
                </div>
                <div className="text-[10px] text-slate-400 mt-1 flex justify-between font-mono-num gap-2">
                  <span className="truncate">
                    {isIsaacMode && isaacConnected
                      ? nav2Running
                        ? '3D Isaac: Nav2 + PTZ'
                        : '3D Isaac: robot_lab + PTZ'
                      : `Канал: ${telemetry.comms.ui_link_up ? 'Онлайн' : 'Буфер Outbox'}`}
                  </span>
                  <span className="shrink-0">SQLite WAL: {systemStatus.db_ok ? 'ОК' : 'Сбой'}</span>
                </div>
              </div>

              {/* Route progress */}
              <div className="rounded-xl bg-[#0B1221] border border-slate-800/90 px-3.5 py-2.5">
                <div className="flex items-center justify-between text-[11px] text-slate-400 mb-1">
                  <span className="flex items-center gap-1.5">
                    <Radio className="w-3.5 h-3.5 text-cyan-400" />
                    Прогресс обхода
                  </span>
                  <span className="font-mono-num text-cyan-300 font-semibold">
                    {telemetry.progress.completed} / {telemetry.progress.total}
                  </span>
                </div>
                <div className="h-1.5 rounded-full bg-slate-800 overflow-hidden">
                  <div
                    className="h-full rounded-full bg-gradient-to-r from-cyan-500 to-sky-400 transition-all duration-500"
                    style={{ width: `${progressPct}%` }}
                  />
                </div>
                <div className="text-[10px] text-slate-400 mt-1.5 flex justify-between font-mono-num">
                  <span>Завершено: {progressPct}%</span>
                  <span>16 станций • 4 зоны</span>
                </div>
              </div>
            </div>
            {/* Compact Realistic / Normal mode + Seed selector before start */}
            <SimModeSeedControl compact showActiveSeed={false} />
          </div>

          {/* Right primary CTA block */}
          <div className="flex flex-col sm:flex-row lg:flex-col gap-2.5 shrink-0 lg:w-60">
            <button
              type="button"
              disabled={starting}
              onClick={handlePrimaryCta}
              className="w-full inline-flex items-center justify-center gap-2 px-4 py-3 rounded-xl bg-gradient-to-r from-cyan-500 to-sky-500 hover:from-cyan-400 hover:to-sky-400 text-slate-950 font-bold text-sm shadow-glowCyan transition-all active:scale-[0.99]"
            >
              {starting ? (
                <Loader2 className="w-4 h-4 animate-spin" />
              ) : isRunning ? (
                <Activity className="w-4 h-4" />
              ) : (
                <Play className="w-4 h-4 fill-current" />
              )}
              <span>{isRunning ? 'Открыть активную миссию' : 'Запустить инспекцию'}</span>
            </button>

            <button
              type="button"
              onClick={() => setDemoDrawerOpen(true)}
              className="w-full inline-flex items-center justify-center gap-2 px-4 py-2.5 rounded-xl bg-slate-800/85 hover:bg-slate-700/85 text-slate-100 text-xs font-semibold border border-slate-700/90 transition-colors"
            >
              <Sparkles className="w-3.5 h-3.5 text-cyan-400" />
              <span>Выбрать демо-сценарий</span>
            </button>
          </div>
        </div>
      </div>

      {/* 4 KPI Stat Cards for 64 instruments */}
      <div className="grid grid-cols-2 xl:grid-cols-4 gap-3.5">
        {[
          {
            key: 'normal',
            label: 'Норма',
            count: stats.normal,
            accent: 'text-emerald-400',
            bar: 'bg-emerald-500',
            ring: 'border-emerald-500/25 hover:border-emerald-400/45',
            iconBg: 'bg-emerald-500/15 text-emerald-300',
            icon: CheckCircle2,
            desc: 'В допустимых пределах',
          },
          {
            key: 'warning',
            label: 'Предупреждение',
            count: stats.warning,
            accent: 'text-amber-400',
            bar: 'bg-amber-500',
            ring: 'border-amber-500/25 hover:border-amber-400/45',
            iconBg: 'bg-amber-500/15 text-amber-300',
            icon: AlertTriangle,
            desc: 'Выход в жёлтую зону',
          },
          {
            key: 'alarm',
            label: 'Авария',
            count: stats.alarm,
            accent: 'text-red-400',
            bar: 'bg-red-500',
            ring: 'border-red-500/30 hover:border-red-400/55',
            iconBg: 'bg-red-500/15 text-red-300',
            icon: AlertOctagon,
            desc: 'Критическое отклонение',
          },
          {
            key: 'unreadable',
            label: 'Не прочитано',
            count: stats.unreadable,
            accent: 'text-slate-300',
            bar: 'bg-slate-400',
            ring: 'border-slate-700/80 hover:border-slate-500/70',
            iconBg: 'bg-slate-700/50 text-slate-300',
            icon: HelpCircle,
            desc: 'Честный отказ Quality Gate',
          },
        ].map((card) => {
          const Icon = card.icon;
          const pct = Math.round((card.count / stats.total) * 100);
          return (
            <button
              key={card.key}
              type="button"
              onClick={() => setActiveView('results')}
              className={`scada-card rounded-xl p-4 text-left border transition-all ${card.ring}`}
            >
              <div className="flex items-start justify-between gap-2">
                <div>
                  <div className="text-xs font-medium text-slate-400">{card.label}</div>
                  <div className="flex items-baseline gap-2 mt-1">
                    <span className={`text-2xl font-bold font-mono-num ${card.accent}`}>
                      {card.count}
                    </span>
                    <span className="text-xs font-mono-num text-slate-500">
                      / {stats.total} ({pct}%)
                    </span>
                  </div>
                </div>
                <div className={`w-9 h-9 rounded-lg flex items-center justify-center ${card.iconBg}`}>
                  <Icon className="w-[18px] h-[18px]" />
                </div>
              </div>

              <div className="mt-3 h-1.5 rounded-full bg-slate-800/90 overflow-hidden">
                <div
                  className={`h-full rounded-full transition-all duration-500 ${card.bar}`}
                  style={{ width: `${Math.max(pct, card.count > 0 ? 4 : 0)}%` }}
                />
              </div>
              <div className="mt-2 flex items-center justify-between text-[11px] text-slate-500">
                <span>{card.desc}</span>
                <ArrowRight className="w-3 h-3 text-slate-600" />
              </div>
            </button>
          );
        })}
      </div>

      {/* Mini-Map + Live Camera side-by-side */}
      <div className="grid grid-cols-1 xl:grid-cols-12 gap-4">
        <div className="xl:col-span-7 scada-card rounded-2xl p-4 flex flex-col">
          <div className="flex items-center justify-between mb-3">
            <div>
              <h2 className="text-sm font-bold text-slate-100">
                Интерактивная карта цеха (34×22 м)
              </h2>
              <p className="text-[11px] text-slate-400">
                16 инспекционных станций, позиция Go2, LiDAR и маршруты обхода
              </p>
            </div>
            <button
              type="button"
              onClick={() => setActiveView('map')}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded-lg bg-slate-800/80 hover:bg-slate-700 text-xs font-medium text-cyan-300 border border-slate-700"
            >
              <span>Полная карта</span>
              <ArrowRight className="w-3.5 h-3.5" />
            </button>
          </div>
          <div className="h-[300px] lg:h-[320px]">
            <FactoryMapCanvas
              mapData={mapData}
              stations={stations}
              telemetry={telemetry}
              compact
              interactive={false}
              onSelectStation={(stId) => openStationOnMap(stId)}
            />
          </div>
        </div>

        <div className="xl:col-span-5 scada-card rounded-2xl p-4 flex flex-col">
          <div className="flex items-center justify-between mb-3">
            <div>
              <h2 className="text-sm font-bold text-slate-100">
                Видеопоток и CV-анализ
              </h2>
              <p className="text-[11px] text-slate-400">
                Детекция AprilTag 36h11, стрелки WIKA и 7-сегментных экранов
              </p>
            </div>
            <button
              type="button"
              onClick={() => setActiveView('mission')}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded-lg bg-slate-800/80 hover:bg-slate-700 text-xs font-medium text-cyan-300 border border-slate-700"
            >
              <span>Пульт миссии</span>
              <ArrowRight className="w-3.5 h-3.5" />
            </button>
          </div>
          <CameraFeed compact className="flex-1" />
        </div>
      </div>

      {/* Latest Alerts & Events Feed */}
      <div className="scada-card rounded-2xl p-4">
        <div className="flex items-center justify-between mb-3">
          <div>
            <h2 className="text-sm font-bold text-slate-100">
              Последние события и тревоги системы
            </h2>
            <p className="text-[11px] text-slate-400">
              Журнал реального времени (навигация, CV, пороги, связь, действия оператора)
            </p>
          </div>
          <span className="text-[11px] font-mono-num text-slate-400">
            Всего записей: {events.length}
          </span>
        </div>

        {recentAlerts.length === 0 ? (
          <div className="py-6 text-center text-xs text-slate-500">
            События появятся после подключения к серверу или запуска инспекции.
          </div>
        ) : (
          <div className="divide-y divide-slate-800/80">
            {recentAlerts.map((ev) => (
              <div
                key={ev.id}
                className="py-2 flex items-center justify-between gap-3 text-xs"
              >
                <div className="flex items-center gap-2.5 min-w-0">
                  <span className="font-mono-num text-[11px] text-slate-500 shrink-0 w-16">
                    {formatTimestamp(ev.created_at)}
                  </span>
                  <SeverityBadge severity={ev.severity} />
                  {ev.station_id && (
                    <button
                      type="button"
                      onClick={() => openStationOnMap(ev.station_id!)}
                      className="px-1.5 py-0.5 rounded bg-slate-800 hover:bg-slate-700 font-mono text-[11px] text-cyan-300 shrink-0"
                    >
                      {ev.station_id}
                    </button>
                  )}
                  <span className="text-slate-200 truncate">{ev.message}</span>
                </div>
                <div className="flex items-center gap-2 shrink-0 text-[11px] text-slate-500 font-mono">
                  <span className="hidden md:inline">{ev.code}</span>
                  <span className="px-1.5 py-0.5 rounded bg-slate-900 border border-slate-800 text-slate-400">
                    {ev.actor}
                  </span>
                </div>
              </div>
            ))}
          </div>
        )}
      </div>
    </div>
  );
};
