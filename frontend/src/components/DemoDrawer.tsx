import React, { useEffect, useMemo, useState } from 'react';
import {
  BatteryWarning,
  Box,
  Compass,
  DatabaseZap,
  EyeOff,
  Flame,
  Loader2,
  OctagonAlert,
  Play,
  RotateCcw,
  ShieldAlert,
  Sparkles,
  Sun,
  UserRoundX,
  WifiOff,
  X,
  CheckCircle2,
  Ban,
} from 'lucide-react';
import { api } from '../api/client';
import { SimModeSeedControl } from './SimModeSeedControl';
import { useApp } from '../context/AppContext';
import type { DemoScenario, IsaacSyncResponse, IsaacWorkerResponse } from '../types/api';

function getScenarioStyle(id: string): {
  icon: React.ComponentType<{ className?: string }>;
  accent: string;
  targetView: 'mission' | 'map';
} {
  switch (id) {
    case 'full_normal':
      return { icon: CheckCircle2, accent: 'text-emerald-300 bg-emerald-500/15 border-emerald-500/30', targetView: 'mission' };
    case 'gas_leak_overheat':
      return { icon: Flame, accent: 'text-red-300 bg-red-500/15 border-red-500/35', targetView: 'mission' };
    case 'glare_challenging':
      return { icon: Sun, accent: 'text-amber-300 bg-amber-500/15 border-amber-500/35', targetView: 'mission' };
    case 'occluded_instrument':
      return { icon: EyeOff, accent: 'text-slate-200 bg-slate-500/20 border-slate-500/35', targetView: 'mission' };
    case 'human_obstacle':
      return { icon: UserRoundX, accent: 'text-red-300 bg-red-500/15 border-red-500/35', targetView: 'map' };
    case 'unreachable_station':
      return { icon: Ban, accent: 'text-amber-300 bg-amber-500/15 border-amber-500/35', targetView: 'map' };
    case 'localization_lost':
      return { icon: Compass, accent: 'text-orange-300 bg-orange-500/15 border-orange-500/35', targetView: 'mission' };
    case 'low_battery_charge':
      return { icon: BatteryWarning, accent: 'text-violet-300 bg-violet-500/15 border-violet-500/35', targetView: 'map' };
    case 'comms_drop':
      return { icon: WifiOff, accent: 'text-amber-300 bg-amber-500/15 border-amber-500/35', targetView: 'mission' };
    case 'db_write_error':
      return { icon: DatabaseZap, accent: 'text-orange-300 bg-orange-500/15 border-orange-500/35', targetView: 'mission' };
    case 'estop':
      return { icon: OctagonAlert, accent: 'text-red-300 bg-red-500/20 border-red-500/45', targetView: 'mission' };
    default:
      return { icon: ShieldAlert, accent: 'text-cyan-300 bg-cyan-500/15 border-cyan-500/30', targetView: 'mission' };
  }
}

const DEMO_CATEGORY_RU: Record<string, string> = {
  nominal: 'Штатный обход',
  threshold: 'Пороги и аварии',
  cv_quality: 'Качество CV (Quality Gate)',
  navigation: 'Навигация и препятствия',
  battery: 'Энергоменеджмент и зарядка',
  resilience: 'Отказоустойчивость (связь и БД)',
  safety: 'Аварийная безопасность',
};

const DEMO_CATEGORY_ORDER: string[] = [
  'Штатный обход',
  'Пороги и аварии',
  'Качество CV (Quality Gate)',
  'Навигация и препятствия',
  'Энергоменеджмент и зарядка',
  'Отказоустойчивость (связь и БД)',
  'Аварийная безопасность',
];

function translateDemoCategory(rawCategory?: string): string {
  if (!rawCategory) return 'Сценарии демонстрации';
  const key = rawCategory.trim().toLowerCase();
  return DEMO_CATEGORY_RU[key] ?? rawCategory;
}

export const DemoDrawer: React.FC = () => {
  const {
    demoDrawerOpen,
    setDemoDrawerOpen,
    demoScenarios,
    systemStatus,
    simMode,
    parsedSeed,
    setActiveView,
    pushToast,
    refreshStatus,
    refreshMissions,
    refreshStations,
    startQuickInspection,
  } = useApp();

  const [runningId, setRunningId] = useState<string | null>(null);
  const [resetting, setResetting] = useState(false);
  const [launchingCustom, setLaunchingCustom] = useState(false);
  const [syncingSensors, setSyncingSensors] = useState(false);
  const [togglingWorker, setTogglingWorker] = useState(false);
  const [lastSyncFeedback, setLastSyncFeedback] = useState<IsaacSyncResponse | null>(null);
  const [lastWorkerFeedback, setLastWorkerFeedback] = useState<IsaacWorkerResponse | null>(null);

  useEffect(() => {
    if (!demoDrawerOpen) return;
    void api
      .probeIsaacSim()
      .catch(() => undefined)
      .finally(() => {
        void refreshStatus();
      });
  }, [demoDrawerOpen, refreshStatus]);

  const grouped = useMemo(() => {
    const map = new Map<string, DemoScenario[]>();
    for (const sc of demoScenarios) {
      const cat = translateDemoCategory(sc.category);
      const arr = map.get(cat) ?? [];
      arr.push(sc);
      map.set(cat, arr);
    }
    return Array.from(map.entries()).sort(([a], [b]) => {
      const ia = DEMO_CATEGORY_ORDER.indexOf(a);
      const ib = DEMO_CATEGORY_ORDER.indexOf(b);
      if (ia !== -1 && ib !== -1) return ia - ib;
      if (ia !== -1) return -1;
      if (ib !== -1) return 1;
      return a.localeCompare(b, 'ru');
    });
  }, [demoScenarios]);

  if (!demoDrawerOpen) return null;

  const workerState = systemStatus.isaac_sim.worker;
  const workerRunning = lastWorkerFeedback?.running ?? workerState?.running ?? false;
  const isaacLive =
    systemStatus.isaac_sim.connected ||
    lastSyncFeedback?.isaac_synced ||
    lastWorkerFeedback?.isaac_synced ||
    false;
  const displayedSync = lastSyncFeedback ?? systemStatus.isaac_sim.last_sync ?? null;

  const handleLaunchCustomPatrol = async () => {
    setLaunchingCustom(true);
    try {
      await startQuickInspection();
      setDemoDrawerOpen(false);
    } finally {
      setLaunchingCustom(false);
    }
  };

  const handleSyncSensors = async () => {
    setSyncingSensors(true);
    try {
      const res = await api.syncIsaacInstruments({
        sim_mode: simMode,
        seed: parsedSeed,
      });
      setLastSyncFeedback(res);
      pushToast({
        type: res.isaac_synced ? 'success' : 'info',
        title: res.isaac_synced
          ? `3D-датчики Isaac Sim обновлены (Seed ${res.seed})`
          : `Показания обновлены в Mock-стенде (Seed ${res.seed})`,
        detail: `Приборов: ${res.updated_count} • Аномалий: ${res.anomalies.length}`,
      });
      void refreshStatus();
      void refreshStations();
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка обновления показаний датчиков',
        detail: err instanceof Error ? err.message : 'Нет ответа от сервера',
      });
    } finally {
      setSyncingSensors(false);
    }
  };

  const handleToggleWorker = async () => {
    setTogglingWorker(true);
    const nextAction: 'start' | 'stop' = workerRunning ? 'stop' : 'start';
    try {
      const res = await api.controlIsaacWorker({
        action: nextAction,
        loop: true,
        hold_s: 10.5,
        park: true,
      });
      setLastWorkerFeedback(res);
      pushToast({
        type: res.running ? 'success' : 'info',
        title: res.running
          ? res.isaac_synced
            ? 'Рабочий запущен в 3D-сцене Isaac Sim'
            : 'Патруль рабочего активирован (Mock-стенд)'
          : res.isaac_synced
            ? 'Рабочий остановлен и припаркован в 3D'
            : 'Патруль рабочего остановлен (Mock-стенд)',
        detail: res.detail,
      });
      void refreshStatus();
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка управления рабочим в 3D',
        detail: err instanceof Error ? err.message : 'Нет ответа от сервера',
      });
    } finally {
      setTogglingWorker(false);
    }
  };

  const handleTrigger = async (sc: DemoScenario) => {
    setRunningId(sc.id);
    try {
      const params = parsedSeed !== null ? { seed: parsedSeed } : undefined;
      await api.triggerDemoScenario(sc.id, params);
      const style = getScenarioStyle(sc.id);
      pushToast({
        type: 'success',
        title: `Сценарий запущен: ${sc.title}`,
        detail: sc.expected_behavior,
      });
      setDemoDrawerOpen(false);
      setActiveView(style.targetView);
      void refreshStatus();
      void refreshMissions();
    } catch (err) {
      pushToast({
        type: 'error',
        title: `Не удалось запустить «${sc.title}»`,
        detail: err instanceof Error ? err.message : 'Ошибка сервера',
      });
    } finally {
      setRunningId(null);
    }
  };

  const handleReset = async () => {
    setResetting(true);
    try {
      await api.resetDemoFaults();
      setLastWorkerFeedback(null);
      pushToast({
        type: 'info',
        title: 'Все активные неисправности сброшены',
        detail: 'Система возвращена в штатный режим работы.',
      });
      void refreshStatus();
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка сброса неисправностей',
        detail: err instanceof Error ? err.message : 'Сервер не отвечает',
      });
    } finally {
      setResetting(false);
    }
  };

  return (
    <div className="fixed inset-0 z-50 flex justify-end">
      <div
        className="absolute inset-0 bg-black/65 backdrop-blur-sm"
        onClick={() => setDemoDrawerOpen(false)}
      />

      <div className="relative w-full max-w-[520px] h-full bg-[#0C1324] border-l border-slate-700/80 shadow-2xl flex flex-col">
        {/* Header */}
        <div className="px-5 py-4 border-b border-slate-800 flex items-start justify-between gap-3 bg-gradient-to-r from-cyan-500/10 via-transparent to-transparent">
          <div>
            <div className="flex items-center gap-2">
              <Sparkles className="w-5 h-5 text-cyan-400" />
              <h2 className="text-base font-bold text-white">
                Демонстрация в 1 клик
              </h2>
            </div>
            <p className="text-xs text-slate-400 mt-1">
              Живой цех, управление 3D-сценой Isaac Sim и все 10 нештатных сценариев ТЗ §12 без CLI.
            </p>
          </div>
          <button
            type="button"
            onClick={() => setDemoDrawerOpen(false)}
            className="p-1.5 rounded-lg text-slate-400 hover:text-white hover:bg-slate-800 transition-colors"
            aria-label="Закрыть панель сценариев"
          >
            <X className="w-5 h-5" />
          </button>
        </div>

        {/* Reset bar */}
        <div className="px-5 py-2.5 bg-slate-900/70 border-b border-slate-800/90 flex items-center justify-between gap-2">
          <span className="text-xs text-slate-400">
            Доступно сценариев: <strong className="text-slate-200 font-mono-num">{demoScenarios.length}</strong>
          </span>
          <button
            type="button"
            disabled={resetting}
            onClick={handleReset}
            className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 text-slate-200 text-xs font-medium border border-slate-700 transition-colors"
          >
            {resetting ? (
              <Loader2 className="w-3.5 h-3.5 animate-spin text-cyan-400" />
            ) : (
              <RotateCcw className="w-3.5 h-3.5 text-cyan-300" />
            )}
            <span>Сбросить неисправности</span>
          </button>
        </div>

        {/* Scrollable body */}
        <div className="flex-1 overflow-y-auto px-5 py-4 space-y-5">
          {/* Mode + Seed selector before start */}
          <SimModeSeedControl
            compact
            onLaunch={handleLaunchCustomPatrol}
            launchBusy={launchingCustom}
          />

          {/* Live 3D Isaac Sim Scene Controls */}
          <section className="rounded-xl bg-gradient-to-b from-[#101B33] to-[#0D1629] border border-cyan-500/35 p-3.5 space-y-3">
            <div className="flex items-center justify-between gap-2 flex-wrap">
              <div className="flex items-center gap-2">
                <Box className="w-4 h-4 text-cyan-400 shrink-0" />
                <h3 className="text-xs font-bold uppercase tracking-wider text-cyan-200">
                  Управление 3D-сценой Isaac Sim
                </h3>
              </div>

              <span
                className={`inline-flex items-center gap-1.5 px-2 py-0.5 rounded-full border text-[11px] font-semibold ${
                  isaacLive
                    ? 'bg-emerald-500/15 border-emerald-400/45 text-emerald-200'
                    : 'bg-slate-800/90 border-slate-700 text-slate-300'
                }`}
              >
                <span
                  className={`w-1.5 h-1.5 rounded-full ${
                    isaacLive ? 'bg-emerald-400 animate-pulse' : 'bg-amber-400'
                  }`}
                />
                <span>
                  {isaacLive
                    ? `Isaac Sim ${systemStatus.isaac_sim.port} • Онлайн`
                    : systemStatus.isaac_sim.launching
                      ? 'Запускается Isaac Sim 3D…'
                      : `Mock-стенд (${systemStatus.isaac_sim.port} офлайн)`}
                </span>
              </span>
            </div>

            <div className="grid grid-cols-1 gap-2">
              <button
                type="button"
                disabled={syncingSensors}
                onClick={handleSyncSensors}
                className="w-full inline-flex items-center justify-center gap-2 px-3 py-2.5 rounded-xl bg-cyan-600/20 hover:bg-cyan-600/30 disabled:opacity-50 text-cyan-100 text-xs font-semibold border border-cyan-400/45 transition-all"
              >
                {syncingSensors && <Loader2 className="w-4 h-4 animate-spin text-cyan-300" />}
                <span>🎲 Обновить показания датчиков (рандом + аномалии)</span>
              </button>

              <button
                type="button"
                disabled={togglingWorker}
                onClick={handleToggleWorker}
                className={`w-full inline-flex items-center justify-between gap-2 px-3 py-2.5 rounded-xl disabled:opacity-50 text-xs font-semibold border transition-all ${
                  workerRunning
                    ? 'bg-amber-500/20 hover:bg-amber-500/30 border-amber-400/50 text-amber-100'
                    : 'bg-slate-800/85 hover:bg-slate-700/85 border-slate-700 text-slate-100'
                }`}
              >
                <span className="inline-flex items-center gap-2">
                  {togglingWorker && <Loader2 className="w-4 h-4 animate-spin text-cyan-300" />}
                  <span>
                    {workerRunning
                      ? '🚶 Остановить ходьбу рабочего в 3D'
                      : '🚶 Запустить ходьбу рабочего в 3D'}
                  </span>
                </span>

                <span
                  className={`px-2 py-0.5 rounded-md text-[10px] font-bold ${
                    workerRunning
                      ? 'bg-emerald-500/25 text-emerald-200 border border-emerald-400/35'
                      : 'bg-slate-900 text-slate-400 border border-slate-700'
                  }`}
                >
                  {workerRunning ? 'Идёт' : 'Стоп'}
                </span>
              </button>
            </div>

            {/* Live sync feedback summary */}
            {displayedSync && (
              <div className="rounded-lg bg-[#080F1E] border border-slate-800/90 px-3 py-2 space-y-1.5 text-[11px]">
                <div className="flex items-center justify-between gap-2 flex-wrap">
                  <span className="text-slate-300 font-medium">
                    Seed: <strong className="font-mono-num text-cyan-300">{displayedSync.seed}</strong>
                    {' · '}
                    Приборов: <strong className="font-mono-num text-slate-100">{displayedSync.updated_count}</strong>
                  </span>
                  <span
                    className={`px-1.5 py-0.5 rounded font-mono-num font-semibold ${
                      displayedSync.anomalies.length > 0
                        ? 'bg-red-500/15 text-red-200 border border-red-500/35'
                        : 'bg-emerald-500/15 text-emerald-200 border border-emerald-500/35'
                    }`}
                  >
                    Аномалий: {displayedSync.anomalies.length}
                  </span>
                </div>

                {displayedSync.anomalies.length > 0 && (
                  <div className="flex flex-wrap gap-1.5">
                    {displayedSync.anomalies.slice(0, 6).map((an) => (
                      <span
                        key={an.instrument_id}
                        className={`inline-flex items-center gap-1 px-1.5 py-0.5 rounded font-mono-num text-[10px] border ${
                          an.status === 'alarm'
                            ? 'bg-red-500/15 border-red-500/40 text-red-200'
                            : 'bg-amber-500/15 border-amber-500/40 text-amber-200'
                        }`}
                      >
                        <strong>{an.instrument_id}</strong>
                        <span>
                          {an.value} {an.unit}
                        </span>
                      </span>
                    ))}
                  </div>
                )}

                <div className="text-[10px] text-slate-400 leading-snug">
                  {displayedSync.detail}
                </div>
              </div>
            )}
          </section>

          {/* Scenario groups */}
          {grouped.map(([category, items]) => (
            <section key={category} className="space-y-2.5">
              <div className="flex items-center gap-2">
                <span className="text-[11px] font-bold uppercase tracking-wider text-cyan-400/90">
                  {category}
                </span>
                <span className="flex-1 h-px bg-slate-800" />
              </div>

              <div className="space-y-2">
                {items.map((sc) => {
                  const style = getScenarioStyle(sc.id);
                  const Icon = style.icon;
                  const busy = runningId === sc.id;
                  return (
                    <div
                      key={sc.id}
                      className="rounded-xl bg-[#111A2E] border border-slate-800/90 hover:border-cyan-500/40 p-3.5 transition-all"
                    >
                      <div className="flex items-start justify-between gap-3">
                        <div className="flex items-start gap-2.5 min-w-0">
                          <div
                            className={`w-8 h-8 rounded-lg border flex items-center justify-center shrink-0 mt-0.5 ${style.accent}`}
                          >
                            <Icon className="w-4 h-4" />
                          </div>
                          <div className="min-w-0">
                            <h3 className="text-sm font-semibold text-slate-100 leading-snug">
                              {sc.title}
                            </h3>
                            <p className="text-xs text-slate-400 mt-0.5">
                              {sc.subtitle}
                            </p>
                          </div>
                        </div>

                        <button
                          type="button"
                          disabled={runningId !== null}
                          onClick={() => handleTrigger(sc)}
                          className="shrink-0 inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-cyan-600 hover:bg-cyan-500 disabled:opacity-50 text-white text-xs font-semibold transition-colors"
                        >
                          {busy ? (
                            <Loader2 className="w-3.5 h-3.5 animate-spin" />
                          ) : (
                            <Play className="w-3.5 h-3.5 fill-current" />
                          )}
                          <span>Запустить</span>
                        </button>
                      </div>

                      {sc.expected_behavior && (
                        <div className="mt-2.5 pt-2 border-t border-slate-800/80 text-[11px] text-slate-300/90 leading-relaxed">
                          <span className="text-slate-500 font-medium">Ожидаемый эффект: </span>
                          {sc.expected_behavior}
                        </div>
                      )}
                    </div>
                  );
                })}
              </div>
            </section>
          ))}
        </div>
      </div>
    </div>
  );
};
