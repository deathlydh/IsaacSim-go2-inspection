import React, { useState } from 'react';
import {
  Activity,
  BatteryCharging,
  BatteryLow,
  BatteryMedium,
  BatteryFull,
  Box,
  Cpu,
  Eye,
  Loader2,
  OctagonAlert,
  Radio,
  RotateCcw,
  Server,
  Sparkles,
  Wifi,
  WifiOff,
  ChevronDown,
} from 'lucide-react';
import { api, getLastRos2Mode } from '../api/client';
import { ADAPTER_MODE_META } from '../constants/factory';
import { useApp } from '../context/AppContext';
import type { AdapterMode } from '../types/api';

export const TopBar: React.FC = () => {
  const {
    systemStatus,
    telemetry,
    wsTelemetryConnected,
    setDemoDrawerOpen,
    triggerEstop,
    clearEstop,
    refreshStatus,
    pushToast,
  } = useApp();

  const [probingIsaac, setProbingIsaac] = useState(false);
  const [launchingIsaac, setLaunchingIsaac] = useState(false);
  const [togglingRos, setTogglingRos] = useState(false);
  const [switchingMode, setSwitchingMode] = useState(false);
  const [modeMenuOpen, setModeMenuOpen] = useState(false);

  const batteryPct = Math.round(telemetry.battery.pct);
  const isCharging = telemetry.battery.charging;
  const estopActive = telemetry.safety.estop_active;
  const linkUp = systemStatus.ui_link_up && telemetry.comms.ui_link_up;
  const outboxCount = Math.max(systemStatus.outbox_pending, telemetry.comms.outbox_pending);
  const rosRunning = systemStatus.ros2_nav2.relay_running || systemStatus.ros2_nav2.nav2_running;
  const activeRosMode = rosRunning
    ? getLastRos2Mode() ??
      (systemStatus.ros2_nav2.message?.toLowerCase().includes('картир') ? 'mapping' : 'navigation')
    : null;

  const isaacConnected = systemStatus.isaac_sim.connected;
  const isaacLaunching = !isaacConnected && (Boolean(systemStatus.isaac_sim.launching) || launchingIsaac);
  const isIsaacMode = systemStatus.active_mode === 'isaac';

  const handleIsaacButtonClick = async () => {
    if (isaacConnected) {
      if (!isIsaacMode || !systemStatus.robot_connected) {
        setSwitchingMode(true);
        try {
          const res = await api.setSystemMode('isaac');
          await refreshStatus();
          pushToast({
            type: 'success',
            title: 'Переключено в режим Isaac Sim 6.1 (3D)',
            detail:
              res.message ||
              'Подключено к живому Isaac Sim 6.1 (прямая походка robot_lab + живая 3D PTZ-камера).',
          });
        } catch (err) {
          pushToast({
            type: 'error',
            title: 'Не удалось переключить режим на Isaac Sim',
            detail: err instanceof Error ? err.message : 'Нет ответа от сервера',
          });
        } finally {
          setSwitchingMode(false);
        }
        return;
      }

      setProbingIsaac(true);
      try {
        const res = await api.probeIsaacSim();
        await refreshStatus();
        pushToast({
          type: res.connected ? 'success' : 'warning',
          title: res.connected ? 'Isaac Sim 6.1 подключён' : 'Isaac Sim 6.1 недоступен',
          detail:
            res.message ||
            (res.connected
              ? `Порт ${res.port ?? 8227} отвечает. Живая 3D-сцена активна.`
              : `Порт ${systemStatus.isaac_sim.port} не отвечает.`),
        });
      } catch (err) {
        pushToast({
          type: 'error',
          title: 'Ошибка проверки Isaac Sim',
          detail: err instanceof Error ? err.message : 'Нет ответа от сервера',
        });
      } finally {
        setProbingIsaac(false);
      }
      return;
    }

    // Isaac Sim is offline -> 1-click launch!
    setLaunchingIsaac(true);
    try {
      const res = await api.launchIsaacSim();
      await refreshStatus();
      if (res.already_running) {
        const sw = await api.setSystemMode('isaac');
        await refreshStatus();
        pushToast({
          type: 'success',
          title: 'Isaac Sim 6.1 уже запущен — подключено',
          detail: sw.message || res.message,
        });
      } else if (res.ok) {
        pushToast({
          type: 'info',
          title: 'Запускается Isaac Sim 3D…',
          detail: `${res.message} Автоматическое переключение произойдёт после готовности сцены.`,
        });
      } else {
        pushToast({
          type: 'warning',
          title: 'Не удалось запустить Isaac Sim 6.1',
          detail: res.message,
        });
      }
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка запуска Isaac Sim 6.1',
        detail: err instanceof Error ? err.message : 'Нет ответа от сервера',
      });
    } finally {
      setLaunchingIsaac(false);
    }
  };

  const handleToggleRos2 = async () => {
    setTogglingRos(true);
    try {
      const res = rosRunning ? await api.stopRos2() : await api.startRos2('navigation');
      await refreshStatus();
      const succeeded = rosRunning || res.ok !== false;
      pushToast({
        type: succeeded ? (rosRunning ? 'info' : 'success') : 'warning',
        title: rosRunning
          ? 'Стек ROS 2 Nav2 остановлен'
          : succeeded
            ? 'Стек ROS 2 Nav2 запущен (навигация)'
            : 'Ошибка запуска ROS 2 Nav2 (WSL2)',
        detail: res.message || `Домен ROS_DOMAIN_ID=${systemStatus.ros2_nav2.domain_wsl}`,
      });
    } catch (err) {
      pushToast({
        type: 'warning',
        title: 'Управление ROS 2 Nav2',
        detail: err instanceof Error ? err.message : 'Не удалось переключить стек WSL2',
      });
    } finally {
      setTogglingRos(false);
    }
  };

  const handleSwitchMode = async (mode: AdapterMode) => {
    setModeMenuOpen(false);
    if (mode === systemStatus.active_mode && systemStatus.robot_connected) return;
    setSwitchingMode(true);
    try {
      const res = await api.setSystemMode(mode);
      await refreshStatus();
      pushToast({
        type: 'success',
        title: `Режим изменён: ${ADAPTER_MODE_META[mode].ru}`,
        detail: res.message || ADAPTER_MODE_META[mode].desc,
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Не удалось переключить режим',
        detail: err instanceof Error ? err.message : 'Ошибка переключения адаптера',
      });
    } finally {
      setSwitchingMode(false);
    }
  };

  const BatteryIcon = isCharging
    ? BatteryCharging
    : batteryPct <= 22
      ? BatteryLow
      : batteryPct <= 60
        ? BatteryMedium
        : BatteryFull;

  const batteryTone = isCharging
    ? 'text-emerald-300 border-emerald-500/35 bg-emerald-500/15'
    : batteryPct <= 20
      ? 'text-red-300 border-red-500/45 bg-red-500/15 animate-pulse'
      : batteryPct <= 35
        ? 'text-amber-300 border-amber-500/40 bg-amber-500/15'
        : 'text-slate-200 border-slate-700/80 bg-slate-800/70';

  return (
    <header className="h-14 shrink-0 bg-[#0B1120]/95 backdrop-blur-md border-b border-slate-800/90 px-3 lg:px-4 flex items-center justify-between gap-2 z-30">
      {/* Brand mark */}
      <div className="flex items-center gap-2.5 min-w-0 shrink-0">
        <div className="relative w-8 h-8 rounded-lg bg-gradient-to-br from-cyan-500/25 via-cyan-600/15 to-slate-900 border border-cyan-400/40 flex items-center justify-center shadow-glowCyan">
          <Activity className="w-4 h-4 text-cyan-300" />
          <span
            className={`absolute -top-0.5 -right-0.5 w-2 h-2 rounded-full ring-2 ring-[#0B1120] ${
              systemStatus.backend.ok ? 'bg-emerald-400' : 'bg-red-500'
            }`}
          />
        </div>
        <div className="leading-tight hidden sm:block">
          <div className="flex items-center gap-1.5">
            <span className="font-bold text-sm tracking-tight text-slate-50">
              Go2 EDU
            </span>
            <span className="text-cyan-400 font-semibold text-xs">•</span>
            <span className="font-semibold text-xs text-cyan-200 tracking-wide">
              Инспекция ЦЕХ-2
            </span>
          </div>
          <div className="text-[10px] text-slate-400 font-mono flex items-center gap-1.5">
            <span>SCADA v{systemStatus.backend.version}</span>
            <span className="text-slate-600">|</span>
            <span className={wsTelemetryConnected ? 'text-emerald-400' : 'text-amber-400'}>
              {wsTelemetryConnected ? 'WS 10 Гц' : 'HTTP резерв'}
            </span>
          </div>
        </div>
      </div>

      {/* Zero-CLI Subsystem Health & Mode Strip */}
      <div className="flex items-center gap-1.5 flex-wrap xl:flex-nowrap min-w-0">
        {/* Backend health */}
        <div
          title={
            systemStatus.backend.ok
              ? `Сервер FastAPI v${systemStatus.backend.version}, SQLite WAL ${systemStatus.db_ok ? 'ОК' : 'ОШИБКА'}`
              : 'Нет связи с сервером http://localhost:8000'
          }
          className={`hidden md:inline-flex items-center gap-1.5 px-2 py-1 rounded-md border text-xs font-medium ${
            systemStatus.backend.ok
              ? 'bg-emerald-500/10 border-emerald-500/30 text-emerald-200'
              : 'bg-red-500/15 border-red-500/40 text-red-200'
          }`}
        >
          <Server className="w-3.5 h-3.5" />
          <span>Сервер</span>
          <span
            className={`w-1.5 h-1.5 rounded-full ${
              systemStatus.backend.ok ? 'bg-emerald-400' : 'bg-red-400'
            }`}
          />
        </div>

        {/* CV engine health */}
        <div
          title={`Движок: ${systemStatus.cv.engine}, среднее время кадра: ${systemStatus.cv.avg_ms.toFixed(1)} мс`}
          className={`hidden xl:inline-flex items-center gap-1.5 px-2 py-1 rounded-md border text-xs font-medium ${
            systemStatus.cv.ok
              ? 'bg-emerald-500/10 border-emerald-500/30 text-emerald-200'
              : 'bg-amber-500/15 border-amber-500/40 text-amber-200'
          }`}
        >
          <Eye className="w-3.5 h-3.5" />
          <span>CV</span>
          <span className="font-mono-num text-[11px] text-emerald-300/90">
            {Math.round(systemStatus.cv.avg_ms)} мс
          </span>
        </div>

        {/* Isaac Sim live status / 1-click launch / instant mode switch */}
        <button
          type="button"
          onClick={handleIsaacButtonClick}
          disabled={probingIsaac || switchingMode || isaacLaunching}
          title={
            isaacConnected
              ? isIsaacMode
                ? `NVIDIA Isaac Sim 6.1 (порт ${systemStatus.isaac_sim.port}) подключён и активен. Нажмите для проверки связи.`
                : `NVIDIA Isaac Sim 6.1 онлайн (порт ${systemStatus.isaac_sim.port}). Нажмите для мгновенного переключения в 3D-режим.`
              : isaacLaunching
                ? 'Запускается NVIDIA Isaac Sim 6.1 (Factory V2). Переключение произойдёт автоматически после готовности.'
                : 'Isaac Sim 6.1 не запущен — нажмите, чтобы запустить Factory V2 в 1 клик'
          }
          className={`inline-flex items-center gap-1.5 px-2 py-1 rounded-md border text-xs font-medium whitespace-nowrap transition-colors ${
            isaacConnected
              ? 'bg-emerald-500/15 border-emerald-400/50 text-emerald-200 hover:bg-emerald-500/25'
              : isaacLaunching
                ? 'bg-cyan-500/15 border-cyan-400/45 text-cyan-200'
                : 'bg-slate-800/80 border-slate-700/80 text-slate-300 hover:border-emerald-400/50 hover:text-emerald-200 hover:bg-emerald-500/10'
          }`}
        >
          {probingIsaac || isaacLaunching ? (
            <Loader2 className="w-3.5 h-3.5 animate-spin text-cyan-300 shrink-0" />
          ) : (
            <Box className="w-3.5 h-3.5 shrink-0" />
          )}
          {isaacLaunching ? (
            <span>Запускается Isaac Sim 3D…</span>
          ) : (
            <>
              <span className="hidden lg:inline">Isaac Sim</span>
              <span className="lg:hidden">Isaac</span>
              <span
                className={`w-1.5 h-1.5 rounded-full ${
                  isaacConnected ? 'bg-emerald-400 animate-pulse' : 'bg-slate-500'
                }`}
              />
            </>
          )}
        </button>

        {/* ROS 2 Nav2 clickable start/stop */}
        <button
          type="button"
          onClick={handleToggleRos2}
          disabled={togglingRos}
          title={
            rosRunning
              ? `Активен режим: ${
                  activeRosMode === 'mapping' ? 'Картирование (SLAM)' : 'Навигация (Nav2)'
                }. Нажмите, чтобы остановить фоновый стек ROS 2 (WSL2)`
              : 'Нажмите, чтобы запустить фоновый стек ROS 2 Nav2 (навигация по сохранённой карте) без терминала'
          }
          className={`inline-flex items-center gap-1.5 px-2 py-1 rounded-md border text-xs font-medium transition-colors ${
            rosRunning
              ? activeRosMode === 'mapping'
                ? 'bg-amber-500/15 border-amber-400/40 text-amber-200 hover:bg-amber-500/25'
                : 'bg-cyan-500/15 border-cyan-400/40 text-cyan-200 hover:bg-cyan-500/25'
              : 'bg-slate-800/80 border-slate-700/80 text-slate-300 hover:border-cyan-500/40 hover:text-cyan-200'
          }`}
        >
          {togglingRos ? (
            <Loader2 className="w-3.5 h-3.5 animate-spin text-cyan-400" />
          ) : (
            <Radio className="w-3.5 h-3.5" />
          )}
          <span className="hidden lg:inline">ROS 2 Nav2</span>
          <span className="lg:hidden">ROS2</span>
          {rosRunning && activeRosMode && (
            <span
              className={`px-1 py-0.5 rounded text-[10px] font-bold leading-none ${
                activeRosMode === 'mapping'
                  ? 'bg-amber-500/25 text-amber-100'
                  : 'bg-cyan-500/25 text-cyan-100'
              }`}
            >
              {activeRosMode === 'mapping' ? 'SLAM' : 'NAV'}
            </span>
          )}
          <span
            className={`w-1.5 h-1.5 rounded-full ${
              rosRunning
                ? activeRosMode === 'mapping'
                  ? 'bg-amber-400 animate-pulse'
                  : 'bg-cyan-400 animate-pulse'
                : 'bg-slate-500'
            }`}
          />
        </button>

        {/* Mode quick switcher */}
        <div className="relative">
          <button
            type="button"
            disabled={switchingMode}
            onClick={() => setModeMenuOpen((v) => !v)}
            className="inline-flex items-center gap-1.5 px-2.5 py-1 rounded-md border border-cyan-500/35 bg-cyan-500/10 hover:bg-cyan-500/20 text-cyan-100 text-xs font-medium transition-colors"
          >
            {switchingMode ? (
              <Loader2 className="w-3.5 h-3.5 animate-spin text-cyan-300" />
            ) : (
              <Cpu className="w-3.5 h-3.5 text-cyan-300" />
            )}
            <span className="hidden xl:inline text-slate-400 font-normal">Режим:</span>
            <span>{ADAPTER_MODE_META[systemStatus.active_mode].short}</span>
            <ChevronDown className="w-3 h-3 text-cyan-300/80" />
          </button>

          {modeMenuOpen && (
            <>
              <div
                className="fixed inset-0 z-40"
                onClick={() => setModeMenuOpen(false)}
              />
              <div className="absolute right-0 mt-1.5 w-72 rounded-xl bg-[#11192C] border border-slate-700/90 shadow-2xl p-1.5 z-50">
                <div className="px-2.5 py-1.5 text-[11px] font-semibold uppercase tracking-wider text-slate-400">
                  Профиль подключения робота (HAL)
                </div>
                {(['mock', 'isaac', 'real_go2_edu'] as AdapterMode[]).map((mode) => {
                  const active = systemStatus.active_mode === mode;
                  const meta = ADAPTER_MODE_META[mode];
                  return (
                    <button
                      key={mode}
                      type="button"
                      onClick={() => handleSwitchMode(mode)}
                      className={`w-full text-left px-2.5 py-2 rounded-lg transition-colors mb-0.5 ${
                        active
                          ? 'bg-cyan-500/15 border border-cyan-400/40'
                          : 'hover:bg-slate-800/80 border border-transparent'
                      }`}
                    >
                      <div className="flex items-center justify-between gap-2">
                        <span className="text-xs font-semibold text-slate-100">
                          {meta.ru}
                        </span>
                        <div className="flex items-center gap-1">
                          {mode === 'isaac' && (
                            <span
                              className={`text-[10px] font-semibold px-1.5 py-0.5 rounded ${
                                isaacConnected
                                  ? 'bg-emerald-500/20 text-emerald-300'
                                  : isaacLaunching
                                    ? 'bg-cyan-500/20 text-cyan-200'
                                    : 'bg-slate-800 text-slate-400'
                              }`}
                            >
                              {isaacConnected ? 'Онлайн' : isaacLaunching ? 'Запуск…' : 'Офлайн'}
                            </span>
                          )}
                          {active && (
                            <span className="text-[10px] font-semibold px-1.5 py-0.5 rounded bg-cyan-500/25 text-cyan-200">
                              Активен
                            </span>
                          )}
                        </div>
                      </div>
                      <p className="text-[11px] text-slate-400 mt-0.5 leading-snug">
                        {meta.desc}
                      </p>
                    </button>
                  );
                })}
              </div>
            </>
          )}
        </div>

        {/* Battery pill */}
        <div
          title={`Напряжение: ${telemetry.battery.voltage_v.toFixed(1)} В • Остаток: ~${telemetry.battery.remaining_min} мин${
            telemetry.battery.docked ? ' • На док-станции' : ''
          }`}
          className={`inline-flex items-center gap-1.5 px-2 py-1 rounded-md border text-xs font-mono-num font-semibold ${batteryTone}`}
        >
          <BatteryIcon className="w-3.5 h-3.5" />
          <span>{batteryPct}%</span>
        </div>

        {/* Link / Outbox pill */}
        <div
          title={
            linkUp
              ? `Связь с пультом стабильна. В буфере Outbox: ${outboxCount}`
              : `Связь с пультом временно потеряна! Миссия продолжается автономно, в буфере Outbox: ${outboxCount}`
          }
          className={`inline-flex items-center gap-1.5 px-2 py-1 rounded-md border text-xs font-medium ${
            !linkUp || outboxCount > 0
              ? 'bg-amber-500/20 border-amber-400/50 text-amber-200 animate-pulse shadow-glowAmber'
              : 'bg-slate-800/75 border-slate-700/80 text-slate-300'
          }`}
        >
          {linkUp ? (
            <Wifi className="w-3.5 h-3.5 text-emerald-400" />
          ) : (
            <WifiOff className="w-3.5 h-3.5 text-amber-300" />
          )}
          <span className="hidden 2xl:inline">
            {linkUp ? 'Связь' : 'Обрыв связи'}
          </span>
          <span className="font-mono-num text-[11px] px-1 rounded bg-slate-900/70">
            Outbox: {outboxCount}
          </span>
        </div>
      </div>

      {/* Right actions: Demo scenarios drawer + Protected Hardware E-STOP */}
      <div className="flex items-center gap-2 shrink-0">
        <button
          type="button"
          onClick={() => setDemoDrawerOpen(true)}
          className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-gradient-to-r from-cyan-600/90 to-sky-600/90 hover:from-cyan-500 hover:to-sky-500 text-white text-xs font-semibold border border-cyan-300/35 shadow-glowCyan transition-all"
        >
          <Sparkles className="w-3.5 h-3.5" />
          <span>Демо-сценарии</span>
        </button>

        {estopActive ? (
          <div className="flex items-center gap-1.5">
            <div className="estop-switch-latched inline-flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-white text-xs font-bold tracking-wider animate-pulse">
              <OctagonAlert className="w-4 h-4" />
              <span>E-STOP</span>
            </div>
            <button
              type="button"
              onClick={clearEstop}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded-lg bg-emerald-600 hover:bg-emerald-500 text-white text-xs font-semibold border border-emerald-300/40 shadow-glowEmerald transition-all"
            >
              <RotateCcw className="w-3.5 h-3.5" />
              <span>Сбросить E-STOP</span>
            </button>
          </div>
        ) : (
          <button
            type="button"
            onClick={triggerEstop}
            title="Аварийная безопасная остановка (мгновенное обнуление скорости с защёлкой)"
            className="estop-switch inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg text-white text-xs font-extrabold tracking-wider transition-all active:scale-95"
          >
            <OctagonAlert className="w-4 h-4" />
            <span>E-STOP</span>
          </button>
        )}
      </div>
    </header>
  );
};
