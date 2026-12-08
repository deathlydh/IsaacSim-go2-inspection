import React, { createContext, useCallback, useContext, useEffect, useMemo, useRef, useState } from 'react';
import { api, createEventsSocket, createTelemetrySocket } from '../api/client';
import {
  DEFAULT_THRESHOLDS,
  FALLBACK_DEMO_SCENARIOS,
  FALLBACK_MAP_DATA,
  FALLBACK_STATIONS,
} from '../constants/factory';
import type {
  DemoScenario,
  FactoryMapData,
  LightboxImage,
  MissionSummary,
  NavView,
  SimMode,
  Station,
  SystemEvent,
  SystemStatus,
  TelemetryFrame,
  ThresholdConfig,
  ToastMessage,
  UiSimMode,
} from '../types/api';

const INITIAL_STATUS: SystemStatus = {
  backend: { ok: false, version: '3.0.0' },
  cv: { ok: true, engine: 'apriltag_opencv', avg_ms: 24.0 },
  isaac_sim: {
    connected: false,
    ready: false,
    playing: false,
    launching: false,
    direct_walk_ready: false,
    camera_http_port: 8765,
    walk_status: 'idle',
    user_pinned_mock: false,
    auto_switched: false,
    host: '127.0.0.1',
    port: 8227,
    scene: 'factory_v2',
  },
  ros2_nav2: { wsl_available: false, relay_running: false, nav2_running: false, domain_wsl: 45 },
  active_mode: 'mock',
  robot_connected: true,
  ui_link_up: true,
  outbox_pending: 0,
  db_ok: true,
  active_user: { id: 1, username: 'operator', display_name: 'Оператор смены', role: 'operator' },
};

const INITIAL_TELEMETRY: TelemetryFrame = {
  ts: new Date().toISOString(),
  mission_id: null,
  mission_state: 'idle',
  mission_state_ru: 'Дежурный режим',
  progress: {
    completed: 0,
    total: 16,
    current_station_id: null,
    current_step: 'idle',
  },
  robot: {
    x: -12.0,
    y: -8.3,
    yaw_deg: 90.0,
    vx: 0,
    vy: 0,
    wz: 0,
    connected: true,
    localization_ok: true,
    localization_cov: 0.02,
    manual_mode: false,
  },
  battery: {
    pct: 94.0,
    charging: false,
    docked: true,
    voltage_v: 32.6,
    remaining_min: 56,
    dock_xy: [-12.0, -8.3],
  },
  safety: {
    estop_active: false,
    obstacle_detected: false,
    obstacle_distance_m: null,
    obstacle_wait_elapsed_s: 0,
    obstacle_wait_limit_s: 10.0,
    obstacle_xy: null,
    rerouting: false,
  },
  comms: {
    ui_link_up: true,
    outbox_pending: 0,
  },
  lidar_points: [],
  active_path: [],
  last_station_analysis: null,
};

interface AppContextValue {
  activeView: NavView;
  setActiveView: (v: NavView) => void;
  selectedInstrumentId: string | null;
  openInstrumentHistory: (instrumentId: string) => void;
  openStationOnMap: (stationId: string) => void;
  focusedMapStationId: string | null;
  setFocusedMapStationId: (id: string | null) => void;
  demoDrawerOpen: boolean;
  setDemoDrawerOpen: (open: boolean) => void;
  lightbox: LightboxImage | null;
  setLightbox: (img: LightboxImage | null) => void;
  toasts: ToastMessage[];
  pushToast: (toast: Omit<ToastMessage, 'id'>) => void;
  dismissToast: (id: string) => void;

  // Live backend data
  systemStatus: SystemStatus;
  telemetry: TelemetryFrame;
  wsTelemetryConnected: boolean;
  wsEventsConnected: boolean;
  mapData: FactoryMapData;
  stations: Station[];
  missions: MissionSummary[];
  events: SystemEvent[];
  thresholds: ThresholdConfig[];
  demoScenarios: DemoScenario[];
  refreshAll: () => Promise<void>;
  refreshStatus: () => Promise<void>;
  refreshStations: () => Promise<void>;
  refreshMissions: () => Promise<void>;
  refreshEvents: () => Promise<void>;
  refreshThresholds: () => Promise<void>;
  triggerEstop: () => Promise<void>;
  clearEstop: () => Promise<void>;
  simMode: UiSimMode;
  setSimMode: (mode: UiSimMode) => void;
  seedInput: string;
  setSeedInput: (val: string) => void;
  parsedSeed: number | null;
  randomizeSeed: () => number;
  clearSeed: () => void;
  activeMissionSeed: number | null;
  activeMissionSimMode: SimMode | null;
  startQuickInspection: (opts?: { simMode?: UiSimMode; seed?: number | null }) => Promise<void>;
}

const AppContext = createContext<AppContextValue | null>(null);

export const AppProvider: React.FC<{ children: React.ReactNode }> = ({ children }) => {
  const [activeView, setActiveView] = useState<NavView>('overview');
  const [selectedInstrumentId, setSelectedInstrumentId] = useState<string | null>(null);
  const [focusedMapStationId, setFocusedMapStationId] = useState<string | null>(null);
  const [demoDrawerOpen, setDemoDrawerOpen] = useState(false);
  const [lightbox, setLightbox] = useState<LightboxImage | null>(null);
  const [toasts, setToasts] = useState<ToastMessage[]>([]);

  const [systemStatus, setSystemStatus] = useState<SystemStatus>(INITIAL_STATUS);
  const [telemetry, setTelemetry] = useState<TelemetryFrame>(INITIAL_TELEMETRY);
  const [wsTelemetryConnected, setWsTelemetryConnected] = useState(false);
  const [wsEventsConnected, setWsEventsConnected] = useState(false);

  const [mapData, setMapData] = useState<FactoryMapData>(FALLBACK_MAP_DATA);
  const [stations, setStations] = useState<Station[]>(FALLBACK_STATIONS);
  const [missions, setMissions] = useState<MissionSummary[]>([]);
  const [events, setEvents] = useState<SystemEvent[]>([]);
  const [thresholds, setThresholds] = useState<ThresholdConfig[]>(DEFAULT_THRESHOLDS);
  const [demoScenarios, setDemoScenarios] = useState<DemoScenario[]>(FALLBACK_DEMO_SCENARIOS);
  const [simMode, setSimMode] = useState<UiSimMode>('realistic');
  const [seedInput, setSeedInput] = useState<string>('');

  const lastCompletedRef = useRef<number>(-1);
  const lastStateRef = useRef<string>('idle');
  const prevModeRef = useRef<string>('mock');
  const statusLoadedRef = useRef<boolean>(false);

  const parsedSeed = useMemo<number | null>(() => {
    const trimmed = seedInput.trim();
    if (!trimmed) return null;
    const n = Number(trimmed);
    if (!Number.isFinite(n) || !Number.isInteger(n) || n < 0) return null;
    return n;
  }, [seedInput]);

  const randomizeSeed = useCallback((): number => {
    const next = Math.floor(100000 + Math.random() * 900000);
    setSeedInput(String(next));
    return next;
  }, []);

  const clearSeed = useCallback(() => {
    setSeedInput('');
  }, []);

  const activeMissionRecord = useMemo(() => {
    if (telemetry.mission_id !== null) {
      return missions.find((m) => m.id === telemetry.mission_id) ?? missions[0] ?? null;
    }
    return missions[0] ?? null;
  }, [missions, telemetry.mission_id]);

  const activeMissionSeed = useMemo<number | null>(() => {
    if (telemetry.mission_seed !== undefined && telemetry.mission_seed !== null) {
      return telemetry.mission_seed;
    }
    return activeMissionRecord?.seed ?? null;
  }, [activeMissionRecord, telemetry.mission_seed]);

  const activeMissionSimMode = useMemo<SimMode | null>(() => {
    if (telemetry.mission_sim_mode) {
      return telemetry.mission_sim_mode;
    }
    return activeMissionRecord?.sim_mode ?? null;
  }, [activeMissionRecord, telemetry.mission_sim_mode]);

  const dismissToast = useCallback((id: string) => {
    setToasts((prev) => prev.filter((t) => t.id !== id));
  }, []);

  const pushToast = useCallback((toast: Omit<ToastMessage, 'id'>) => {
    const id = `${Date.now()}-${Math.random().toString(36).slice(2, 7)}`;
    setToasts((prev) => [...prev.slice(-4), { ...toast, id }]);
    window.setTimeout(() => {
      setToasts((prev) => prev.filter((t) => t.id !== id));
    }, 4500);
  }, []);

  const refreshStatus = useCallback(async () => {
    try {
      const st = await api.getSystemStatus();
      if (
        statusLoadedRef.current &&
        prevModeRef.current === 'mock' &&
        st.active_mode === 'isaac' &&
        st.isaac_sim.auto_switched
      ) {
        pushToast({
          type: 'success',
          title: 'Автоподключение к Isaac Sim 6.1 (3D)',
          detail: 'Сцена Factory V2 готова — активированы прямая 3D-походка и PTZ-камера.',
        });
      }
      prevModeRef.current = st.active_mode;
      statusLoadedRef.current = true;
      setSystemStatus(st);
    } catch {
      setSystemStatus((prev) => ({
        ...prev,
        backend: { ...prev.backend, ok: false },
      }));
    }
  }, [pushToast]);

  const refreshStations = useCallback(async () => {
    try {
      const list = await api.getStations();
      if (list.length > 0) setStations(list);
    } catch {
      // keep current stations
    }
  }, []);

  const refreshMissions = useCallback(async () => {
    try {
      const list = await api.getMissions();
      setMissions(list);
    } catch {
      // ignore offline
    }
  }, []);

  const refreshEvents = useCallback(async () => {
    try {
      const list = await api.getEvents({ limit: 120 });
      setEvents(list);
    } catch {
      // ignore offline
    }
  }, []);

  const refreshThresholds = useCallback(async () => {
    try {
      const list = await api.getThresholds();
      if (list.length > 0) setThresholds(list);
    } catch {
      // ignore offline
    }
  }, []);

  const refreshAll = useCallback(async () => {
    const tasks = [
      refreshStatus(),
      refreshStations(),
      refreshMissions(),
      refreshEvents(),
      refreshThresholds(),
      api
        .getMap()
        .then((m) => {
          setMapData(m);
          if (m.stations.length > 0) {
            setStations((prev) => (prev === FALLBACK_STATIONS ? m.stations : prev));
          }
        })
        .catch(() => {}),
      api
        .getDemoScenarios()
        .then((sc) => {
          if (sc.length > 0) setDemoScenarios(sc);
        })
        .catch(() => {}),
    ];
    await Promise.allSettled(tasks);
  }, [refreshEvents, refreshMissions, refreshStations, refreshStatus, refreshThresholds]);

  // Initial load + periodic polling for system health & stations
  useEffect(() => {
    void refreshAll();
    const statusTimer = window.setInterval(() => {
      void refreshStatus();
    }, 2500);
    const dataTimer = window.setInterval(() => {
      void refreshStations();
      void refreshMissions();
    }, 5000);
    return () => {
      window.clearInterval(statusTimer);
      window.clearInterval(dataTimer);
    };
  }, [refreshAll, refreshMissions, refreshStations, refreshStatus]);

  // WebSockets with auto-reconnect
  useEffect(() => {
    const telemetrySocket = createTelemetrySocket(
      (frame) => {
        setTelemetry(frame);
        // Whenever mission completes a station or transitions state, refresh stations/missions
        if (
          frame.progress.completed !== lastCompletedRef.current ||
          frame.mission_state !== lastStateRef.current
        ) {
          lastCompletedRef.current = frame.progress.completed;
          lastStateRef.current = frame.mission_state;
          void refreshStations();
          void refreshMissions();
        }
      },
      setWsTelemetryConnected
    );

    const eventsSocket = createEventsSocket(
      (ev) => {
        setEvents((prev) => {
          if (prev.some((p) => p.id === ev.id)) return prev;
          return [ev, ...prev].slice(0, 200);
        });
      },
      setWsEventsConnected
    );

    telemetrySocket.start();
    eventsSocket.start();

    return () => {
      telemetrySocket.stop();
      eventsSocket.stop();
    };
  }, [refreshMissions, refreshStations]);

  // Fallback HTTP event polling if events WS is momentarily disconnected
  useEffect(() => {
    if (wsEventsConnected) return;
    const t = window.setInterval(() => {
      void refreshEvents();
    }, 4000);
    return () => window.clearInterval(t);
  }, [refreshEvents, wsEventsConnected]);

  const openInstrumentHistory = useCallback((instrumentId: string) => {
    setSelectedInstrumentId(instrumentId);
    setActiveView('history');
  }, []);

  const openStationOnMap = useCallback((stationId: string) => {
    setFocusedMapStationId(stationId);
    setActiveView('map');
  }, []);

  const triggerEstop = useCallback(async () => {
    try {
      if (telemetry.mission_id) {
        await api.safeStopMission(telemetry.mission_id);
      } else {
        await api.robotSafeStop();
      }
      pushToast({
        type: 'error',
        title: 'АКТИВИРОВАНА БЕЗОПАСНАЯ ОСТАНОВКА (E-STOP)',
        detail: 'Движение робота заблокировано. Требуется явный сброс E-STOP.',
      });
      void refreshStatus();
      void refreshMissions();
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка отправки команды E-STOP',
        detail: err instanceof Error ? err.message : 'Сервер недоступен',
      });
    }
  }, [pushToast, refreshMissions, refreshStatus, telemetry.mission_id]);

  const clearEstop = useCallback(async () => {
    try {
      await api.clearEstop();
      pushToast({
        type: 'success',
        title: 'Защёлка E-STOP сброшена',
        detail: 'Можно продолжить выполнение миссии или перейти к ручному управлению.',
      });
      void refreshStatus();
      void refreshMissions();
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Не удалось сбросить E-STOP',
        detail: err instanceof Error ? err.message : 'Ошибка запроса',
      });
    }
  }, [pushToast, refreshMissions, refreshStatus]);

  const startQuickInspection = useCallback(
    async (opts?: { simMode?: UiSimMode; seed?: number | null }) => {
      const effMode: UiSimMode = opts?.simMode ?? simMode;
      const effSeed: number | null = opts && 'seed' in opts ? (opts.seed ?? null) : parsedSeed;
      const modeLabel = effMode === 'normal' ? 'Строгая норма' : 'Живой цех (рандом + аномалии)';
      try {
        const m = await api.createMission({
          route_id: 1,
          name: `Автономная инспекция ЦЕХ-2 (${new Date().toLocaleTimeString('ru-RU', {
            hour: '2-digit',
            minute: '2-digit',
          })})`,
          scenario: effMode === 'normal' ? 'full_normal' : 'realistic_patrol',
          sim_mode: effMode,
          seed: effSeed,
          auto_start: true,
        });
        pushToast({
          type: 'success',
          title: `Миссия #${m.id} запущена`,
          detail: `${modeLabel} • Seed: ${m.seed ?? 'авто'}. Переход на экран активной миссии.`,
        });
        setActiveView('mission');
        void refreshMissions();
        void refreshStatus();
      } catch (err) {
        pushToast({
          type: 'error',
          title: 'Не удалось запустить инспекцию',
          detail: err instanceof Error ? err.message : 'Проверьте соединение с сервером',
        });
      }
    },
    [parsedSeed, pushToast, refreshMissions, refreshStatus, simMode]
  );

  const value = useMemo<AppContextValue>(
    () => ({
      activeView,
      setActiveView,
      selectedInstrumentId,
      openInstrumentHistory,
      openStationOnMap,
      focusedMapStationId,
      setFocusedMapStationId,
      demoDrawerOpen,
      setDemoDrawerOpen,
      lightbox,
      setLightbox,
      toasts,
      pushToast,
      dismissToast,
      systemStatus,
      telemetry,
      wsTelemetryConnected,
      wsEventsConnected,
      mapData,
      stations,
      missions,
      events,
      thresholds,
      demoScenarios,
      refreshAll,
      refreshStatus,
      refreshStations,
      refreshMissions,
      refreshEvents,
      refreshThresholds,
      triggerEstop,
      clearEstop,
      simMode,
      setSimMode,
      seedInput,
      setSeedInput,
      parsedSeed,
      randomizeSeed,
      clearSeed,
      activeMissionSeed,
      activeMissionSimMode,
      startQuickInspection,
    }),
    [
      activeMissionSeed,
      activeMissionSimMode,
      activeView,
      clearEstop,
      clearSeed,
      demoDrawerOpen,
      demoScenarios,
      dismissToast,
      events,
      focusedMapStationId,
      lightbox,
      mapData,
      missions,
      openInstrumentHistory,
      openStationOnMap,
      parsedSeed,
      pushToast,
      randomizeSeed,
      refreshAll,
      refreshEvents,
      refreshMissions,
      refreshStations,
      refreshStatus,
      refreshThresholds,
      seedInput,
      selectedInstrumentId,
      simMode,
      startQuickInspection,
      stations,
      systemStatus,
      telemetry,
      thresholds,
      toasts,
      triggerEstop,
      wsEventsConnected,
      wsTelemetryConnected,
    ]
  );

  return <AppContext.Provider value={value}>{children}</AppContext.Provider>;
};

export function useApp(): AppContextValue {
  const ctx = useContext(AppContext);
  if (!ctx) throw new Error('useApp must be used inside AppProvider');
  return ctx;
}
