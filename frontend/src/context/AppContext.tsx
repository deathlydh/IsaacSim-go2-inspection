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
  Station,
  SystemEvent,
  SystemStatus,
  TelemetryFrame,
  ThresholdConfig,
  ToastMessage,
} from '../types/api';

const INITIAL_STATUS: SystemStatus = {
  backend: { ok: false, version: '3.0.0' },
  cv: { ok: true, engine: 'apriltag_opencv', avg_ms: 24.0 },
  isaac_sim: { connected: false, host: '127.0.0.1', port: 8227, scene: 'factory_v2' },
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
  startQuickInspection: () => Promise<void>;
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

  const lastCompletedRef = useRef<number>(-1);
  const lastStateRef = useRef<string>('idle');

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
      setSystemStatus(st);
    } catch {
      setSystemStatus((prev) => ({
        ...prev,
        backend: { ...prev.backend, ok: false },
      }));
    }
  }, []);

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

  const startQuickInspection = useCallback(async () => {
    try {
      const m = await api.createMission({
        route_id: 1,
        name: `Автономная инспекция ЦЕХ-2 (${new Date().toLocaleTimeString('ru-RU', {
          hour: '2-digit',
          minute: '2-digit',
        })})`,
        scenario: 'full_normal',
        auto_start: true,
      });
      pushToast({
        type: 'success',
        title: `Миссия #${m.id} запущена`,
        detail: 'Переход на экран активной миссии.',
      });
      setActiveView('mission');
      void refreshMissions();
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Не удалось запустить инспекцию',
        detail: err instanceof Error ? err.message : 'Проверьте соединение с сервером',
      });
    }
  }, [pushToast, refreshMissions]);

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
      startQuickInspection,
    }),
    [
      activeView,
      clearEstop,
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
      pushToast,
      refreshAll,
      refreshEvents,
      refreshMissions,
      refreshStations,
      refreshStatus,
      refreshThresholds,
      selectedInstrumentId,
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
