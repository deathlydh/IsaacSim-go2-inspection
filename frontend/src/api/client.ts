import type {
  AdapterMode,
  DemoScenario,
  FactoryMapData,
  InspectionReport,
  InstrumentHistoryData,
  IsaacLaunchResponse,
  IsaacLiveStatus,
  IsaacSyncResponse,
  IsaacWorkerResponse,
  Measurement,
  MissionExecutionReport,
  MissionSummary,
  ReviewStatus,
  RouteItem,
  RouteWaypoint,
  SimMode,
  Station,
  StationInstrumentSummary,
  SystemEvent,
  SystemSettings,
  SystemStatus,
  TelemetryFrame,
  ThresholdConfig,
  UserInfo,
} from '../types/api';
import {
  normalizeDemoScenarios,
  normalizeEvent,
  normalizeInspectionReport,
  normalizeInstrumentHistory,
  normalizeInstrumentSummary,
  normalizeMapData,
  normalizeMeasurement,
  normalizeMission,
  normalizeMissionReport,
  normalizeRoute,
  normalizeSettings,
  normalizeStation,
  normalizeSystemStatus,
  normalizeTelemetry,
  normalizeThresholds,
  normalizeUser,
  unwrapList,
} from './normalizers';

const API_BASE = '/api/v1';

export type Ros2StackMode = 'navigation' | 'mapping';

export interface Ros2StackResponse {
  ok?: boolean;
  wsl_available?: boolean;
  relay_running?: boolean;
  nav2_running?: boolean;
  mode?: Ros2StackMode | null;
  ros2_mode?: Ros2StackMode | null;
  domain_wsl?: number;
  message?: string;
  diagnostics?: Record<string, unknown>;
}

let _lastRos2Mode: Ros2StackMode | null = null;

export function getLastRos2Mode(): Ros2StackMode | null {
  return _lastRos2Mode;
}

export class ApiError extends Error {
  status: number;
  detail: string;

  constructor(status: number, detail: string) {
    super(detail || `Ошибка HTTP ${status}`);
    this.status = status;
    this.detail = detail;
  }
}

async function requestJson<T>(path: string, init?: RequestInit): Promise<T> {
  const headers: Record<string, string> = {
    Accept: 'application/json',
    ...(init?.headers as Record<string, string> | undefined),
  };
  if (init?.body && !headers['Content-Type']) {
    headers['Content-Type'] = 'application/json';
  }
  const resp = await fetch(`${API_BASE}${path}`, {
    ...init,
    headers,
  });
  if (!resp.ok) {
    let detail = `Ошибка сервера (${resp.status})`;
    try {
      const data = await resp.json();
      if (typeof data?.detail === 'string') detail = data.detail;
      else if (typeof data?.message === 'string') detail = data.message;
      else if (typeof data?.error === 'string') detail = data.error;
    } catch {
      // ignore non-json error body
    }
    throw new ApiError(resp.status, detail);
  }
  if (resp.status === 204) return {} as T;
  return (await resp.json()) as T;
}

function buildQuery(params: Record<string, string | number | undefined | null>): string {
  const sp = new URLSearchParams();
  for (const [k, v] of Object.entries(params)) {
    if (v !== undefined && v !== null && v !== '') {
      sp.set(k, String(v));
    }
  }
  const qs = sp.toString();
  return qs ? `?${qs}` : '';
}

export const api = {
  // 3.1 System (Zero-CLI)
  async getSystemStatus(): Promise<SystemStatus> {
    const raw = await requestJson<unknown>('/system/status');
    const rosRaw =
      raw && typeof raw === 'object' && 'ros2_nav2' in raw
        ? (raw as { ros2_nav2?: Record<string, unknown> }).ros2_nav2
        : undefined;
    const modeVal = rosRaw?.ros2_mode;
    _lastRos2Mode = modeVal === 'mapping' || modeVal === 'navigation' ? modeVal : null;
    const normalized = normalizeSystemStatus(raw);
    if (_lastRos2Mode && !normalized.ros2_nav2.message) {
      normalized.ros2_nav2.message =
        _lastRos2Mode === 'mapping' ? 'Картирование (SLAM)' : 'Навигация (Nav2)';
    }
    return normalized;
  },

  async setSystemMode(
    mode: AdapterMode
  ): Promise<SystemStatus & { ok?: boolean; message?: string }> {
    const raw = await requestJson<Record<string, unknown>>('/system/mode', {
      method: 'POST',
      body: JSON.stringify({ mode }),
    });
    return {
      ...normalizeSystemStatus(raw),
      ok: typeof raw?.ok === 'boolean' ? raw.ok : true,
      message: typeof raw?.message === 'string' ? raw.message : undefined,
    };
  },

  async launchIsaacSim(): Promise<IsaacLaunchResponse> {
    return requestJson<IsaacLaunchResponse>('/system/isaac/launch', { method: 'POST' });
  },

  async probeIsaacSim(): Promise<{ connected: boolean; message?: string; host?: string; port?: number }> {
    return requestJson('/system/isaac/probe', { method: 'POST' });
  },

  async getIsaacStatus(): Promise<IsaacLiveStatus> {
    return requestJson<IsaacLiveStatus>('/system/isaac/status');
  },

  async syncIsaacInstruments(params?: {
    sim_mode?: SimMode;
    seed?: number | null;
    run_index?: number;
    readings?: Record<string, number> | null;
    defects?: Record<string, string> | null;
  }): Promise<IsaacSyncResponse> {
    return requestJson<IsaacSyncResponse>('/system/isaac/sync-instruments', {
      method: 'POST',
      body: JSON.stringify({
        sim_mode: params?.sim_mode ?? 'realistic',
        seed: params?.seed ?? null,
        run_index: params?.run_index ?? 0,
        readings: params?.readings ?? null,
        defects: params?.defects ?? null,
      }),
    });
  },

  async controlIsaacWorker(params: {
    action: 'start' | 'stop';
    loop?: boolean;
    hold_s?: number;
    park?: boolean;
  }): Promise<IsaacWorkerResponse> {
    return requestJson<IsaacWorkerResponse>('/system/isaac/worker', {
      method: 'POST',
      body: JSON.stringify({
        action: params.action,
        loop: params.loop ?? true,
        hold_s: params.hold_s ?? 10.5,
        park: params.park ?? true,
      }),
    });
  },

  async startRos2(mode: Ros2StackMode = 'navigation'): Promise<Ros2StackResponse> {
    const res = await requestJson<Ros2StackResponse>('/system/ros2/start', {
      method: 'POST',
      body: JSON.stringify({ mode }),
    });
    const reported = res.ros2_mode ?? (res.nav2_running || res.relay_running ? mode : null);
    _lastRos2Mode = reported === 'mapping' || reported === 'navigation' ? reported : null;
    return res;
  },

  async stopRos2(): Promise<Ros2StackResponse> {
    const res = await requestJson<Ros2StackResponse>('/system/ros2/stop', { method: 'POST' });
    _lastRos2Mode = null;
    return res;
  },

  // 3.2 Map, Stations, Instruments, Routes
  async getMap(): Promise<FactoryMapData> {
    const raw = await requestJson<unknown>('/map');
    return normalizeMapData(raw);
  },

  async getStations(): Promise<Station[]> {
    const raw = await requestJson<unknown>('/stations');
    return unwrapList(raw, ['stations', 'items'], normalizeStation);
  },

  async getInstruments(): Promise<StationInstrumentSummary[]> {
    const raw = await requestJson<unknown>('/instruments');
    return unwrapList(raw, ['instruments', 'items'], normalizeInstrumentSummary);
  },

  async getInstrumentHistory(instrumentId: string, limit = 100): Promise<InstrumentHistoryData> {
    const raw = await requestJson<unknown>(
      `/instruments/${encodeURIComponent(instrumentId)}/history${buildQuery({ limit })}`
    );
    return normalizeInstrumentHistory(raw);
  },

  async getRoutes(): Promise<RouteItem[]> {
    const raw = await requestJson<unknown>('/routes');
    return unwrapList(raw, ['routes', 'items'], normalizeRoute);
  },

  async updateRouteWaypoints(routeId: number, waypoints: RouteWaypoint[]): Promise<RouteItem> {
    const payload = waypoints.map((wp, idx) => ({
      station_id: wp.station_id,
      order_index: idx,
      x: wp.x,
      y: wp.y,
      yaw_deg: wp.yaw_deg,
      camera_pitch_deg: wp.camera_pitch_deg,
      camera_yaw_deg: wp.camera_yaw_deg,
      expected_instruments: wp.expected_instruments,
      expected_instruments_json: JSON.stringify(wp.expected_instruments),
      max_retries: wp.max_retries,
      settle_time_s: wp.settle_time_s,
      enabled: wp.enabled,
    }));
    const raw = await requestJson<unknown>(`/routes/${routeId}/waypoints`, {
      method: 'PUT',
      body: JSON.stringify({ waypoints: payload }),
    });
    return normalizeRoute(raw);
  },

  // 3.3 Missions & Robot Control
  async getMissions(): Promise<MissionSummary[]> {
    const raw = await requestJson<unknown>('/missions');
    return unwrapList(raw, ['missions', 'items'], normalizeMission);
  },

  async getMission(missionId: number): Promise<MissionSummary> {
    const raw = await requestJson<unknown>(`/missions/${missionId}`);
    return normalizeMission(raw);
  },

  async createMission(params: {
    route_id?: number;
    name?: string;
    scenario?: string | null;
    sim_mode?: SimMode | null;
    seed?: number | null;
    auto_start?: boolean;
  }): Promise<MissionSummary> {
    const raw = await requestJson<unknown>('/missions', {
      method: 'POST',
      body: JSON.stringify({
        route_id: params.route_id ?? 1,
        name: params.name ?? undefined,
        scenario: params.scenario ?? undefined,
        sim_mode: params.sim_mode ?? 'realistic',
        seed: params.seed ?? null,
        auto_start: params.auto_start ?? true,
      }),
    });
    return normalizeMission(raw);
  },

  async startMission(missionId: number): Promise<unknown> {
    return requestJson(`/missions/${missionId}/start`, { method: 'POST' });
  },

  async pauseMission(missionId: number): Promise<unknown> {
    return requestJson(`/missions/${missionId}/pause`, { method: 'POST' });
  },

  async resumeMission(missionId: number): Promise<unknown> {
    return requestJson(`/missions/${missionId}/resume`, { method: 'POST' });
  },

  async cancelMission(missionId: number): Promise<unknown> {
    return requestJson(`/missions/${missionId}/cancel`, { method: 'POST' });
  },

  async safeStopMission(missionId: number): Promise<unknown> {
    return requestJson(`/missions/${missionId}/safe-stop`, { method: 'POST' });
  },

  async robotSafeStop(): Promise<unknown> {
    return requestJson('/robot/safe-stop', { method: 'POST' });
  },

  async clearEstop(): Promise<unknown> {
    return requestJson('/robot/clear-estop', { method: 'POST' });
  },

  async returnToCharge(missionId: number): Promise<unknown> {
    return requestJson(`/missions/${missionId}/return-to-charge`, { method: 'POST' });
  },

  async resolveIntervention(
    missionId: number,
    action: 'retry' | 'skip_station' | 'resume'
  ): Promise<unknown> {
    return requestJson(`/missions/${missionId}/resolve-intervention`, {
      method: 'POST',
      body: JSON.stringify({ action }),
    });
  },

  async sendTeleop(cmd: { vx: number; vy: number; wz: number; duration_s?: number }): Promise<unknown> {
    return requestJson('/robot/teleop', {
      method: 'POST',
      body: JSON.stringify({
        vx: cmd.vx,
        vy: cmd.vy,
        wz: cmd.wz,
        duration_s: cmd.duration_s ?? 0.35,
      }),
    });
  },

  // 3.4 Measurements & Events
  async getMeasurements(filters?: {
    mission_id?: number | string;
    zone?: string;
    station_id?: string;
    instrument_type?: string;
    threshold_status?: string;
    read_status?: string;
    review_status?: string;
    limit?: number;
  }): Promise<Measurement[]> {
    const qs = buildQuery({
      mission_id: filters?.mission_id,
      zone: filters?.zone,
      station_id: filters?.station_id,
      instrument_type: filters?.instrument_type,
      threshold_status: filters?.threshold_status,
      read_status: filters?.read_status,
      review_status: filters?.review_status,
      limit: filters?.limit ?? 300,
    });
    const raw = await requestJson<unknown>(`/measurements${qs}`);
    return unwrapList(raw, ['measurements', 'items'], normalizeMeasurement);
  },

  async reviewMeasurement(
    measurementId: number,
    status: ReviewStatus,
    note?: string
  ): Promise<Measurement> {
    const raw = await requestJson<unknown>(`/measurements/${measurementId}/review`, {
      method: 'PATCH',
      body: JSON.stringify({ status, note: note ?? '' }),
    });
    return normalizeMeasurement(raw);
  },

  async getEvents(filters?: {
    mission_id?: number | string;
    category?: string;
    severity?: string;
    limit?: number;
  }): Promise<SystemEvent[]> {
    const qs = buildQuery({
      mission_id: filters?.mission_id,
      category: filters?.category,
      severity: filters?.severity,
      limit: filters?.limit ?? 120,
    });
    const raw = await requestJson<unknown>(`/events${qs}`);
    return unwrapList(raw, ['events', 'items'], normalizeEvent);
  },

  // 3.5 Reports (TZ §11)
  async getMissionReport(missionId: number): Promise<MissionExecutionReport> {
    const raw = await requestJson<unknown>(`/reports/mission/${missionId}`);
    return normalizeMissionReport(raw);
  },

  async getInspectionReport(missionId: number): Promise<InspectionReport> {
    const raw = await requestJson<unknown>(`/reports/inspection/${missionId}`);
    return normalizeInspectionReport(raw);
  },

  getReportDownloadUrl(kind: 'mission' | 'inspection', missionId: number, format: 'pdf' | 'csv'): string {
    return `${API_BASE}/reports/${kind}/${missionId}/${format}`;
  },

  // 3.6 Settings, Thresholds, Users
  async getSettings(): Promise<SystemSettings> {
    const raw = await requestJson<unknown>('/settings');
    return normalizeSettings(raw);
  },

  async updateSettings(settings: Partial<SystemSettings>): Promise<SystemSettings> {
    const raw = await requestJson<unknown>('/settings', {
      method: 'PUT',
      body: JSON.stringify(settings),
    });
    return normalizeSettings(raw);
  },

  async getThresholds(): Promise<ThresholdConfig[]> {
    const raw = await requestJson<unknown>('/thresholds');
    return normalizeThresholds(raw);
  },

  async updateThreshold(instrumentType: string, config: Partial<ThresholdConfig>): Promise<ThresholdConfig> {
    const raw = await requestJson<unknown>(`/thresholds/${encodeURIComponent(instrumentType)}`, {
      method: 'PUT',
      body: JSON.stringify(config),
    });
    return normalizeThresholds([raw])[0];
  },

  async getUsers(): Promise<UserInfo[]> {
    const raw = await requestJson<unknown>('/users');
    return unwrapList(raw, ['users', 'items'], normalizeUser);
  },

  async createUser(params: { username: string; display_name: string; role: 'operator' | 'admin' }): Promise<UserInfo> {
    const raw = await requestJson<unknown>('/users', {
      method: 'POST',
      body: JSON.stringify(params),
    });
    return normalizeUser(raw);
  },

  async switchUser(username: string): Promise<UserInfo> {
    const raw = await requestJson<unknown>('/auth/switch', {
      method: 'POST',
      body: JSON.stringify({ username }),
    });
    return normalizeUser((raw as Record<string, unknown>)?.active_user ?? raw);
  },

  // 3.7 1-Click Demo Scenarios
  async getDemoScenarios(): Promise<DemoScenario[]> {
    const raw = await requestJson<unknown>('/demo/scenarios');
    return normalizeDemoScenarios(raw);
  },

  async triggerDemoScenario(
    scenario: string,
    params?: Record<string, unknown>
  ): Promise<Record<string, unknown>> {
    return requestJson('/demo/trigger', {
      method: 'POST',
      body: JSON.stringify(params ? { scenario, params } : { scenario }),
    });
  },

  async resetDemoFaults(): Promise<Record<string, unknown>> {
    return requestJson('/demo/reset', { method: 'POST' });
  },
};

export function createWsUrl(path: string): string {
  const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  return `${proto}//${window.location.host}${path}`;
}

export class ReconnectingSocket<T> {
  private ws: WebSocket | null = null;
  private timer: number | null = null;
  private closed = false;
  private attempt = 0;

  constructor(
    private readonly path: string,
    private readonly parser: (raw: unknown) => T,
    private readonly onMessage: (data: T) => void,
    private readonly onStateChange?: (connected: boolean) => void
  ) {}

  start(): void {
    this.closed = false;
    this.connect();
  }

  private connect(): void {
    if (this.closed) return;
    try {
      const ws = new WebSocket(createWsUrl(this.path));
      this.ws = ws;

      ws.onopen = () => {
        this.attempt = 0;
        this.onStateChange?.(true);
      };

      ws.onmessage = (ev) => {
        try {
          const parsed = JSON.parse(ev.data);
          this.onMessage(this.parser(parsed));
        } catch {
          // ignore malformed frames
        }
      };

      ws.onclose = () => {
        this.onStateChange?.(false);
        this.scheduleReconnect();
      };

      ws.onerror = () => {
        this.onStateChange?.(false);
        ws.close();
      };
    } catch {
      this.onStateChange?.(false);
      this.scheduleReconnect();
    }
  }

  private scheduleReconnect(): void {
    if (this.closed) return;
    if (this.timer !== null) window.clearTimeout(this.timer);
    const delay = Math.min(4000, 600 * Math.pow(1.4, this.attempt));
    this.attempt += 1;
    this.timer = window.setTimeout(() => this.connect(), delay);
  }

  stop(): void {
    this.closed = true;
    if (this.timer !== null) {
      window.clearTimeout(this.timer);
      this.timer = null;
    }
    if (this.ws) {
      this.ws.onopen = null;
      this.ws.onmessage = null;
      this.ws.onclose = null;
      this.ws.onerror = null;
      this.ws.close();
      this.ws = null;
    }
  }
}

export function createTelemetrySocket(
  onFrame: (frame: TelemetryFrame) => void,
  onStateChange?: (connected: boolean) => void
): ReconnectingSocket<TelemetryFrame> {
  return new ReconnectingSocket('/ws/telemetry', normalizeTelemetry, onFrame, onStateChange);
}

export function createEventsSocket(
  onEvent: (event: SystemEvent) => void,
  onStateChange?: (connected: boolean) => void
): ReconnectingSocket<SystemEvent> {
  return new ReconnectingSocket('/ws/events', normalizeEvent, onEvent, onStateChange);
}
