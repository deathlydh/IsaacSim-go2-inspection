import {
  DEFAULT_THRESHOLDS,
  FALLBACK_BYPASS_ROUTE,
  FALLBACK_DEMO_SCENARIOS,
  FALLBACK_MAP_DATA,
  FALLBACK_OBSTACLES,
  FALLBACK_PRIMARY_ROUTE,
  FALLBACK_STATIONS,
  FALLBACK_ZONES,
  MISSION_STATE_META,
  getZoneLabelRu,
} from '../constants/factory';
import type {
  AdapterMode,
  DemoScenario,
  FactoryMapData,
  InspectionReport,
  InspectionReportRow,
  InstrumentHistoryData,
  IsaacAnomalyItem,
  IsaacSyncSnapshot,
  IsaacWorkerState,
  LastStationAnalysis,
  MapObstacle,
  MapZone,
  Measurement,
  MissionExecutionReport,
  MissionState,
  MissionSummary,
  ReadStatus,
  ReviewStatus,
  RouteItem,
  RouteWaypoint,
  SimMode,
  Station,
  StationInstrumentSummary,
  StationReadingSnapshot,
  SystemEvent,
  SystemSettings,
  SystemStatus,
  TelemetryFrame,
  ThresholdConfig,
  ThresholdStatus,
  UserInfo,
  ZoneCode,
} from '../types/api';

type AnyObj = Record<string, unknown>;

function asObj(v: unknown): AnyObj {
  return v && typeof v === 'object' && !Array.isArray(v) ? (v as AnyObj) : {};
}

function asArray<T = unknown>(v: unknown, keys: string[] = []): T[] {
  if (Array.isArray(v)) return v as T[];
  const obj = asObj(v);
  for (const k of keys) {
    if (Array.isArray(obj[k])) return obj[k] as T[];
  }
  return [];
}

function asNum(v: unknown, fallback = 0): number {
  if (typeof v === 'number' && !Number.isNaN(v)) return v;
  if (typeof v === 'string' && v.trim() !== '') {
    const n = Number(v);
    if (!Number.isNaN(n)) return n;
  }
  return fallback;
}

function asNumOrNull(v: unknown): number | null {
  if (v === null || v === undefined || v === '') return null;
  const n = Number(v);
  return Number.isNaN(n) ? null : n;
}

function asStr(v: unknown, fallback = ''): string {
  if (typeof v === 'string') return v;
  if (v === null || v === undefined) return fallback;
  return String(v);
}

function asBool(v: unknown, fallback = false): boolean {
  if (typeof v === 'boolean') return v;
  if (v === 1 || v === '1' || v === 'true') return true;
  if (v === 0 || v === '0' || v === 'false') return false;
  return fallback;
}

export function inferZoneFromStationId(stationId?: string | null): ZoneCode {
  const s = (stationId || '').toUpperCase();
  if (s.startsWith('E')) return 'electrical';
  if (s.startsWith('P')) return 'water';
  if (s.startsWith('V')) return 'air';
  return 'receiving';
}

export function inferInstrumentType(id?: string | null, rawType?: unknown): string {
  const t = asStr(rawType).toLowerCase();
  if (t) return t;
  const upper = (id || '').toUpperCase();
  if (upper.endsWith('T')) return 'temperature';
  if (upper.endsWith('G')) return 'gas';
  if (upper.endsWith('H')) return 'humidity';
  if (upper.endsWith('C')) return 'carbon_dioxide';
  return 'temperature';
}

export function computeStationStatus(instruments: StationInstrumentSummary[]): ThresholdStatus | 'idle' {
  if (!instruments || instruments.length === 0) return 'idle';
  let hasAny = false;
  let hasUnreadable = false;
  let hasWarning = false;
  for (const inst of instruments) {
    const st = inst.latest_threshold_status;
    if (!st) continue;
    hasAny = true;
    if (st === 'alarm') return 'alarm';
    if (st === 'warning') hasWarning = true;
    if (st === 'unreadable') hasUnreadable = true;
  }
  if (hasWarning) return 'warning';
  if (hasUnreadable) return 'unreadable';
  return hasAny ? 'normal' : 'idle';
}

export function normalizeUser(raw: unknown): UserInfo {
  const o = asObj(raw);
  const roleRaw = asStr(o.role, 'operator');
  return {
    id: asNum(o.id, 1),
    username: asStr(o.username, 'operator'),
    display_name: asStr(o.display_name, roleRaw === 'admin' ? 'Инженер-администратор' : 'Оператор смены'),
    role: roleRaw === 'admin' ? 'admin' : 'operator',
    is_active: asBool(o.is_active, true),
    created_at: o.created_at ? asStr(o.created_at) : undefined,
  };
}

export function normalizeSystemStatus(raw: unknown): SystemStatus {
  const o = asObj(raw);
  const backend = asObj(o.backend);
  const cv = asObj(o.cv);
  const isaac = asObj(o.isaac_sim);
  const ros = asObj(o.ros2_nav2);
  const modeRaw = asStr(o.active_mode, 'mock');
  const active_mode: AdapterMode =
    modeRaw === 'isaac' || modeRaw === 'real_go2_edu' ? modeRaw : 'mock';

  let workerState: IsaacWorkerState | undefined;
  if (isaac.worker && typeof isaac.worker === 'object') {
    const w = asObj(isaac.worker);
    workerState = {
      running: asBool(w.running, false),
      loop: asBool(w.loop, true),
      hold_s: asNum(w.hold_s, 10.5),
      isaac_synced: asBool(w.isaac_synced, false),
      mode: asStr(w.mode, 'mock'),
      phase: w.phase ? asStr(w.phase) : null,
      clip: w.clip ? asStr(w.clip) : null,
      position: Array.isArray(w.position) ? w.position.map((v) => asNum(v)) : null,
      updated_at: w.updated_at ? asStr(w.updated_at) : null,
    };
  }

  let lastSync: IsaacSyncSnapshot | null = null;
  if (isaac.last_sync && typeof isaac.last_sync === 'object') {
    const ls = asObj(isaac.last_sync);
    const anomalies: IsaacAnomalyItem[] = asArray(ls.anomalies).map((a) => {
      const ao = asObj(a);
      return {
        station: asStr(ao.station ?? ao.station_id),
        station_id: asStr(ao.station_id ?? ao.station),
        zone: ao.zone ? asStr(ao.zone) : undefined,
        instrument_id: asStr(ao.instrument_id),
        instrument_type: asStr(ao.instrument_type),
        value: asNum(ao.value),
        unit: asStr(ao.unit),
        status: asStr(ao.status, 'warning'),
      };
    });
    lastSync = {
      ts: ls.ts ? asStr(ls.ts) : undefined,
      sim_mode: asStr(ls.sim_mode, 'realistic'),
      seed: asNum(ls.seed, 0),
      run_index: asNum(ls.run_index, 0),
      isaac_synced: asBool(ls.isaac_synced, false),
      mode: asStr(ls.mode, 'mock'),
      updated_count: asNum(ls.updated_count, 64),
      anomalies_count: asNum(ls.anomalies_count, anomalies.length),
      anomalies,
      detail: asStr(ls.detail),
    };
  }

  return {
    backend: {
      ok: asBool(backend.ok, true),
      version: asStr(backend.version, '3.0.0'),
    },
    cv: {
      ok: asBool(cv.ok, true),
      engine: asStr(cv.engine, 'apriltag_opencv'),
      avg_ms: asNum(cv.avg_ms, 24.0),
    },
    isaac_sim: {
      connected: asBool(isaac.connected, false),
      ready: asBool(isaac.ready, false),
      playing: asBool(isaac.playing, false),
      launching: asBool(isaac.launching, false),
      direct_walk_ready: asBool(isaac.direct_walk_ready, false),
      camera_http_port: asNum(isaac.camera_http_port, 8765),
      walk_status: isaac.walk_status ? asStr(isaac.walk_status) : 'idle',
      user_pinned_mock: asBool(isaac.user_pinned_mock, false),
      auto_switched: asBool(isaac.auto_switched, false),
      host: asStr(isaac.host, '127.0.0.1'),
      port: asNum(isaac.port, 8227),
      scene: asStr(isaac.scene, 'factory_v2'),
      message: isaac.message ? asStr(isaac.message) : undefined,
      worker: workerState,
      last_sync: lastSync,
    },
    ros2_nav2: {
      wsl_available: asBool(ros.wsl_available, false),
      relay_running: asBool(ros.relay_running, false),
      nav2_running: asBool(ros.nav2_running, false),
      domain_wsl: asNum(ros.domain_wsl, 45),
      message: ros.message ? asStr(ros.message) : undefined,
    },
    active_mode,
    robot_connected: asBool(o.robot_connected, true),
    ui_link_up: asBool(o.ui_link_up, true),
    outbox_pending: asNum(o.outbox_pending, 0),
    db_ok: asBool(o.db_ok, true),
    active_user: normalizeUser(o.active_user),
  };
}

export function normalizeInstrumentSummary(raw: unknown): StationInstrumentSummary {
  const o = asObj(raw);
  const latest = asObj(o.latest_measurement ?? o.latest);
  const id = asStr(o.id ?? o.instrument_id);
  const stationId = asStr(o.station_id, id.slice(0, 3));
  const kind = inferInstrumentType(id, o.kind ?? o.instrument_type);
  const thresholdStatusRaw = o.latest_threshold_status ?? o.threshold_status ?? latest.threshold_status;
  const readStatusRaw = o.latest_read_status ?? o.read_status ?? latest.read_status;

  return {
    id,
    station_id: stationId,
    kind,
    display_kind: asStr(o.display_kind, kind === 'temperature' ? 'analog' : 'digital'),
    unit: asStr(o.unit, kind === 'temperature' ? '°C' : kind === 'gas' ? '% LEL' : kind === 'humidity' ? '% RH' : 'ppm'),
    required: asBool(o.required, true),
    scale_min: asNumOrNull(o.scale_min),
    scale_max: asNumOrNull(o.scale_max),
    latest_value: asNumOrNull(o.latest_value ?? o.recognized_value ?? latest.recognized_value ?? latest.value),
    latest_truth_value: asNumOrNull(o.latest_truth_value ?? o.truth_value ?? latest.truth_value),
    latest_threshold_status: thresholdStatusRaw ? (asStr(thresholdStatusRaw) as ThresholdStatus) : null,
    latest_read_status: readStatusRaw ? (asStr(readStatusRaw) as ReadStatus) : null,
    latest_confidence: asNumOrNull(o.latest_confidence ?? o.confidence ?? latest.confidence),
    latest_measured_at: (o.latest_measured_at ?? o.measured_at ?? latest.measured_at)
      ? asStr(o.latest_measured_at ?? o.measured_at ?? latest.measured_at)
      : null,
    latest_raw_image_url: (o.latest_raw_image_url ?? o.raw_image_url ?? latest.raw_image_url)
      ? asStr(o.latest_raw_image_url ?? o.raw_image_url ?? latest.raw_image_url)
      : null,
    latest_annotated_image_url: (o.latest_annotated_image_url ?? o.annotated_image_url ?? latest.annotated_image_url)
      ? asStr(o.latest_annotated_image_url ?? o.annotated_image_url ?? latest.annotated_image_url)
      : null,
    latest_error_text: (o.latest_error_text ?? o.error_text ?? latest.error_text)
      ? asStr(o.latest_error_text ?? o.error_text ?? latest.error_text)
      : null,
  };
}

export function normalizeStation(raw: unknown): Station {
  const o = asObj(raw);
  const id = asStr(o.id);
  const fallback = FALLBACK_STATIONS.find((s) => s.id === id);
  const zone = (asStr(o.zone, fallback?.zone ?? inferZoneFromStationId(id)) as ZoneCode);
  const faceArr = Array.isArray(o.world_face_center_m) ? o.world_face_center_m : null;
  const stopObj = asObj(o.nominal_stop_world);
  const approachArr = Array.isArray(o.approach_and_exit_world_xy) ? o.approach_and_exit_world_xy : null;

  const rawInstruments = asArray(o.instruments);
  const instruments =
    rawInstruments.length > 0
      ? rawInstruments.map(normalizeInstrumentSummary)
      : fallback?.instruments ?? [];

  const statusRaw = asStr(o.latest_status ?? o.threshold_status ?? o.status);
  let status: Station['status'] = computeStationStatus(instruments);
  if (['normal', 'warning', 'alarm', 'unreadable', 'unreachable'].includes(statusRaw)) {
    status = statusRaw as Station['status'];
  }

  const firstWithImg = instruments.find((i) => i.latest_annotated_image_url || i.latest_raw_image_url);

  return {
    id,
    site_id: asStr(o.site_id, 'factory_v2'),
    zone,
    zone_label: getZoneLabelRu(zone, asStr(o.zone_label)),
    mount: asStr(o.mount, fallback?.mount ?? ''),
    tag_id: asNum(o.tag_id, fallback?.tag_id ?? 0),
    face_x: asNum(o.face_x ?? faceArr?.[0], fallback?.face_x ?? 0),
    face_y: asNum(o.face_y ?? faceArr?.[1], fallback?.face_y ?? 0),
    face_z: asNum(o.face_z ?? faceArr?.[2], 0.5),
    stop_x: asNum(o.stop_x ?? stopObj.x, fallback?.stop_x ?? 0),
    stop_y: asNum(o.stop_y ?? stopObj.y, fallback?.stop_y ?? 0),
    stop_yaw_deg: asNum(o.stop_yaw_deg ?? stopObj.yaw_deg, fallback?.stop_yaw_deg ?? 0),
    approach_x: asNum(o.approach_x ?? approachArr?.[0], fallback?.stop_x ?? 0),
    approach_y: asNum(o.approach_y ?? approachArr?.[1], fallback?.stop_y ?? 0),
    status,
    latest_raw_image_url: o.latest_raw_image_url
      ? asStr(o.latest_raw_image_url)
      : firstWithImg?.latest_raw_image_url ?? null,
    latest_annotated_image_url: o.latest_annotated_image_url
      ? asStr(o.latest_annotated_image_url)
      : firstWithImg?.latest_annotated_image_url ?? null,
    latest_captured_at: o.latest_captured_at
      ? asStr(o.latest_captured_at)
      : firstWithImg?.latest_measured_at ?? null,
    instruments,
  };
}

function resolveRoutePoints(
  routeRaw: unknown,
  waypointsDict: AnyObj,
  fallback: [number, number][]
): [number, number][] {
  if (!Array.isArray(routeRaw) || routeRaw.length === 0) return fallback;
  const pts: [number, number][] = [];
  for (const item of routeRaw) {
    if (Array.isArray(item) && item.length >= 2) {
      pts.push([asNum(item[0]), asNum(item[1])]);
    } else if (typeof item === 'string' && waypointsDict[item]) {
      const wp = waypointsDict[item];
      if (Array.isArray(wp) && wp.length >= 2) {
        pts.push([asNum(wp[0]), asNum(wp[1])]);
      }
    } else if (item && typeof item === 'object') {
      const o = asObj(item);
      if (o.x !== undefined && o.y !== undefined) {
        pts.push([asNum(o.x), asNum(o.y)]);
      }
    }
  }
  return pts.length >= 2 ? pts : fallback;
}

export function normalizeMapData(raw: unknown): FactoryMapData {
  const o = asObj(raw);
  const boundsRaw = Array.isArray(o.bounds)
    ? o.bounds
    : Array.isArray(o.interior_bounds_xy_m)
      ? o.interior_bounds_xy_m
      : FALLBACK_MAP_DATA.bounds;
  const bounds: [number, number, number, number] = [
    asNum(boundsRaw[0], -17),
    asNum(boundsRaw[1], 17),
    asNum(boundsRaw[2], -11),
    asNum(boundsRaw[3], 11),
  ];

  // Zones can be array or record
  let zones: MapZone[] = FALLBACK_ZONES;
  if (Array.isArray(o.zones) && o.zones.length > 0) {
    zones = o.zones.map((z) => {
      const zo = asObj(z);
      const code = asStr(zo.code ?? zo.id, 'receiving') as ZoneCode;
      const b = Array.isArray(zo.bounds) ? zo.bounds : [-17, -10, -11, 2];
      return {
        code,
        label: asStr(zo.label, code.toUpperCase()),
        label_ru: getZoneLabelRu(code, asStr(zo.label_ru ?? zo.label)),
        bounds: [asNum(b[0]), asNum(b[1]), asNum(b[2]), asNum(b[3])],
      };
    });
  } else if (o.zones && typeof o.zones === 'object') {
    const entries = Object.entries(asObj(o.zones));
    if (entries.length > 0) {
      zones = entries.map(([code, val]) => {
        const zo = asObj(val);
        const b = Array.isArray(zo.bounds) ? zo.bounds : [-17, -10, -11, 2];
        return {
          code: code as ZoneCode,
          label: asStr(zo.label, code.toUpperCase()),
          label_ru: getZoneLabelRu(code, asStr(zo.label_ru ?? zo.label)),
          bounds: [asNum(b[0]), asNum(b[1]), asNum(b[2]), asNum(b[3])],
        };
      });
    }
  }

  const dockArr = Array.isArray(o.dock_xy)
    ? o.dock_xy
    : Array.isArray(o.dock)
      ? o.dock
      : Array.isArray(asObj(o.robot_spawn).position)
        ? (asObj(o.robot_spawn).position as unknown[])
        : [-12.0, -8.3];

  const wpDict = asObj(o.world_waypoints);
  const routesObj = asObj(o.routes);
  const primary = resolveRoutePoints(
    routesObj.primary ?? o.primary_route,
    wpDict,
    FALLBACK_PRIMARY_ROUTE
  );
  const bypass = resolveRoutePoints(
    routesObj.bypass ?? o.bypass_route,
    wpDict,
    FALLBACK_BYPASS_ROUTE
  );

  // Obstacles
  const rawObstacles = asArray(o.obstacles);
  let obstacles: MapObstacle[] = FALLBACK_OBSTACLES;
  if (rawObstacles.length > 0) {
    obstacles = rawObstacles.map((ob, idx) => {
      const oo = asObj(ob);
      if (Array.isArray(oo.bounds) && oo.bounds.length >= 4) {
        const [x0, x1, y0, y1] = oo.bounds.map((v) => asNum(v));
        return {
          id: asStr(oo.id, `obs_${idx}`),
          label: oo.label ? asStr(oo.label) : undefined,
          kind: (asStr(oo.kind, 'equipment') as MapObstacle['kind']),
          x: (x0 + x1) / 2,
          y: (y0 + y1) / 2,
          w: Math.abs(x1 - x0),
          h: Math.abs(y1 - y0),
        };
      }
      return {
        id: asStr(oo.id, `obs_${idx}`),
        label: oo.label ? asStr(oo.label) : undefined,
        kind: (asStr(oo.kind, 'equipment') as MapObstacle['kind']),
        x: asNum(oo.x),
        y: asNum(oo.y),
        w: asNum(oo.w ?? oo.width, 1),
        h: asNum(oo.h ?? oo.height, 1),
      };
    });
  }

  const rawStations = asArray(o.stations);
  const stations = rawStations.length > 0 ? rawStations.map(normalizeStation) : FALLBACK_STATIONS;

  const slamMetaRaw = o.slam_meta ? asObj(o.slam_meta) : null;

  return {
    site_id: asStr(o.site_id, 'factory_v2'),
    name: asStr(o.name, 'ЦЕХ-2 (Factory V2 • 34×22 м)'),
    bounds,
    zones,
    dock_xy: [asNum(dockArr[0], -12.0), asNum(dockArr[1], -8.3)],
    obstacles,
    routes: { primary, bypass },
    slam_image_url: o.slam_image_url !== undefined
      ? (o.slam_image_url ? asStr(o.slam_image_url) : null)
      : o.slam_url
        ? asStr(o.slam_url)
        : '/api/v1/map/slam.png',
    slam_meta: slamMetaRaw
      ? {
          resolution_m: asNum(slamMetaRaw.resolution_m, 0.05),
          origin_x: asNum(slamMetaRaw.origin_x, -17.5),
          origin_y: asNum(slamMetaRaw.origin_y, -11.5),
          width_px: asNum(slamMetaRaw.width_px, 700),
          height_px: asNum(slamMetaRaw.height_px, 460),
        }
      : null,
    stations,
  };
}

export function normalizeReadingSnapshot(raw: unknown): StationReadingSnapshot {
  const o = asObj(raw);
  const id = asStr(o.instrument_id ?? o.id);
  const type = inferInstrumentType(id, o.instrument_type ?? o.kind);
  const readStatus = asStr(o.read_status, 'ok') as ReadStatus;
  const thresholdStatus = asStr(o.threshold_status, readStatus === 'ok' ? 'normal' : 'unreadable') as ThresholdStatus;
  return {
    station_id: asStr(o.station_id, id.slice(0, 3)),
    instrument_id: id,
    instrument_type: type,
    display_kind: o.display_kind ? asStr(o.display_kind) : type === 'temperature' ? 'analog' : 'digital',
    value: asNumOrNull(o.value ?? o.recognized_value),
    truth_value: asNumOrNull(o.truth_value),
    unit: asStr(o.unit, type === 'temperature' ? '°C' : type === 'gas' ? '% LEL' : type === 'humidity' ? '% RH' : 'ppm'),
    confidence: asNumOrNull(o.confidence),
    read_status: readStatus,
    threshold_status: thresholdStatus,
    error: o.error ?? o.error_text ? asStr(o.error ?? o.error_text) : null,
    bbox: Array.isArray(o.bbox) ? o.bbox.map((v) => asNum(v)) : null,
  };
}

export function normalizeTelemetry(raw: unknown): TelemetryFrame {
  const o = asObj(raw);
  const prog = asObj(o.progress);
  const robot = asObj(o.robot);
  const bat = asObj(o.battery);
  const safe = asObj(o.safety);
  const comms = asObj(o.comms);
  const stateKey = (asStr(o.mission_state, 'idle') as MissionState | 'idle');
  const stateMeta = MISSION_STATE_META[stateKey] ?? MISSION_STATE_META.idle;

  let lastAnalysis: LastStationAnalysis | null = null;
  if (o.last_station_analysis && typeof o.last_station_analysis === 'object') {
    const la = asObj(o.last_station_analysis);
    lastAnalysis = {
      station_id: asStr(la.station_id),
      captured_at: asStr(la.captured_at),
      raw_image_url: la.raw_image_url ? asStr(la.raw_image_url) : null,
      annotated_image_url: la.annotated_image_url ? asStr(la.annotated_image_url) : null,
      readings: asArray(la.readings).map(normalizeReadingSnapshot),
    };
  }

  const dockRaw = Array.isArray(bat.dock_xy) ? bat.dock_xy : [-12.0, -8.3];
  const obsXyRaw = Array.isArray(safe.obstacle_xy) && safe.obstacle_xy.length >= 2 ? safe.obstacle_xy : null;

  return {
    ts: asStr(o.ts, new Date().toISOString()),
    mission_id: asNumOrNull(o.mission_id),
    mission_seed: asNumOrNull(o.mission_seed),
    mission_sim_mode: o.mission_sim_mode ? (asStr(o.mission_sim_mode) as SimMode) : null,
    mission_state: stateKey,
    mission_state_ru: asStr(o.mission_state_ru, stateMeta.ru),
    progress: {
      completed: asNum(prog.completed, 0),
      total: asNum(prog.total, 16),
      current_station_id: prog.current_station_id ? asStr(prog.current_station_id) : null,
      current_step: prog.current_step ? asStr(prog.current_step) : null,
      completed_station_ids: Array.isArray(prog.completed_station_ids)
        ? prog.completed_station_ids.map((s) => asStr(s))
        : undefined,
      unreachable_station_ids: Array.isArray(prog.unreachable_station_ids)
        ? prog.unreachable_station_ids.map((s) => asStr(s))
        : undefined,
      skipped_station_ids: Array.isArray(prog.skipped_station_ids)
        ? prog.skipped_station_ids.map((s) => asStr(s))
        : undefined,
    },
    robot: {
      x: asNum(robot.x, -12.0),
      y: asNum(robot.y, -8.3),
      yaw_deg: asNum(robot.yaw_deg, 90),
      vx: asNum(robot.vx, 0),
      vy: asNum(robot.vy, 0),
      wz: asNum(robot.wz, 0),
      connected: asBool(robot.connected, true),
      localization_ok: asBool(robot.localization_ok, true),
      localization_cov: asNum(robot.localization_cov, 0.02),
      manual_mode: asBool(robot.manual_mode, false),
    },
    battery: {
      pct: asNum(bat.pct, 92.0),
      charging: asBool(bat.charging, false),
      docked: asBool(bat.docked, true),
      voltage_v: asNum(bat.voltage_v, 32.4),
      remaining_min: asNum(bat.remaining_min, 55),
      dock_xy: [asNum(dockRaw[0], -12.0), asNum(dockRaw[1], -8.3)],
    },
    safety: {
      estop_active: asBool(safe.estop_active, false),
      obstacle_detected: asBool(safe.obstacle_detected, false),
      obstacle_distance_m: asNumOrNull(safe.obstacle_distance_m),
      obstacle_wait_elapsed_s: asNum(safe.obstacle_wait_elapsed_s, 0),
      obstacle_wait_limit_s: asNum(safe.obstacle_wait_limit_s, 10.0),
      obstacle_xy: obsXyRaw ? [asNum(obsXyRaw[0]), asNum(obsXyRaw[1])] : null,
      rerouting: asBool(safe.rerouting, false),
    },
    comms: {
      ui_link_up: asBool(comms.ui_link_up, true),
      outbox_pending: asNum(comms.outbox_pending, 0),
    },
    lidar_points: asArray(o.lidar_points)
      .filter((p): p is unknown[] => Array.isArray(p) && p.length >= 2)
      .map((p) => [asNum(p[0]), asNum(p[1])] as [number, number]),
    active_path: asArray(o.active_path)
      .filter((p): p is unknown[] => Array.isArray(p) && p.length >= 2)
      .map((p) => [asNum(p[0]), asNum(p[1])] as [number, number]),
    last_station_analysis: lastAnalysis,
  };
}

export function normalizeMeasurement(raw: unknown): Measurement {
  const o = asObj(raw);
  const stationId = asStr(o.station_id);
  const instId = asStr(o.instrument_id);
  const zone = (asStr(o.zone, inferZoneFromStationId(stationId)) as ZoneCode);
  const instType = inferInstrumentType(instId, o.instrument_type ?? o.kind);

  let bbox: number[] | null = null;
  if (Array.isArray(o.bbox)) {
    bbox = o.bbox.map((v) => asNum(v));
  } else if (typeof o.bbox_json === 'string' && o.bbox_json.trim().startsWith('[')) {
    try {
      const parsed = JSON.parse(o.bbox_json);
      if (Array.isArray(parsed)) bbox = parsed.map((v) => asNum(v));
    } catch {
      bbox = null;
    }
  }

  return {
    id: asNum(o.id, 0),
    client_event_id: o.client_event_id ? asStr(o.client_event_id) : undefined,
    mission_id: asNum(o.mission_id, 0),
    route_id: asNumOrNull(o.route_id) ?? undefined,
    waypoint_id: asNumOrNull(o.waypoint_id) ?? undefined,
    station_id: stationId,
    zone,
    zone_label: getZoneLabelRu(zone, o.zone_label ? asStr(o.zone_label) : undefined),
    instrument_id: instId,
    instrument_type: instType,
    recognized_value: asNumOrNull(o.recognized_value ?? o.value),
    truth_value: asNumOrNull(o.truth_value),
    unit: asStr(o.unit, instType === 'temperature' ? '°C' : instType === 'gas' ? '% LEL' : instType === 'humidity' ? '% RH' : 'ppm'),
    measured_at: asStr(o.measured_at),
    robot_x: asNumOrNull(o.robot_x),
    robot_y: asNumOrNull(o.robot_y),
    robot_yaw_deg: asNumOrNull(o.robot_yaw_deg),
    confidence: asNumOrNull(o.confidence),
    abs_error: asNumOrNull(o.abs_error),
    read_status: asStr(o.read_status, 'ok') as ReadStatus,
    threshold_status: asStr(o.threshold_status, 'normal') as ThresholdStatus,
    bbox,
    image_id: asNumOrNull(o.image_id),
    raw_image_url: o.raw_image_url ? asStr(o.raw_image_url) : null,
    annotated_image_url: o.annotated_image_url ? asStr(o.annotated_image_url) : null,
    attempt_no: asNum(o.attempt_no, 1),
    error_text: o.error_text ?? o.error ? asStr(o.error_text ?? o.error) : null,
    operator_review_status: asStr(o.operator_review_status, 'pending') as ReviewStatus,
    operator_note: o.operator_note ? asStr(o.operator_note) : null,
    reviewed_by: o.reviewed_by ? asStr(o.reviewed_by) : null,
    reviewed_at: o.reviewed_at ? asStr(o.reviewed_at) : null,
  };
}

export function normalizeEvent(raw: unknown): SystemEvent {
  const o = asObj(raw);
  const sevRaw = asStr(o.severity, 'info').toLowerCase();
  const severity: SystemEvent['severity'] =
    sevRaw === 'critical' || sevRaw === 'error' || sevRaw === 'warning' ? sevRaw : 'info';

  let payload: Record<string, unknown> | undefined;
  if (o.payload && typeof o.payload === 'object') {
    payload = asObj(o.payload);
  } else if (typeof o.payload_json === 'string' && o.payload_json.trim().startsWith('{')) {
    try {
      payload = JSON.parse(o.payload_json);
    } catch {
      payload = undefined;
    }
  }

  return {
    id: asNum(o.id, Math.floor(Math.random() * 1e9)),
    client_event_id: o.client_event_id ? asStr(o.client_event_id) : undefined,
    mission_id: asNumOrNull(o.mission_id),
    station_id: o.station_id ? asStr(o.station_id) : null,
    category: asStr(o.category, 'system'),
    severity,
    code: asStr(o.code, 'EVENT'),
    message: asStr(o.message),
    payload,
    actor: asStr(o.actor, 'system'),
    created_at: asStr(o.created_at, new Date().toISOString()),
  };
}

export function normalizeMission(raw: unknown): MissionSummary {
  const o = asObj(raw);
  const status = asStr(o.status, 'created') as MissionState;
  const meta = MISSION_STATE_META[status] ?? MISSION_STATE_META.created;
  let summary: Record<string, unknown> | undefined;
  if (o.summary && typeof o.summary === 'object') {
    summary = asObj(o.summary);
  } else if (typeof o.summary_json === 'string' && o.summary_json.trim().startsWith('{')) {
    try {
      summary = JSON.parse(o.summary_json);
    } catch {
      summary = undefined;
    }
  }

  return {
    id: asNum(o.id),
    route_id: asNum(o.route_id, 1),
    name: asStr(o.name, `Миссия #${asNum(o.id)}`),
    status,
    status_ru: asStr(o.status_ru, meta.ru),
    adapter_mode: o.adapter_mode ? (asStr(o.adapter_mode) as AdapterMode) : 'mock',
    scenario_name: o.scenario_name ? asStr(o.scenario_name) : null,
    sim_mode: (o.sim_mode ?? summary?.sim_mode) ? (asStr(o.sim_mode ?? summary?.sim_mode) as SimMode) : null,
    seed: asNumOrNull(o.seed),
    started_by: o.started_by ? asStr(o.started_by) : 'operator',
    created_at: asStr(o.created_at),
    started_at: o.started_at ? asStr(o.started_at) : null,
    finished_at: o.finished_at ? asStr(o.finished_at) : null,
    current_waypoint_index: asNum(o.current_waypoint_index, 0),
    completed_stations: asNum(o.completed_stations, 0),
    skipped_stations: asNum(o.skipped_stations, 0),
    unreachable_stations: asNum(o.unreachable_stations, 0),
    total_stations: asNum(o.total_stations, 16),
    summary,
    attempts: asArray(o.attempts).map((a) => {
      const ao = asObj(a);
      return {
        id: asNum(ao.id),
        mission_id: asNum(ao.mission_id),
        station_id: asStr(ao.station_id),
        waypoint_id: asNumOrNull(ao.waypoint_id) ?? undefined,
        attempt_no: asNum(ao.attempt_no, 1),
        status: asStr(ao.status),
        robot_x: asNumOrNull(ao.robot_x) ?? undefined,
        robot_y: asNumOrNull(ao.robot_y) ?? undefined,
        robot_yaw_deg: asNumOrNull(ao.robot_yaw_deg) ?? undefined,
        started_at: ao.started_at ? asStr(ao.started_at) : undefined,
        finished_at: ao.finished_at ? asStr(ao.finished_at) : undefined,
        error_code: ao.error_code ? asStr(ao.error_code) : null,
        error_message: ao.error_message ? asStr(ao.error_message) : null,
      };
    }),
  };
}

export function normalizeRoute(raw: unknown): RouteItem {
  const o = asObj(raw);
  const wps = asArray(o.waypoints).map((w, idx): RouteWaypoint => {
    const wo = asObj(w);
    const stationId = asStr(wo.station_id);
    let expected: string[] = [`${stationId}T`, `${stationId}G`, `${stationId}H`, `${stationId}C`];
    if (Array.isArray(wo.expected_instruments)) {
      expected = wo.expected_instruments.map((s) => asStr(s));
    } else if (typeof wo.expected_instruments_json === 'string') {
      try {
        const parsed = JSON.parse(wo.expected_instruments_json);
        if (Array.isArray(parsed)) expected = parsed.map((s) => asStr(s));
      } catch {
        // fallback kept
      }
    }
    return {
      id: asNumOrNull(wo.id) ?? undefined,
      route_id: asNumOrNull(wo.route_id) ?? undefined,
      station_id: stationId,
      order_index: asNum(wo.order_index, idx),
      x: asNum(wo.x),
      y: asNum(wo.y),
      yaw_deg: asNum(wo.yaw_deg),
      camera_pitch_deg: asNum(wo.camera_pitch_deg, 0),
      camera_yaw_deg: asNum(wo.camera_yaw_deg, 0),
      expected_instruments: expected,
      max_retries: asNum(wo.max_retries, 2),
      settle_time_s: asNum(wo.settle_time_s, 0.5),
      enabled: asBool(wo.enabled, true),
    };
  });
  wps.sort((a, b) => a.order_index - b.order_index);

  return {
    id: asNum(o.id, 1),
    map_id: asNumOrNull(o.map_id) ?? undefined,
    name: asStr(o.name, 'Полный маршрут ЦЕХ-2 (16 станций)'),
    description: o.description ? asStr(o.description) : undefined,
    is_default: asBool(o.is_default, true),
    created_by: o.created_by ? asStr(o.created_by) : undefined,
    created_at: o.created_at ? asStr(o.created_at) : undefined,
    updated_at: o.updated_at ? asStr(o.updated_at) : undefined,
    waypoints: wps,
  };
}

export function normalizeThresholds(raw: unknown): ThresholdConfig[] {
  const list = asArray(raw, ['thresholds', 'items']);
  if (list.length === 0) return DEFAULT_THRESHOLDS;
  return list.map((item) => {
    const o = asObj(item);
    const type = asStr(o.instrument_type ?? o.kind);
    const def = DEFAULT_THRESHOLDS.find((d) => d.instrument_type === type) ?? DEFAULT_THRESHOLDS[0];
    return {
      instrument_type: type || def.instrument_type,
      unit: asStr(o.unit, def.unit),
      norm_min: asNum(o.norm_min, def.norm_min),
      norm_max: asNum(o.norm_max, def.norm_max),
      warn_min: asNum(o.warn_min, def.warn_min),
      warn_max: asNum(o.warn_max, def.warn_max),
      alarm_low: asNum(o.alarm_low, def.alarm_low),
      alarm_high: asNum(o.alarm_high, def.alarm_high),
      updated_at: o.updated_at ? asStr(o.updated_at) : undefined,
      updated_by: o.updated_by ? asStr(o.updated_by) : undefined,
    };
  });
}

export function normalizeInstrumentHistory(raw: unknown): InstrumentHistoryData {
  const o = asObj(raw);
  const inst = normalizeInstrumentSummary(o.instrument ?? o);
  const zone = (asStr(asObj(o.instrument).zone ?? o.zone, inferZoneFromStationId(inst.station_id)) as ZoneCode);
  const rawTh = o.thresholds ?? o.threshold;
  const thObj = rawTh && typeof rawTh === 'object' ? normalizeThresholds([rawTh])[0] : null;
  const measurements = asArray(o.measurements ?? o.history ?? o.items).map(normalizeMeasurement);
  measurements.sort((a, b) => new Date(a.measured_at).getTime() - new Date(b.measured_at).getTime());

  const transitions = asArray(o.status_transitions).map((t) => {
    const to = asObj(t);
    return {
      measured_at: asStr(to.measured_at),
      from_status: to.from_status ? asStr(to.from_status) : null,
      to_status: asStr(to.to_status, 'normal') as ThresholdStatus,
      value: asNumOrNull(to.value),
      mission_id: asNum(to.mission_id),
    };
  });

  return {
    instrument: {
      ...inst,
      zone,
      zone_label: getZoneLabelRu(zone, asStr(asObj(o.instrument).zone_label)),
    },
    thresholds: thObj,
    measurements,
    status_transitions: transitions.length > 0 ? transitions : undefined,
  };
}

export function normalizeMissionReport(raw: unknown): MissionExecutionReport {
  const o = asObj(raw);
  const m = asObj(o.mission);
  const status = asStr(o.status ?? m.status, 'completed_success') as MissionState;
  const meta = MISSION_STATE_META[status] ?? MISSION_STATE_META.completed_success;
  const counters = asObj(o.counters ?? o.stats ?? o.metrics);
  const errSub = asObj(o.errors_by_subsystem ?? o.errors);

  const mapErrs = (arr: unknown) =>
    asArray(arr).map((e) => {
      if (typeof e === 'string') return { code: 'ERR', message: e };
      const eo = asObj(e);
      return {
        code: asStr(eo.code, 'ERR'),
        message: asStr(eo.message ?? eo.error_message),
        station_id: eo.station_id ? asStr(eo.station_id) : null,
        created_at: eo.created_at ? asStr(eo.created_at) : undefined,
      };
    });

  return {
    mission_id: asNum(o.mission_id ?? m.id),
    mission_name: asStr(o.mission_name ?? m.name, `Миссия #${asNum(o.mission_id ?? m.id)}`),
    route_name: asStr(o.route_name ?? asObj(o.route).name, 'Основной маршрут ЦЕХ-2 (16 станций)'),
    status,
    status_ru: asStr(o.status_ru ?? m.status_ru, meta.ru),
    adapter_mode: asStr(o.adapter_mode ?? m.adapter_mode, 'mock'),
    scenario_name: (o.scenario_name ?? m.scenario_name) ? asStr(o.scenario_name ?? m.scenario_name) : null,
    started_by: asStr(o.started_by ?? m.started_by, 'operator'),
    started_at: (o.started_at ?? m.started_at) ? asStr(o.started_at ?? m.started_at) : null,
    finished_at: (o.finished_at ?? m.finished_at) ? asStr(o.finished_at ?? m.finished_at) : null,
    duration_s: asNumOrNull(o.duration_s),
    visited_stations: asArray<string>(o.visited_stations ?? o.completed_stations_list).map(String),
    skipped_stations: asArray<string>(o.skipped_stations ?? o.skipped_stations_list).map(String),
    unreachable_stations: asArray<string>(o.unreachable_stations ?? o.unreachable_stations_list).map(String),
    counters: {
      stops: asNum(counters.stops ?? o.stops_count, 0),
      reroutes: asNum(counters.reroutes ?? o.reroutes_count, 0),
      interventions: asNum(counters.interventions ?? o.interventions_count, 0),
      retries: asNum(counters.retries ?? o.retries_count, 0),
      charging_cycles: asNum(counters.charging_cycles ?? o.charging_cycles_count, 0),
      outbox_buffered: asNum(counters.outbox_buffered ?? o.outbox_buffered_count, 0),
    },
    errors_by_subsystem: {
      navigation: mapErrs(errSub.navigation ?? errSub.nav),
      cv: mapErrs(errSub.cv ?? errSub.vision),
      database: mapErrs(errSub.database ?? errSub.db),
      comms: mapErrs(errSub.comms ?? errSub.network),
    },
  };
}

function normalizeInspectionRow(raw: unknown): InspectionReportRow {
  const o = asObj(raw);
  const stationId = asStr(o.station_id);
  const instId = asStr(o.instrument_id);
  const zone = (asStr(o.zone, inferZoneFromStationId(stationId)) as ZoneCode);
  const instType = inferInstrumentType(instId, o.instrument_type ?? o.kind);
  const delta = asNumOrNull(o.delta);
  let trend: InspectionReportRow['trend'] = 'unknown';
  const rawTrend = asStr(o.trend).toLowerCase();
  if (rawTrend === 'up' || rawTrend === 'down' || rawTrend === 'flat') {
    trend = rawTrend;
  } else if (delta !== null) {
    trend = Math.abs(delta) < 0.05 ? 'flat' : delta > 0 ? 'up' : 'down';
  }

  return {
    measurement_id: asNumOrNull(o.measurement_id ?? o.id) ?? undefined,
    station_id: stationId,
    zone,
    zone_label: getZoneLabelRu(zone, o.zone_label ? asStr(o.zone_label) : undefined),
    instrument_id: instId,
    instrument_type: instType,
    recognized_value: asNumOrNull(o.recognized_value ?? o.value),
    truth_value: asNumOrNull(o.truth_value),
    previous_value: asNumOrNull(o.previous_value),
    delta,
    trend,
    unit: asStr(o.unit, instType === 'temperature' ? '°C' : instType === 'gas' ? '% LEL' : instType === 'humidity' ? '% RH' : 'ppm'),
    confidence: asNumOrNull(o.confidence),
    read_status: asStr(o.read_status, 'ok') as ReadStatus,
    threshold_status: asStr(o.threshold_status, 'normal') as ThresholdStatus,
    error_text: o.error_text ?? o.error ? asStr(o.error_text ?? o.error) : null,
    operator_review_status: asStr(o.operator_review_status, 'pending') as ReviewStatus,
    operator_note: o.operator_note ? asStr(o.operator_note) : null,
    raw_image_url: o.raw_image_url ? asStr(o.raw_image_url) : null,
    annotated_image_url: o.annotated_image_url ? asStr(o.annotated_image_url) : null,
    measured_at: o.measured_at ? asStr(o.measured_at) : undefined,
  };
}

export function normalizeInspectionReport(raw: unknown): InspectionReport {
  const o = asObj(raw);
  const m = asObj(o.mission);
  const itemsRaw = asArray(o.items ?? o.measurements ?? o.readings ?? o.instruments);
  const items = itemsRaw.map(normalizeInspectionRow);
  const deviationsRaw = asArray(o.deviations);
  const unreadableRaw = asArray(o.unreadable);
  const deviations =
    deviationsRaw.length > 0
      ? deviationsRaw.map(normalizeInspectionRow)
      : items.filter((r) => r.threshold_status === 'warning' || r.threshold_status === 'alarm');
  const unreadable =
    unreadableRaw.length > 0
      ? unreadableRaw.map(normalizeInspectionRow)
      : items.filter((r) => r.threshold_status === 'unreadable' || r.read_status !== 'ok');

  const s = asObj(o.summary ?? o.kpi);
  const normalCount = items.filter((r) => r.threshold_status === 'normal').length;
  const warnCount = items.filter((r) => r.threshold_status === 'warning').length;
  const alarmCount = items.filter((r) => r.threshold_status === 'alarm').length;
  const unreadCount = items.filter((r) => r.threshold_status === 'unreadable').length;

  return {
    mission_id: asNum(o.mission_id ?? m.id),
    mission_name: asStr(o.mission_name ?? m.name, `Миссия #${asNum(o.mission_id ?? m.id)}`),
    previous_mission_id: asNumOrNull(o.previous_mission_id),
    previous_mission_name: o.previous_mission_name ? asStr(o.previous_mission_name) : null,
    generated_at: o.generated_at ? asStr(o.generated_at) : undefined,
    summary: {
      total: asNum(s.total, items.length),
      normal: asNum(s.normal, normalCount),
      warning: asNum(s.warning, warnCount),
      alarm: asNum(s.alarm, alarmCount),
      unreadable: asNum(s.unreadable, unreadCount),
      confirmed: asNum(s.confirmed, items.filter((r) => r.operator_review_status === 'confirmed').length),
      flagged: asNum(s.flagged, items.filter((r) => r.operator_review_status === 'flagged').length),
      avg_confidence: asNumOrNull(s.avg_confidence),
    },
    deviations,
    unreadable,
    items,
  };
}

export function normalizeSettings(raw: unknown): SystemSettings {
  const o = asObj(raw);
  const flat: AnyObj = o.settings && typeof o.settings === 'object' ? asObj(o.settings) : o;
  return {
    ...flat,
    max_capture_retries: asNum(flat.max_capture_retries, 2),
    max_localization_retries: asNum(flat.max_localization_retries, 3),
    battery_return_pct: asNum(flat.battery_return_pct, 20),
    battery_resume_pct: asNum(flat.battery_resume_pct, 85),
    battery_discharge_pct_per_min: asNum(flat.battery_discharge_pct_per_min, 2.5),
    battery_charge_pct_per_min: asNum(flat.battery_charge_pct_per_min, 15.0),
    obstacle_stop_distance_m: asNum(flat.obstacle_stop_distance_m, 1.0),
    obstacle_wait_limit_s: asNum(flat.obstacle_wait_limit_s, 10.0),
    isaac_host: asStr(flat.isaac_host, '127.0.0.1'),
    isaac_port: asNum(flat.isaac_port, 8227),
    ros2_domain_id: asNum(flat.ros2_domain_id, 45),
    real_go2_ip: asStr(flat.real_go2_ip, '192.168.123.161'),
    real_go2_interface: asStr(flat.real_go2_interface, 'eth0'),
    real_go2_max_vx: asNum(flat.real_go2_max_vx, 0.6),
    real_go2_max_wz: asNum(flat.real_go2_max_wz, 0.8),
  };
}

export function normalizeDemoScenarios(raw: unknown): DemoScenario[] {
  const arr = asArray(raw, ['scenarios', 'items']);
  if (arr.length === 0) return FALLBACK_DEMO_SCENARIOS;
  return arr.map((item) => {
    const o = asObj(item);
    return {
      id: asStr(o.id),
      title: asStr(o.title),
      subtitle: asStr(o.subtitle),
      category: asStr(o.category, 'Демонстрация'),
      expected_behavior: asStr(o.expected_behavior),
    };
  });
}

export function unwrapList<T>(raw: unknown, keys: string[], mapper: (item: unknown) => T): T[] {
  return asArray(raw, keys).map(mapper);
}
