export type NavView =
  | 'overview'
  | 'map'
  | 'editor'
  | 'mission'
  | 'results'
  | 'history'
  | 'reports'
  | 'settings';

export type AdapterMode = 'mock' | 'isaac' | 'real_go2_edu';
export type SimMode = 'realistic' | 'normal' | 'warning' | 'alarm' | 'mixed' | 'drift';
export type UiSimMode = 'realistic' | 'normal';

export type MissionState =
  | 'created'
  | 'awaiting_manual_start'
  | 'preparing'
  | 'running'
  | 'paused'
  | 'waiting_for_clear_path'
  | 'intervention_required'
  | 'returning_to_charge'
  | 'charging'
  | 'resuming_unfinished'
  | 'cancelled'
  | 'completed_with_warnings'
  | 'completed_success'
  | 'completed_with_error';

export type ThresholdStatus = 'normal' | 'warning' | 'alarm' | 'unreadable';
export type ReadStatus = 'ok' | 'unreadable' | 'not_found' | 'error';
export type ReviewStatus = 'pending' | 'confirmed' | 'flagged';
export type ZoneCode = 'receiving' | 'electrical' | 'water' | 'air';
export type InstrumentType = 'temperature' | 'gas' | 'humidity' | 'carbon_dioxide' | string;
export type SeverityLevel = 'info' | 'warning' | 'error' | 'critical';

export interface UserInfo {
  id: number;
  username: string;
  display_name: string;
  role: 'operator' | 'admin';
  is_active?: boolean;
  created_at?: string;
}

export interface IsaacAnomalyItem {
  station: string;
  station_id: string;
  zone?: string;
  instrument_id: string;
  instrument_type: string;
  value: number;
  unit: string;
  status: 'warning' | 'alarm' | string;
}

export interface IsaacWorkerState {
  running: boolean;
  loop: boolean;
  hold_s: number;
  isaac_synced: boolean;
  mode: 'isaac' | 'mock' | string;
  phase?: string | null;
  clip?: string | null;
  position?: number[] | null;
  updated_at?: string | null;
}

export interface IsaacSyncSnapshot {
  ts?: string;
  sim_mode: SimMode | string;
  seed: number;
  run_index: number;
  isaac_synced: boolean;
  mode: 'isaac' | 'mock' | string;
  updated_count: number;
  anomalies_count: number;
  anomalies: IsaacAnomalyItem[];
  detail: string;
}

export interface IsaacSyncResponse {
  ok: boolean;
  isaac_synced: boolean;
  mode: 'isaac' | 'mock' | string;
  sim_mode: SimMode | string;
  seed: number;
  run_index: number;
  updated_count: number;
  anomalies: IsaacAnomalyItem[];
  detail: string;
}

export interface IsaacWorkerResponse {
  ok: boolean;
  action: 'start' | 'stop';
  running: boolean;
  isaac_synced: boolean;
  mode: 'isaac' | 'mock' | string;
  loop: boolean;
  hold_s: number;
  phase?: string | null;
  clip?: string | null;
  position?: number[] | null;
  detail: string;
}

export interface IsaacLaunchResponse {
  ok: boolean;
  already_running: boolean;
  launching: boolean;
  message: string;
}

export interface IsaacLiveStatus {
  connected: boolean;
  ready?: boolean;
  playing?: boolean;
  launching?: boolean;
  direct_walk_ready?: boolean;
  camera_http_port?: number;
  walk_status?: string;
  user_pinned_mock?: boolean;
  auto_switched?: boolean;
  host: string;
  port: number;
  scene: string;
  active_mode: AdapterMode;
  worker: IsaacWorkerState;
  last_sync: IsaacSyncSnapshot | null;
}

export interface SystemStatus {
  backend: { ok: boolean; version: string };
  cv: { ok: boolean; engine: string; avg_ms: number };
  isaac_sim: {
    connected: boolean;
    ready?: boolean;
    playing?: boolean;
    launching?: boolean;
    direct_walk_ready?: boolean;
    camera_http_port?: number;
    walk_status?: string;
    user_pinned_mock?: boolean;
    auto_switched?: boolean;
    host: string;
    port: number;
    scene: string;
    message?: string;
    worker?: IsaacWorkerState;
    last_sync?: IsaacSyncSnapshot | null;
  };
  ros2_nav2: {
    wsl_available: boolean;
    relay_running: boolean;
    nav2_running: boolean;
    domain_wsl: number;
    message?: string;
  };
  active_mode: AdapterMode;
  robot_connected: boolean;
  ui_link_up: boolean;
  outbox_pending: number;
  db_ok: boolean;
  active_user: UserInfo;
}

export interface MapZone {
  code: ZoneCode;
  label: string;
  label_ru: string;
  bounds: [number, number, number, number]; // [xmin, xmax, ymin, ymax]
}

export interface MapObstacle {
  id: string;
  label?: string;
  kind?: 'wall' | 'equipment' | 'rack' | 'dock' | 'guard';
  x: number;
  y: number;
  w: number;
  h: number;
}

export interface StationInstrumentSummary {
  id: string;
  station_id: string;
  kind: InstrumentType;
  display_kind: 'analog' | 'digital' | string;
  unit: string;
  required: boolean;
  scale_min?: number | null;
  scale_max?: number | null;
  latest_value?: number | null;
  latest_truth_value?: number | null;
  latest_threshold_status?: ThresholdStatus | null;
  latest_read_status?: ReadStatus | null;
  latest_confidence?: number | null;
  latest_measured_at?: string | null;
  latest_raw_image_url?: string | null;
  latest_annotated_image_url?: string | null;
  latest_error_text?: string | null;
}

export interface Station {
  id: string;
  site_id?: string;
  zone: ZoneCode;
  zone_label: string;
  mount: string;
  tag_id: number;
  face_x: number;
  face_y: number;
  face_z?: number;
  stop_x: number;
  stop_y: number;
  stop_yaw_deg: number;
  approach_x?: number;
  approach_y?: number;
  status?: ThresholdStatus | 'idle' | 'unreachable';
  latest_raw_image_url?: string | null;
  latest_annotated_image_url?: string | null;
  latest_captured_at?: string | null;
  instruments: StationInstrumentSummary[];
}

export interface FactoryMapData {
  site_id: string;
  name: string;
  bounds: [number, number, number, number]; // [-17, 17, -11, 11]
  zones: MapZone[];
  dock_xy: [number, number];
  obstacles: MapObstacle[];
  routes: {
    primary: [number, number][];
    bypass: [number, number][];
  };
  slam_image_url?: string | null;
  slam_meta?: {
    resolution_m: number;
    origin_x: number;
    origin_y: number;
    width_px: number;
    height_px: number;
  } | null;
  stations: Station[];
}

export interface RouteWaypoint {
  id?: number;
  route_id?: number;
  station_id: string;
  order_index: number;
  x: number;
  y: number;
  yaw_deg: number;
  camera_pitch_deg: number;
  camera_yaw_deg: number;
  expected_instruments: string[];
  max_retries: number;
  settle_time_s: number;
  enabled: boolean;
}

export interface RouteItem {
  id: number;
  map_id?: number;
  name: string;
  description?: string;
  is_default?: boolean;
  created_by?: string;
  created_at?: string;
  updated_at?: string;
  waypoints: RouteWaypoint[];
}

export interface StationReadingSnapshot {
  station_id: string;
  instrument_id: string;
  instrument_type: InstrumentType;
  display_kind?: string;
  value: number | null;
  truth_value?: number | null;
  unit: string;
  confidence: number | null;
  read_status: ReadStatus;
  threshold_status: ThresholdStatus;
  error?: string | null;
  bbox?: number[] | null;
}

export interface LastStationAnalysis {
  station_id: string;
  captured_at: string;
  raw_image_url?: string | null;
  annotated_image_url?: string | null;
  readings: StationReadingSnapshot[];
}

export interface TelemetryFrame {
  ts: string;
  mission_id: number | null;
  mission_seed?: number | null;
  mission_sim_mode?: SimMode | null;
  mission_state: MissionState | 'idle';
  mission_state_ru: string;
  progress: {
    completed: number;
    total: number;
    current_station_id: string | null;
    current_step: string | null;
    completed_station_ids?: string[];
    unreachable_station_ids?: string[];
    skipped_station_ids?: string[];
  };
  robot: {
    x: number;
    y: number;
    yaw_deg: number;
    vx: number;
    vy: number;
    wz: number;
    connected: boolean;
    localization_ok: boolean;
    localization_cov: number;
    manual_mode: boolean;
  };
  battery: {
    pct: number;
    charging: boolean;
    docked: boolean;
    voltage_v: number;
    remaining_min: number;
    dock_xy: [number, number];
  };
  safety: {
    estop_active: boolean;
    obstacle_detected: boolean;
    obstacle_distance_m: number | null;
    obstacle_wait_elapsed_s: number;
    obstacle_wait_limit_s: number;
    obstacle_xy: [number, number] | null;
    rerouting: boolean;
  };
  comms: {
    ui_link_up: boolean;
    outbox_pending: number;
  };
  lidar_points: [number, number][];
  active_path: [number, number][];
  last_station_analysis: LastStationAnalysis | null;
}

export interface MissionAttempt {
  id: number;
  mission_id: number;
  station_id: string;
  waypoint_id?: number;
  attempt_no: number;
  status: string;
  robot_x?: number;
  robot_y?: number;
  robot_yaw_deg?: number;
  started_at?: string;
  finished_at?: string;
  error_code?: string | null;
  error_message?: string | null;
}

export interface MissionSummary {
  id: number;
  route_id: number;
  name: string;
  status: MissionState;
  status_ru?: string;
  adapter_mode?: AdapterMode;
  scenario_name?: string | null;
  sim_mode?: SimMode | null;
  seed?: number | null;
  started_by?: string;
  created_at: string;
  started_at?: string | null;
  finished_at?: string | null;
  current_waypoint_index?: number;
  completed_stations: number;
  skipped_stations: number;
  unreachable_stations: number;
  total_stations?: number;
  summary?: Record<string, unknown>;
  attempts?: MissionAttempt[];
}

export interface Measurement {
  id: number;
  client_event_id?: string;
  mission_id: number;
  route_id?: number;
  waypoint_id?: number;
  station_id: string;
  zone?: ZoneCode;
  zone_label?: string;
  instrument_id: string;
  instrument_type: InstrumentType;
  recognized_value: number | null;
  truth_value: number | null;
  unit: string;
  measured_at: string;
  robot_x?: number | null;
  robot_y?: number | null;
  robot_yaw_deg?: number | null;
  confidence: number | null;
  abs_error: number | null;
  read_status: ReadStatus;
  threshold_status: ThresholdStatus;
  bbox?: number[] | null;
  image_id?: number | null;
  raw_image_url?: string | null;
  annotated_image_url?: string | null;
  attempt_no: number;
  error_text?: string | null;
  operator_review_status: ReviewStatus;
  operator_note?: string | null;
  reviewed_by?: string | null;
  reviewed_at?: string | null;
}

export interface SystemEvent {
  id: number;
  client_event_id?: string;
  mission_id: number | null;
  station_id: string | null;
  category: string;
  severity: SeverityLevel;
  code: string;
  message: string;
  payload?: Record<string, unknown>;
  actor: string;
  created_at: string;
}

export interface ThresholdConfig {
  instrument_type: InstrumentType;
  unit: string;
  norm_min: number;
  norm_max: number;
  warn_min: number;
  warn_max: number;
  alarm_low: number;
  alarm_high: number;
  updated_at?: string;
  updated_by?: string;
}

export interface InstrumentHistoryData {
  instrument: StationInstrumentSummary & { zone?: ZoneCode; zone_label?: string };
  thresholds: ThresholdConfig | null;
  measurements: Measurement[];
  status_transitions?: Array<{
    measured_at: string;
    from_status: string | null;
    to_status: ThresholdStatus;
    value: number | null;
    mission_id: number;
  }>;
}

export interface MissionExecutionReport {
  mission_id: number;
  mission_name: string;
  route_name: string;
  status: MissionState;
  status_ru: string;
  adapter_mode: string;
  scenario_name?: string | null;
  started_by?: string;
  started_at?: string | null;
  finished_at?: string | null;
  duration_s?: number | null;
  visited_stations: string[];
  skipped_stations: string[];
  unreachable_stations: string[];
  counters: {
    stops: number;
    reroutes: number;
    interventions: number;
    retries: number;
    charging_cycles: number;
    outbox_buffered: number;
  };
  errors_by_subsystem: {
    navigation: Array<{ code: string; message: string; station_id?: string | null; created_at?: string }>;
    cv: Array<{ code: string; message: string; station_id?: string | null; created_at?: string }>;
    database: Array<{ code: string; message: string; station_id?: string | null; created_at?: string }>;
    comms: Array<{ code: string; message: string; station_id?: string | null; created_at?: string }>;
  };
}

export interface InspectionReportRow {
  measurement_id?: number;
  station_id: string;
  zone?: ZoneCode;
  zone_label: string;
  instrument_id: string;
  instrument_type: InstrumentType;
  recognized_value: number | null;
  truth_value?: number | null;
  previous_value: number | null;
  delta: number | null;
  trend: 'up' | 'down' | 'flat' | 'unknown';
  unit: string;
  confidence: number | null;
  read_status: ReadStatus;
  threshold_status: ThresholdStatus;
  error_text?: string | null;
  operator_review_status: ReviewStatus;
  operator_note?: string | null;
  raw_image_url?: string | null;
  annotated_image_url?: string | null;
  measured_at?: string;
}

export interface InspectionReport {
  mission_id: number;
  mission_name: string;
  previous_mission_id?: number | null;
  previous_mission_name?: string | null;
  generated_at?: string;
  summary: {
    total: number;
    normal: number;
    warning: number;
    alarm: number;
    unreadable: number;
    confirmed: number;
    flagged: number;
    avg_confidence?: number | null;
  };
  deviations: InspectionReportRow[];
  unreadable: InspectionReportRow[];
  items: InspectionReportRow[];
}

export interface SystemSettings {
  max_capture_retries: number;
  max_localization_retries: number;
  battery_return_pct: number;
  battery_resume_pct: number;
  battery_discharge_pct_per_min: number;
  battery_charge_pct_per_min: number;
  obstacle_stop_distance_m: number;
  obstacle_wait_limit_s: number;
  isaac_host: string;
  isaac_port: number;
  ros2_domain_id: number;
  real_go2_ip: string;
  real_go2_interface: string;
  real_go2_max_vx: number;
  real_go2_max_wz: number;
  [key: string]: unknown;
}

export interface DemoScenario {
  id: string;
  title: string;
  subtitle: string;
  category: string;
  expected_behavior: string;
}

export interface LightboxImage {
  title: string;
  subtitle?: string;
  rawUrl?: string | null;
  annotatedUrl?: string | null;
  initialMode?: 'annotated' | 'raw';
  metadata?: Array<{ label: string; value: string }>;
}

export interface ToastMessage {
  id: string;
  type: 'info' | 'success' | 'warning' | 'error';
  title: string;
  detail?: string;
}
