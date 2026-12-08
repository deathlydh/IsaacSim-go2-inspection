import type {
  AdapterMode,
  DemoScenario,
  FactoryMapData,
  InstrumentType,
  MapObstacle,
  MapZone,
  MissionState,
  ReviewStatus,
  Station,
  ThresholdConfig,
  ThresholdStatus,
  ZoneCode,
} from '../types/api';

export const MISSION_STATE_META: Record<
  MissionState | 'idle',
  {
    ru: string;
    tone: 'slate' | 'cyan' | 'emerald' | 'amber' | 'crimson' | 'violet';
    pulsing: boolean;
    terminal: boolean;
  }
> = {
  idle: { ru: 'Дежурный режим', tone: 'slate', pulsing: false, terminal: false },
  created: { ru: 'Создана', tone: 'slate', pulsing: false, terminal: false },
  awaiting_manual_start: { ru: 'Ожидает ручного запуска', tone: 'amber', pulsing: true, terminal: false },
  preparing: { ru: 'Подготовка', tone: 'cyan', pulsing: true, terminal: false },
  running: { ru: 'Выполняется', tone: 'cyan', pulsing: true, terminal: false },
  paused: { ru: 'Приостановлена', tone: 'amber', pulsing: false, terminal: false },
  waiting_for_clear_path: { ru: 'Ожидает освобождения пути', tone: 'amber', pulsing: true, terminal: false },
  intervention_required: { ru: 'Требуется вмешательство', tone: 'crimson', pulsing: true, terminal: false },
  returning_to_charge: { ru: 'Возвращается на зарядку', tone: 'violet', pulsing: true, terminal: false },
  charging: { ru: 'Заряжается', tone: 'emerald', pulsing: true, terminal: false },
  resuming_unfinished: { ru: 'Возобновляет незавершённую миссию', tone: 'cyan', pulsing: true, terminal: false },
  cancelled: { ru: 'Отменена', tone: 'slate', pulsing: false, terminal: true },
  completed_with_warnings: { ru: 'Завершена с замечаниями', tone: 'amber', pulsing: false, terminal: true },
  completed_success: { ru: 'Завершена успешно', tone: 'emerald', pulsing: false, terminal: true },
  completed_with_error: { ru: 'Завершена с ошибкой', tone: 'crimson', pulsing: false, terminal: true },
};

export const ZONE_META: Record<ZoneCode, { ru: string; short: string; color: string; bg: string }> = {
  receiving: { ru: 'Приёмка', short: 'Приёмка', color: '#38BDF8', bg: 'rgba(56, 189, 248, 0.08)' },
  electrical: { ru: 'Электрощитовая', short: 'Электрощитовая', color: '#F59E0B', bg: 'rgba(245, 158, 11, 0.08)' },
  water: { ru: 'Водоподготовка', short: 'Водоподготовка', color: '#06B6D4', bg: 'rgba(6, 182, 212, 0.09)' },
  air: { ru: 'Вентиляция и воздух', short: 'Вентиляция', color: '#10B981', bg: 'rgba(16, 185, 129, 0.08)' },
};

export const INSTRUMENT_TYPE_META: Record<
  string,
  { ru: string; short: string; unit: string; displayKind: 'analog' | 'digital'; decimals: number }
> = {
  temperature: { ru: 'Температура', short: 'Темп.', unit: '°C', displayKind: 'analog', decimals: 1 },
  gas: { ru: 'Газ (CH₄)', short: 'Газ', unit: '% LEL', displayKind: 'digital', decimals: 1 },
  humidity: { ru: 'Влажность', short: 'Влажн.', unit: '% RH', displayKind: 'digital', decimals: 1 },
  carbon_dioxide: { ru: 'CO₂', short: 'CO₂', unit: 'ppm', displayKind: 'digital', decimals: 0 },
  platform_weight: { ru: 'Весы платформы', short: 'Весы', unit: 'кг', displayKind: 'digital', decimals: 1 },
  current: { ru: 'Ток линии', short: 'Ток', unit: 'А', displayKind: 'analog', decimals: 1 },
  voltage_frequency: { ru: 'Напряжение и частота', short: 'Сеть', unit: 'В / Гц', displayKind: 'digital', decimals: 1 },
  discharge_pressure: { ru: 'Давление нагнетания', short: 'Давл.', unit: 'бар', displayKind: 'analog', decimals: 1 },
  suction_vacuum: { ru: 'Вакуум всасывания', short: 'Вакуум', unit: 'кПа', displayKind: 'analog', decimals: 1 },
  flow: { ru: 'Расход', short: 'Расход', unit: 'м³/ч', displayKind: 'digital', decimals: 1 },
  tank_level: { ru: 'Уровень бака', short: 'Уровень', unit: '%', displayKind: 'analog', decimals: 0 },
  filter_differential_pressure: { ru: 'Перепад фильтра', short: 'Перепад', unit: 'Па', displayKind: 'analog', decimals: 0 },
};

export const THRESHOLD_META: Record<
  ThresholdStatus,
  { ru: string; color: string; badgeClass: string }
> = {
  normal: {
    ru: 'Норма',
    color: '#10B981',
    badgeClass: 'bg-emerald-500/15 text-emerald-300 border-emerald-500/30',
  },
  warning: {
    ru: 'Предупреждение',
    color: '#F59E0B',
    badgeClass: 'bg-amber-500/15 text-amber-300 border-amber-500/35',
  },
  alarm: {
    ru: 'Авария',
    color: '#EF4444',
    badgeClass: 'bg-red-500/20 text-red-300 border-red-500/40',
  },
  unreadable: {
    ru: 'Не прочитано',
    color: '#94A3B8',
    badgeClass: 'bg-slate-500/15 text-slate-300 border-slate-500/30',
  },
};

export const REVIEW_STATUS_META: Record<
  ReviewStatus,
  { ru: string; badgeClass: string }
> = {
  pending: { ru: 'Ожидает проверки', badgeClass: 'bg-slate-500/15 text-slate-300 border-slate-500/30' },
  confirmed: { ru: 'Подтверждено', badgeClass: 'bg-emerald-500/15 text-emerald-300 border-emerald-500/30' },
  flagged: { ru: 'Замечание', badgeClass: 'bg-amber-500/15 text-amber-300 border-amber-500/35' },
};

export const ADAPTER_MODE_META: Record<AdapterMode, { ru: string; short: string; desc: string }> = {
  mock: {
    ru: 'Автономный стенд',
    short: 'Стенд (Mock)',
    desc: 'Встроенная кинематика Factory V2, синтетический LiDAR, реальный CV-конвейер и симулятор щитов.',
  },
  isaac: {
    ru: 'Isaac Sim 6.1 (3D)',
    short: 'Isaac Sim 3D',
    desc: 'Прямое подключение к NVIDIA Isaac Sim 6.1 (8227): физическая походка robot_lab, 360° PhysX LiDAR и живая 3D PTZ-камера (ROS 2 Nav2 опционально).',
  },
  real_go2_edu: {
    ru: 'Go2 EDU (перспектива)',
    short: 'Go2 EDU',
    desc: 'Sim-to-Real адаптер Unitree Go2 EDU SDK2 (SportClient, BMS, LiDAR, независимый watchdog).',
  },
};

export const CV_ERROR_RU: Record<string, string> = {
  glare: 'Сильный блик на стекле/экране',
  occluded: 'Прибор перекрыт препятствием',
  blur: 'Смазывание изображения',
  display_defect: 'Дефект сегментов экрана',
  instrument_missing: 'Прибор снят / отсутствует',
  missing: 'Прибор снят / отсутствует',
  low_confidence: 'Низкая уверенность CV',
  digit_ambiguous: 'Неоднозначное распознавание цифр',
  panel_not_found: 'Щит станции не обнаружен',
  needle_not_found: 'Стрелка манометра не обнаружена',
  not_found: 'Прибор не найден',
  unreadable: 'Не удалось достоверно прочитать',
};

export const STEP_RU: Record<string, string> = {
  idle: 'Ожидание команды',
  preparing: 'Проверка готовности подсистем',
  navigating: 'Движение к контрольной точке',
  approaching: 'Выход в позу съёмки',
  settling: 'Стабилизация камеры перед съёмкой',
  capture_and_analyze: 'Съёмка и анализ CV-конвейером',
  retrying_capture: 'Повторная съёмка (Quality Gate)',
  saving: 'Сохранение результатов в БД',
  waiting_obstacle: 'Остановка перед препятствием (≥ 1.0 м)',
  rerouting: 'Перепланирование через южный обход',
  returning_to_dock: 'Возврат на зарядную станцию',
  docking: 'Стыковка с док-станцией',
  charging: 'Зарядка аккумулятора',
  localization_recovery: 'Восстановление локализации',
  completed: 'Обход завершён',
};

export const DEFAULT_THRESHOLDS: ThresholdConfig[] = [
  {
    instrument_type: 'temperature',
    unit: '°C',
    norm_min: 15,
    norm_max: 65,
    warn_min: 5,
    warn_max: 80,
    alarm_low: 5,
    alarm_high: 80,
  },
  {
    instrument_type: 'gas',
    unit: '% LEL',
    norm_min: 0,
    norm_max: 10,
    warn_min: 0,
    warn_max: 20,
    alarm_low: -1,
    alarm_high: 20,
  },
  {
    instrument_type: 'humidity',
    unit: '% RH',
    norm_min: 30,
    norm_max: 65,
    warn_min: 20,
    warn_max: 75,
    alarm_low: 20,
    alarm_high: 75,
  },
  {
    instrument_type: 'carbon_dioxide',
    unit: 'ppm',
    norm_min: 350,
    norm_max: 1000,
    warn_min: 300,
    warn_max: 1500,
    alarm_low: 250,
    alarm_high: 1500,
  },
];

export const FALLBACK_OBSTACLES: MapObstacle[] = [
  { id: 'receiving_divider', label: 'Перегородка', kind: 'wall', x: -9.5, y: -5.85, w: 0.3, h: 9.9 },
  { id: 'elec_west', label: 'Стена ЭЩ', kind: 'wall', x: -9.1, y: 5.9, w: 1.9, h: 0.3 },
  { id: 'elec_east', label: 'Стена ЭЩ', kind: 'wall', x: -2.68, y: 5.9, w: 4.44, h: 0.3 },
  { id: 'elec_end', label: 'Торцевая стена ЭЩ', kind: 'wall', x: -0.35, y: 8.3, w: 0.23, h: 5.1 },
  { id: 'guard_wall', label: 'Ограждение', kind: 'guard', x: 5.25, y: 5.82, w: 4.2, h: 0.26 },
  { id: 'water_skid', label: 'Насосный узел + бак TK-01', kind: 'equipment', x: 0.1, y: -0.525, w: 7.8, h: 3.85 },
  { id: 'dock_charger', label: 'Зарядный док GO2', kind: 'dock', x: -12.0, y: -10.0, w: 1.65, h: 0.65 },
  { id: 'rack_0', label: 'Стеллаж 1', kind: 'rack', x: -15.95, y: 3.35, w: 1.42, h: 2.3 },
  { id: 'rack_1', label: 'Стеллаж 2', kind: 'rack', x: -15.95, y: 6.18, w: 1.42, h: 2.3 },
  { id: 'rack_2', label: 'Стеллаж 3', kind: 'rack', x: -15.95, y: 9.15, w: 1.42, h: 2.3 },
  { id: 'service_rack_0', label: 'Сервис-стеллаж', kind: 'rack', x: -7.0, y: -8.6, w: 1.95, h: 1.24 },
  { id: 'service_rack_1', label: 'Сервис-стеллаж', kind: 'rack', x: -4.52, y: -8.6, w: 1.95, h: 1.24 },
  { id: 'mcc_lineup', label: 'Шкафы MCC-1..4', kind: 'equipment', x: -5.2, y: 10.1, w: 9.0, h: 1.15 },
  { id: 'air_ahu', label: 'Вент. агрегаты / Компрессоры', kind: 'equipment', x: 16.2, y: 0.6, w: 1.2, h: 13.4 },
];

export const FALLBACK_ZONES: MapZone[] = [
  { code: 'receiving', label: 'RECEIVING', label_ru: 'Приёмка', bounds: [-17, -9.65, -11, 1.8] },
  { code: 'electrical', label: 'ELECTRICAL', label_ru: 'Электрощитовая', bounds: [-10, -0.8, 5.8, 11] },
  { code: 'water', label: 'WATER TREATMENT', label_ru: 'Водоподготовка', bounds: [-3.8, 4.0, -2.45, 1.4] },
  { code: 'air', label: 'AIR SYSTEMS', label_ru: 'Вентиляция и воздух', bounds: [10.3, 17, -8.5, 8.7] },
];

const RAW_STATIONS_SPEC: Array<[string, number, ZoneCode, string, [number, number], [number, number], number]> = [
  ['R01', 1, 'receiving', 'Стойка док-зоны', [-16.32, -8.3], [-14.14, -8.3], 180],
  ['R02', 2, 'receiving', 'Сервисный постамент приёмки', [-16.32, -5.4], [-14.14, -5.4], 180],
  ['R03', 3, 'receiving', 'Колонна стеллажного контроля', [-16.32, -2.5], [-14.14, -2.5], 180],
  ['R04', 4, 'receiving', 'Пост отгрузки', [-16.32, 0.04], [-14.14, 0.04], 180],
  ['E01', 5, 'electrical', 'Распредщит MCC-1', [-8.8, 9.27], [-8.8, 7.12], 90],
  ['E02', 6, 'electrical', 'Пульт управления MCC-2', [-6.5, 9.27], [-6.5, 7.12], 90],
  ['E03', 7, 'electrical', 'Распредщит MCC-3', [-3.9, 9.27], [-3.9, 7.12], 90],
  ['E04', 8, 'electrical', 'Сервисный щит MCC-4', [-1.55, 9.27], [-1.55, 7.12], 90],
  ['P01', 9, 'water', 'Мост КИП насоса A', [-2.85, 1.6], [-2.85, 3.78], -90],
  ['P02', 10, 'water', 'Коллектор нагнетания насоса A', [-0.85, 1.6], [-0.85, 3.78], -90],
  ['P03', 11, 'water', 'Мост КИП насоса B', [1.25, 1.6], [1.25, 3.78], -90],
  ['P04', 12, 'water', 'Возвратная линия бака TK-01', [3.25, 1.6], [3.25, 3.78], -90],
  ['V01', 13, 'air', 'Приточная стойка AHU', [15.43, 5.7], [13.25, 5.7], 0],
  ['V02', 14, 'air', 'Сервисный люк фильтрации', [15.43, 2.4], [13.25, 2.4], 0],
  ['V03', 15, 'air', 'Компрессорный пост', [15.43, -1.0], [13.25, -1.0], 0],
  ['V04', 16, 'air', 'Ресивер и дренажная панель', [15.43, -4.68], [13.25, -4.68], 0],
];

export const FALLBACK_STATIONS: Station[] = RAW_STATIONS_SPEC.map(
  ([id, tagId, zone, mount, [fx, fy], [sx, sy], yaw]) => ({
    id,
    zone,
    zone_label: ZONE_META[zone].ru,
    mount,
    tag_id: tagId,
    face_x: fx,
    face_y: fy,
    stop_x: sx,
    stop_y: sy,
    stop_yaw_deg: yaw,
    status: 'idle',
    instruments: [
      { id: `${id}T`, station_id: id, kind: 'temperature', display_kind: 'analog', unit: '°C', required: true },
      { id: `${id}G`, station_id: id, kind: 'gas', display_kind: 'digital', unit: '% LEL', required: true },
      { id: `${id}H`, station_id: id, kind: 'humidity', display_kind: 'digital', unit: '% RH', required: true },
      { id: `${id}C`, station_id: id, kind: 'carbon_dioxide', display_kind: 'digital', unit: 'ppm', required: true },
    ],
  })
);

export const FALLBACK_PRIMARY_ROUTE: [number, number][] = [
  [-12, -8.3],
  [-14.14, -8.3],
  [-12, -8.3],
  [-12, -5.4],
  [-14.14, -5.4],
  [-12, -5.4],
  [-12, -2.5],
  [-14.14, -2.5],
  [-12, -2.5],
  [-12, 0.04],
  [-14.14, 0.04],
  [-12, 0.04],
  [-12, 1.8],
  [-6.5, 1.8],
  [-6.5, 3.78],
  [-6.5, 5.9],
  [-6.5, 7.12],
  [-8.8, 7.12],
  [-3.9, 7.12],
  [-1.55, 7.12],
  [-6.5, 7.12],
  [-6.5, 5.9],
  [-6.5, 3.78],
  [-2.85, 3.78],
  [-0.85, 3.78],
  [1.25, 3.78],
  [3.25, 3.78],
  [8.0, 3.78],
  [13.25, 3.78],
  [13.25, 5.7],
  [13.25, 2.4],
  [13.25, -1.0],
  [13.25, -4.68],
  [13.25, 3.78],
  [8.0, 3.78],
  [-6.5, 3.78],
  [-6.5, 1.8],
  [-12, 1.8],
  [-12, -8.3],
];

export const FALLBACK_BYPASS_ROUTE: [number, number][] = [
  [-6.5, 3.78],
  [-6.5, 1.8],
  [-6.5, -4.5],
  [8.0, -4.5],
  [8.0, 3.78],
];

export const FALLBACK_MAP_DATA: FactoryMapData = {
  site_id: 'factory_v2',
  name: 'ЦЕХ-2 (Factory V2 • 34×22 м)',
  bounds: [-17, 17, -11, 11],
  zones: FALLBACK_ZONES,
  dock_xy: [-12.0, -8.3],
  obstacles: FALLBACK_OBSTACLES,
  routes: {
    primary: FALLBACK_PRIMARY_ROUTE,
    bypass: FALLBACK_BYPASS_ROUTE,
  },
  slam_image_url: '/api/v1/map/slam.png',
  stations: FALLBACK_STATIONS,
};

export const FALLBACK_DEMO_SCENARIOS: DemoScenario[] = [
  {
    id: 'full_normal',
    title: 'Полный штатный обход (16 станций)',
    subtitle: 'Демонстрация автономного цикла по всем 4 зонам цеха',
    category: 'Штатный режим',
    expected_behavior: 'Робот проходит 16 станций, снимает 64 прибора, сохраняет кадры CV и возвращается на док.',
  },
  {
    id: 'gas_leak_overheat',
    title: 'Утечка газа и перегрев',
    subtitle: 'Выход показаний за пороги warning / alarm',
    category: 'Отклонения КИП',
    expected_behavior: 'Фиксируются тревоги THRESHOLD_ALARM, станции подсвечиваются алым, обход продолжается.',
  },
  {
    id: 'glare_challenging',
    title: 'Сложный свет и блик',
    subtitle: 'Проверка честного Quality Gate на засветке',
    category: 'Компьютерное зрение',
    expected_behavior: 'Повторная съёмка, при сохранении блика запись value=null и статус «Не прочитано» без подстановок.',
  },
  {
    id: 'occluded_instrument',
    title: 'Закрытый / снятый прибор',
    subtitle: 'Шторка на приборе или пустое посадочное место',
    category: 'Компьютерное зрение',
    expected_behavior: 'Повторная попытка, честный статус unreadable/not_found и продолжение маршрута.',
  },
  {
    id: 'human_obstacle',
    title: 'Рабочий на пути (≥ 1.0 м, 10 с)',
    subtitle: 'Динамическое препятствие в северном проходе',
    category: 'Безопасность и навигация',
    expected_behavior: 'Остановка на ≥ 1.0 м, красное кольцо безопасности, таймер 10.0 с и объезд южным коридором.',
  },
  {
    id: 'unreachable_station',
    title: 'Временно недоступная точка',
    subtitle: 'Станция перекрыта препятствием после 2 попыток',
    category: 'Безопасность и навигация',
    expected_behavior: 'Отметка станции как недоступной, запись события и продолжение обхода остальных точек.',
  },
  {
    id: 'localization_lost',
    title: 'Потеря локализации',
    subtitle: 'Высокая ковариация AMCL / пропадание TF',
    category: 'Безопасность и навигация',
    expected_behavior: 'Немедленный стоп, 3 попытки восстановления и эскалация в «Требуется вмешательство».',
  },
  {
    id: 'low_battery_charge',
    title: 'Низкий заряд (18%) → Док → Продолжение',
    subtitle: 'Энергоменеджмент и возобновление с непройденной точки',
    category: 'Энергия и надёжность',
    expected_behavior: 'Возврат на [-12, -8.3], зарядка до 85% и автоматическое продолжение миссии.',
  },
  {
    id: 'comms_drop',
    title: 'Обрыв связи с пультом + Outbox',
    subtitle: 'Автономная работа без связи и идемпотентная досылка',
    category: 'Энергия и надёжность',
    expected_behavior: 'Миссия продолжается, буфер Outbox копит пакеты, после восстановления данные досылаются без дублей.',
  },
  {
    id: 'db_write_error',
    title: 'Ошибка записи в БД',
    subtitle: 'Отказоустойчивая буферизация при сбое SQLite',
    category: 'Энергия и надёжность',
    expected_behavior: 'Ошибка DB_WRITE_FAILED, безопасная буферизация и дозапись в БД без потери измерений.',
  },
  {
    id: 'estop',
    title: 'Аварийная остановка (E-STOP)',
    subtitle: 'Мгновенное обнуление скорости и аппаратная защёлка',
    category: 'Аварийное управление',
    expected_behavior: 'Мгновенная остановка, защёлка E-STOP и переход в «Требуется вмешательство» до ручного сброса.',
  },
];

export function formatInstrumentValue(value: number | null | undefined, type?: InstrumentType): string {
  if (value === null || value === undefined || Number.isNaN(value)) {
    return '—';
  }
  const meta = type ? INSTRUMENT_TYPE_META[type] : undefined;
  const decimals = meta ? meta.decimals : Math.abs(value) >= 100 ? 0 : 1;
  return value.toFixed(decimals);
}

export function formatTimestamp(ts?: string | null, withDate = false): string {
  if (!ts) return '—';
  const d = new Date(ts);
  if (Number.isNaN(d.getTime())) return ts;
  if (withDate) {
    return d.toLocaleString('ru-RU', {
      day: '2-digit',
      month: '2-digit',
      hour: '2-digit',
      minute: '2-digit',
      second: '2-digit',
    });
  }
  return d.toLocaleTimeString('ru-RU', {
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
  });
}

export function formatDuration(seconds?: number | null): string {
  if (seconds === null || seconds === undefined || Number.isNaN(seconds)) return '—';
  const s = Math.max(0, Math.round(seconds));
  const mins = Math.floor(s / 60);
  const rem = s % 60;
  if (mins === 0) return `${rem} с`;
  return `${mins} мин ${rem.toString().padStart(2, '0')} с`;
}

export function getZoneLabelRu(zone?: string | null, fallback?: string | null): string {
  if (zone && zone in ZONE_META) {
    return ZONE_META[zone as ZoneCode].ru;
  }
  if (fallback) {
    const low = fallback.toLowerCase();
    if (low.includes('receiv')) return 'Приёмка';
    if (low.includes('electr')) return 'Электрощитовая';
    if (low.includes('water')) return 'Водоподготовка';
    if (low.includes('air')) return 'Вентиляция и воздух';
    return fallback;
  }
  return 'Цех-2';
}

export function getErrorLabelRu(code?: string | null): string {
  if (!code) return '';
  return CV_ERROR_RU[code] ?? code;
}
