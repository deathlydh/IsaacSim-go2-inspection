import React from 'react';
import {
  Activity,
  AlertOctagon,
  AlertTriangle,
  CheckCircle2,
  Droplets,
  Flame,
  Gauge,
  HelpCircle,
  Scale,
  Thermometer,
  Waves,
  Wind,
  Zap,
} from 'lucide-react';
import {
  INSTRUMENT_TYPE_META,
  MISSION_STATE_META,
  REVIEW_STATUS_META,
  THRESHOLD_META,
} from '../constants/factory';
import type {
  InstrumentType,
  MissionState,
  ReviewStatus,
  SeverityLevel,
  ThresholdStatus,
} from '../types/api';

const STATE_TONE_CLASSES: Record<
  'slate' | 'cyan' | 'emerald' | 'amber' | 'crimson' | 'violet',
  { wrap: string; dot: string }
> = {
  slate: {
    wrap: 'bg-slate-500/15 text-slate-300 border-slate-500/30',
    dot: 'bg-slate-400',
  },
  cyan: {
    wrap: 'bg-cyan-500/15 text-cyan-200 border-cyan-400/35',
    dot: 'bg-cyan-400',
  },
  emerald: {
    wrap: 'bg-emerald-500/15 text-emerald-200 border-emerald-400/35',
    dot: 'bg-emerald-400',
  },
  amber: {
    wrap: 'bg-amber-500/15 text-amber-200 border-amber-400/40',
    dot: 'bg-amber-400',
  },
  crimson: {
    wrap: 'bg-red-500/20 text-red-200 border-red-400/45',
    dot: 'bg-red-400',
  },
  violet: {
    wrap: 'bg-violet-500/15 text-violet-200 border-violet-400/35',
    dot: 'bg-violet-400',
  },
};

export const MissionStateBadge: React.FC<{
  state: MissionState | 'idle';
  labelOverride?: string;
  size?: 'sm' | 'md' | 'lg';
}> = ({ state, labelOverride, size = 'md' }) => {
  const meta = MISSION_STATE_META[state] ?? MISSION_STATE_META.idle;
  const cls = STATE_TONE_CLASSES[meta.tone];
  const sizeCls =
    size === 'lg'
      ? 'px-3.5 py-1.5 text-sm font-semibold gap-2.5'
      : size === 'sm'
        ? 'px-2 py-0.5 text-[11px] font-medium gap-1.5'
        : 'px-2.5 py-1 text-xs font-semibold gap-2';

  return (
    <span
      className={`inline-flex items-center rounded-full border tracking-tight whitespace-nowrap ${cls.wrap} ${sizeCls}`}
    >
      <span className="relative flex h-2 w-2 shrink-0">
        {meta.pulsing && (
          <span
            className={`absolute inline-flex h-full w-full rounded-full opacity-75 animate-ping ${cls.dot}`}
          />
        )}
        <span className={`relative inline-flex rounded-full h-2 w-2 ${cls.dot}`} />
      </span>
      <span>{labelOverride || meta.ru}</span>
    </span>
  );
};

export const ThresholdBadge: React.FC<{
  status?: ThresholdStatus | null;
  compact?: boolean;
}> = ({ status, compact = false }) => {
  if (!status) {
    return (
      <span className="inline-flex items-center gap-1 px-2 py-0.5 rounded-md text-[11px] font-medium bg-slate-800/80 text-slate-400 border border-slate-700/60">
        Нет данных
      </span>
    );
  }
  const meta = THRESHOLD_META[status] ?? THRESHOLD_META.unreadable;
  const Icon =
    status === 'normal'
      ? CheckCircle2
      : status === 'warning'
        ? AlertTriangle
        : status === 'alarm'
          ? AlertOctagon
          : HelpCircle;

  return (
    <span
      className={`inline-flex items-center gap-1 rounded-md border font-medium whitespace-nowrap ${meta.badgeClass} ${
        compact ? 'px-1.5 py-0.5 text-[11px]' : 'px-2 py-0.5 text-xs'
      }`}
    >
      <Icon className="w-3.5 h-3.5 shrink-0" />
      <span>{meta.ru}</span>
    </span>
  );
};

export const ReviewBadge: React.FC<{ status: ReviewStatus }> = ({ status }) => {
  const meta = REVIEW_STATUS_META[status] ?? REVIEW_STATUS_META.pending;
  return (
    <span
      className={`inline-flex items-center px-2 py-0.5 rounded-md border text-[11px] font-medium whitespace-nowrap ${meta.badgeClass}`}
    >
      {meta.ru}
    </span>
  );
};

export const InstrumentIcon: React.FC<{
  type: InstrumentType;
  className?: string;
}> = ({ type, className = 'w-4 h-4' }) => {
  switch (type) {
    case 'temperature':
      return <Thermometer className={`${className} text-rose-400`} />;
    case 'gas':
      return <Flame className={`${className} text-amber-400`} />;
    case 'humidity':
      return <Droplets className={`${className} text-cyan-400`} />;
    case 'carbon_dioxide':
      return <Wind className={`${className} text-indigo-300`} />;
    case 'platform_weight':
      return <Scale className={`${className} text-sky-300`} />;
    case 'current':
      return <Zap className={`${className} text-yellow-300`} />;
    case 'voltage_frequency':
      return <Activity className={`${className} text-amber-300`} />;
    case 'flow':
    case 'tank_level':
      return <Waves className={`${className} text-teal-300`} />;
    case 'discharge_pressure':
    case 'suction_vacuum':
    case 'filter_differential_pressure':
      return <Gauge className={`${className} text-emerald-300`} />;
    default:
      return <Gauge className={`${className} text-slate-300`} />;
  }
};

export function getInstrumentTypeName(type: InstrumentType): string {
  return INSTRUMENT_TYPE_META[type]?.ru ?? type;
}

export const SeverityBadge: React.FC<{ severity: SeverityLevel }> = ({ severity }) => {
  const map: Record<SeverityLevel, { label: string; cls: string }> = {
    info: { label: 'ИНФО', cls: 'bg-cyan-500/15 text-cyan-300 border-cyan-500/30' },
    warning: { label: 'ПРЕД', cls: 'bg-amber-500/15 text-amber-300 border-amber-500/35' },
    error: { label: 'ОШИБКА', cls: 'bg-orange-500/20 text-orange-300 border-orange-500/40' },
    critical: { label: 'КРИТИЧНО', cls: 'bg-red-500/20 text-red-300 border-red-500/45' },
  };
  const m = map[severity] ?? map.info;
  return (
    <span
      className={`inline-flex items-center px-1.5 py-0.5 rounded text-[10px] font-mono font-semibold border tracking-wider ${m.cls}`}
    >
      {m.label}
    </span>
  );
};
