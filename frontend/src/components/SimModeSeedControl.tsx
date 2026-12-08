import React from 'react';
import { Hash, Play, ShieldCheck, Sparkles, X } from 'lucide-react';
import { useApp } from '../context/AppContext';
import type { SimMode } from '../types/api';

export function formatSimModeRu(mode?: SimMode | string | null): string {
  switch (mode) {
    case 'realistic':
      return 'Живой цех (рандом + аномалии)';
    case 'normal':
      return 'Строгая норма';
    case 'mixed':
      return 'Смешанный (аварии)';
    case 'warning':
      return 'Предупреждения';
    case 'alarm':
      return 'Аварийный';
    case 'drift':
      return 'Дрейф';
    default:
      return 'Живой цех';
  }
}

interface SimModeSeedControlProps {
  compact?: boolean;
  showActiveSeed?: boolean;
  onLaunch?: () => void;
  launchBusy?: boolean;
  className?: string;
}

export const SimModeSeedControl: React.FC<SimModeSeedControlProps> = ({
  compact = false,
  showActiveSeed = true,
  onLaunch,
  launchBusy = false,
  className = '',
}) => {
  const {
    simMode,
    setSimMode,
    seedInput,
    setSeedInput,
    randomizeSeed,
    clearSeed,
    activeMissionSeed,
    activeMissionSimMode,
  } = useApp();

  const handleSeedChange = (e: React.ChangeEvent<HTMLInputElement>) => {
    const digitsOnly = e.target.value.replace(/[^\d]/g, '').slice(0, 9);
    setSeedInput(digitsOnly);
  };

  return (
    <div
      className={`rounded-xl bg-[#0B1221] border border-slate-800/90 ${
        compact ? 'p-2.5 space-y-2' : 'p-3 space-y-2.5'
      } ${className}`}
    >
      <div className="flex items-center justify-between gap-2 flex-wrap">
        <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400">
          Режим цеха перед стартом
        </span>
        {showActiveSeed && activeMissionSeed !== null && (
          <span
            title={`Режим последней/активной миссии: ${formatSimModeRu(activeMissionSimMode)}`}
            className="inline-flex items-center gap-1 px-2 py-0.5 rounded-md bg-slate-900 border border-slate-700/80 text-[11px] font-mono-num text-cyan-300"
          >
            <Hash className="w-3 h-3 text-cyan-400" />
            <span>Активный Seed: {activeMissionSeed}</span>
          </span>
        )}
      </div>

      {/* Mode segmented selector */}
      <div className="grid grid-cols-2 gap-1.5">
        <button
          type="button"
          onClick={() => setSimMode('realistic')}
          className={`inline-flex items-center justify-center gap-1.5 px-2.5 py-1.5 rounded-lg border text-xs font-semibold transition-all ${
            simMode === 'realistic'
              ? 'bg-cyan-500/20 border-cyan-400/60 text-cyan-100 shadow-glowCyan'
              : 'bg-slate-900/80 border-slate-800 text-slate-400 hover:text-slate-200 hover:border-slate-700'
          }`}
        >
          <Sparkles className="w-3.5 h-3.5 shrink-0 text-amber-300" />
          <span className="truncate">Живой цех (рандом + аномалии)</span>
        </button>

        <button
          type="button"
          onClick={() => setSimMode('normal')}
          className={`inline-flex items-center justify-center gap-1.5 px-2.5 py-1.5 rounded-lg border text-xs font-semibold transition-all ${
            simMode === 'normal'
              ? 'bg-emerald-500/20 border-emerald-400/60 text-emerald-100'
              : 'bg-slate-900/80 border-slate-800 text-slate-400 hover:text-slate-200 hover:border-slate-700'
          }`}
        >
          <ShieldCheck className="w-3.5 h-3.5 shrink-0 text-emerald-300" />
          <span className="truncate">Строгая норма</span>
        </button>
      </div>

      {/* Compact Seed input + Randomize button + optional quick launch */}
      <div className="flex items-center gap-1.5 flex-wrap sm:flex-nowrap">
        <div className="relative flex-1 min-w-[130px]">
          <span className="pointer-events-none absolute left-2.5 top-1/2 -translate-y-1/2 text-[11px] font-mono text-slate-500">
            Seed
          </span>
          <input
            type="text"
            inputMode="numeric"
            value={seedInput}
            onChange={handleSeedChange}
            placeholder="Авто (рандом)"
            aria-label="Seed генерации показаний"
            className="w-full pl-11 pr-7 py-1.5 rounded-lg bg-[#070C17] border border-slate-700/90 focus:border-cyan-400/70 focus:outline-none text-xs font-mono-num text-slate-100 placeholder:text-slate-500"
          />
          {seedInput && (
            <button
              type="button"
              onClick={clearSeed}
              title="Очистить Seed (авто-рандом при каждом запуске)"
              className="absolute right-1.5 top-1/2 -translate-y-1/2 p-0.5 rounded text-slate-500 hover:text-slate-200 hover:bg-slate-800"
            >
              <X className="w-3.5 h-3.5" />
            </button>
          )}
        </div>

        <button
          type="button"
          onClick={() => randomizeSeed()}
          title="Сгенерировать новый случайный Seed (оставьте пустым для авто-рандома на каждый запуск)"
          className="shrink-0 inline-flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 text-slate-100 text-xs font-medium border border-slate-700 transition-colors"
        >
          <span>🎲 Новый рандом</span>
        </button>

        {onLaunch && (
          <button
            type="button"
            disabled={launchBusy}
            onClick={onLaunch}
            className="shrink-0 inline-flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-gradient-to-r from-cyan-500 to-sky-500 hover:from-cyan-400 hover:to-sky-400 disabled:opacity-50 text-slate-950 text-xs font-bold transition-colors"
          >
            <Play className="w-3.5 h-3.5 fill-current" />
            <span>Запустить</span>
          </button>
        )}
      </div>
    </div>
  );
};
