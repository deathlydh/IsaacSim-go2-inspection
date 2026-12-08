import React from 'react';
import {
  Activity,
  ClipboardList,
  FileBarChart2,
  LayoutDashboard,
  Map as MapIcon,
  Route,
  Settings,
  TrendingUp,
  UserCheck,
} from 'lucide-react';
import { useApp } from '../context/AppContext';
import type { NavView } from '../types/api';

interface NavItem {
  id: NavView;
  label: string;
  sub: string;
  icon: React.ComponentType<{ className?: string }>;
}

const NAV_ITEMS: NavItem[] = [
  { id: 'overview', label: 'Обзор', sub: 'Сводка и статус', icon: LayoutDashboard },
  { id: 'map', label: 'Карта', sub: 'ЦЕХ-2 • 34×22 м', icon: MapIcon },
  { id: 'editor', label: 'Редактор миссий', sub: '16 точек маршрута', icon: Route },
  { id: 'mission', label: 'Активная миссия', sub: 'Камера и пульт', icon: Activity },
  { id: 'results', label: 'Результаты', sub: 'Таблица и фото CV', icon: ClipboardList },
  { id: 'history', label: 'История прибора', sub: 'Тренды и пороги', icon: TrendingUp },
  { id: 'reports', label: 'Отчёты', sub: 'PDF и CSV (§11)', icon: FileBarChart2 },
  { id: 'settings', label: 'Настройки', sub: 'Пороги и профиль', icon: Settings },
];

export const Sidebar: React.FC = () => {
  const { activeView, setActiveView, telemetry, stations, systemStatus } = useApp();

  const alarmCount = stations.reduce(
    (acc, st) =>
      acc + st.instruments.filter((i) => i.latest_threshold_status === 'alarm').length,
    0
  );

  const missionLive =
    telemetry.mission_state === 'running' ||
    telemetry.mission_state === 'preparing' ||
    telemetry.mission_state === 'waiting_for_clear_path' ||
    telemetry.mission_state === 'returning_to_charge' ||
    telemetry.mission_state === 'charging' ||
    telemetry.mission_state === 'resuming_unfinished';

  const needsIntervention = telemetry.mission_state === 'intervention_required';

  return (
    <aside className="w-[216px] shrink-0 bg-[#0B1120] border-r border-slate-800/90 flex flex-col justify-between py-3 px-2.5 select-none">
      <nav className="space-y-1">
        <div className="px-2.5 pb-1.5 text-[10px] font-semibold uppercase tracking-widest text-slate-500">
          Навигация пульта
        </div>
        {NAV_ITEMS.map((item) => {
          const Icon = item.icon;
          const active = activeView === item.id;
          return (
            <button
              key={item.id}
              type="button"
              onClick={() => setActiveView(item.id)}
              className={`group relative w-full flex items-center gap-2.5 px-2.5 py-2 rounded-lg text-left transition-all ${
                active
                  ? 'bg-cyan-500/15 text-cyan-100 border border-cyan-400/30 shadow-sm'
                  : 'text-slate-300 hover:bg-slate-800/70 hover:text-white border border-transparent'
              }`}
            >
              {active && (
                <span className="absolute left-0 top-1.5 bottom-1.5 w-[3px] rounded-r bg-cyan-400" />
              )}
              <Icon
                className={`w-4 h-4 shrink-0 transition-colors ${
                  active ? 'text-cyan-300' : 'text-slate-400 group-hover:text-slate-200'
                }`}
              />
              <div className="min-w-0 flex-1">
                <div className="text-[13px] font-semibold leading-tight truncate">
                  {item.label}
                </div>
                <div className="text-[10px] text-slate-500 leading-tight truncate mt-0.5">
                  {item.sub}
                </div>
              </div>
              {item.id === 'mission' && needsIntervention && (
                <span className="px-1.5 py-0.5 rounded bg-red-500/25 border border-red-400/50 text-red-200 text-[10px] font-bold animate-pulse">
                  !
                </span>
              )}
              {item.id === 'mission' && !needsIntervention && missionLive && (
                <span className="w-2 h-2 rounded-full bg-cyan-400 animate-pulse shrink-0" />
              )}
              {item.id === 'results' && alarmCount > 0 && (
                <span className="px-1.5 py-0.5 rounded-full bg-red-500/20 border border-red-500/40 text-red-300 text-[10px] font-mono-num font-bold">
                  {alarmCount}
                </span>
              )}
            </button>
          );
        })}
      </nav>

      {/* Bottom operator badge + quick pose */}
      <div className="space-y-2 pt-3 border-t border-slate-800/80">
        <div className="px-2.5 py-2 rounded-lg bg-[#0F172A] border border-slate-800/90">
          <div className="flex items-center justify-between text-[10px] text-slate-400 mb-1">
            <span>Координаты Go2</span>
            <span
              className={
                telemetry.robot.localization_ok ? 'text-emerald-400' : 'text-red-400 font-semibold'
              }
            >
              {telemetry.robot.localization_ok ? 'AMCL ОК' : 'ЛОК. ПОТЕРЯНА'}
            </span>
          </div>
          <div className="font-mono-num text-[11px] text-slate-200 flex items-center justify-between">
            <span>X: {telemetry.robot.x.toFixed(2)} м</span>
            <span>Y: {telemetry.robot.y.toFixed(2)} м</span>
          </div>
          <div className="font-mono-num text-[11px] text-slate-400 flex items-center justify-between mt-0.5">
            <span>Курс: {Math.round(telemetry.robot.yaw_deg)}°</span>
            <span>
              V: {Math.hypot(telemetry.robot.vx, telemetry.robot.vy).toFixed(2)} м/с
            </span>
          </div>
        </div>

        <button
          type="button"
          onClick={() => setActiveView('settings')}
          className="w-full px-2.5 py-2 rounded-lg bg-slate-900/90 hover:bg-slate-800/90 border border-slate-800 flex items-center gap-2 transition-colors"
        >
          <div className="w-7 h-7 rounded-md bg-cyan-500/15 border border-cyan-500/30 flex items-center justify-center shrink-0">
            <UserCheck className="w-3.5 h-3.5 text-cyan-300" />
          </div>
          <div className="min-w-0 text-left">
            <div className="text-xs font-semibold text-slate-200 truncate">
              {systemStatus.active_user.display_name}
            </div>
            <div className="text-[10px] text-slate-400">
              {systemStatus.active_user.role === 'admin' ? 'Администратор' : 'Оператор смены'}
            </div>
          </div>
        </button>
      </div>
    </aside>
  );
};
