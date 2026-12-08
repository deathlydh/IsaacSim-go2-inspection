import React, { useEffect, useState } from 'react';
import {
  BatteryCharging,
  Box,
  CheckCircle2,
  Cpu,
  Loader2,
  Radio,
  Save,
  Shield,
  Sliders,
  UserPlus,
  Users,
} from 'lucide-react';
import { api } from '../api/client';
import { InstrumentIcon, getInstrumentTypeName } from '../components/StatusBadges';
import { ADAPTER_MODE_META, DEFAULT_THRESHOLDS } from '../constants/factory';
import { useApp } from '../context/AppContext';
import type { AdapterMode, SystemSettings, ThresholdConfig, UserInfo } from '../types/api';

const INITIAL_SETTINGS: SystemSettings = {
  max_capture_retries: 2,
  max_localization_retries: 3,
  battery_return_pct: 20,
  battery_resume_pct: 85,
  battery_discharge_pct_per_min: 2.5,
  battery_charge_pct_per_min: 15.0,
  obstacle_stop_distance_m: 1.0,
  obstacle_wait_limit_s: 10.0,
  isaac_host: '127.0.0.1',
  isaac_port: 8227,
  ros2_domain_id: 45,
  real_go2_ip: '192.168.123.161',
  real_go2_interface: 'eth0',
  real_go2_max_vx: 0.6,
  real_go2_max_wz: 0.8,
};

export const SettingsView: React.FC = () => {
  const {
    systemStatus,
    thresholds: ctxThresholds,
    refreshStatus,
    refreshThresholds,
    pushToast,
  } = useApp();

  const [thresholdRows, setThresholdRows] = useState<ThresholdConfig[]>(
    ctxThresholds.length > 0 ? ctxThresholds : DEFAULT_THRESHOLDS
  );
  const [settings, setSettings] = useState<SystemSettings>(INITIAL_SETTINGS);
  const [users, setUsers] = useState<UserInfo[]>([]);
  const [newUser, setNewUser] = useState({ username: '', display_name: '', role: 'operator' as 'operator' | 'admin' });

  const [savingThreshold, setSavingThreshold] = useState<string | null>(null);
  const [savingSettings, setSavingSettings] = useState(false);
  const [addingUser, setAddingUser] = useState(false);
  const [switchingUser, setSwitchingUser] = useState<string | null>(null);
  const [modeBusy, setModeBusy] = useState(false);

  useEffect(() => {
    if (ctxThresholds.length > 0) setThresholdRows(ctxThresholds);
  }, [ctxThresholds]);

  useEffect(() => {
    api
      .getSettings()
      .then((s) => setSettings(s))
      .catch(() => {});
    api
      .getUsers()
      .then((u) => setUsers(u))
      .catch(() => {});
  }, []);

  const updateThField = (type: string, field: keyof ThresholdConfig, val: number) => {
    setThresholdRows((prev) =>
      prev.map((row) => (row.instrument_type === type ? { ...row, [field]: val } : row))
    );
  };

  const handleSaveThreshold = async (row: ThresholdConfig) => {
    setSavingThreshold(row.instrument_type);
    try {
      await api.updateThreshold(row.instrument_type, {
        norm_min: row.norm_min,
        norm_max: row.norm_max,
        warn_min: row.warn_min,
        warn_max: row.warn_max,
        alarm_low: row.alarm_low,
        alarm_high: row.alarm_high,
      });
      await refreshThresholds();
      pushToast({
        type: 'success',
        title: `Пороги сохранены: ${getInstrumentTypeName(row.instrument_type)}`,
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка сохранения порогов',
        detail: err instanceof Error ? err.message : 'Нет связи с сервером',
      });
    } finally {
      setSavingThreshold(null);
    }
  };

  const handleSaveSettings = async () => {
    setSavingSettings(true);
    try {
      const updated = await api.updateSettings(settings);
      setSettings(updated);
      pushToast({
        type: 'success',
        title: 'Системные параметры сохранены',
        detail: 'Новые правила повторов, батареи, безопасности и подключения применены.',
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка сохранения настроек',
        detail: err instanceof Error ? err.message : 'Нет связи с сервером',
      });
    } finally {
      setSavingSettings(false);
    }
  };

  const handleSwitchUser = async (username: string) => {
    setSwitchingUser(username);
    try {
      await api.switchUser(username);
      await refreshStatus();
      pushToast({
        type: 'success',
        title: `Активный пользователь: ${username}`,
        detail: 'Все последующие команды аудита будут записываться от этого профиля.',
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка переключения пользователя',
        detail: err instanceof Error ? err.message : 'Сервер не отвечает',
      });
    } finally {
      setSwitchingUser(null);
    }
  };

  const handleAddUser = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!newUser.username.trim() || !newUser.display_name.trim()) return;
    setAddingUser(true);
    try {
      const created = await api.createUser({
        username: newUser.username.trim(),
        display_name: newUser.display_name.trim(),
        role: newUser.role,
      });
      setUsers((prev) => [...prev, created]);
      setNewUser({ username: '', display_name: '', role: 'operator' });
      pushToast({
        type: 'success',
        title: `Пользователь «${created.display_name}» добавлен`,
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Не удалось создать пользователя',
        detail: err instanceof Error ? err.message : 'Проверьте уникальность логина',
      });
    } finally {
      setAddingUser(false);
    }
  };

  const handleSelectProfile = async (mode: AdapterMode) => {
    setModeBusy(true);
    try {
      await api.setSystemMode(mode);
      await refreshStatus();
      pushToast({
        type: 'success',
        title: `Активный адаптер HAL: ${ADAPTER_MODE_META[mode].ru}`,
      });
    } catch (err) {
      pushToast({
        type: 'error',
        title: 'Ошибка переключения профиля робота',
        detail: err instanceof Error ? err.message : 'Нет связи с сервером',
      });
    } finally {
      setModeBusy(false);
    }
  };

  return (
    <div className="space-y-4">
      {/* 1. Threshold Ranges Table */}
      <div className="scada-card rounded-2xl p-5 space-y-3.5">
        <div className="flex items-center gap-2.5">
          <Sliders className="w-[18px] h-[18px] text-cyan-400" />
          <div>
            <h1 className="text-base font-bold text-white">
              Пороговые диапазоны КИП (Норма / Предупреждение / Авария)
            </h1>
            <p className="text-xs text-slate-400">
              Используются CV-конвейером и отчётами для автоматической классификации показаний 64 приборов
            </p>
          </div>
        </div>

        <div className="overflow-x-auto">
          <table className="w-full text-left border-collapse text-xs">
            <thead>
              <tr className="bg-[#0B1120] border-b border-slate-800 text-[11px] uppercase tracking-wider text-slate-400">
                <th className="px-3 py-2.5">Тип прибора</th>
                <th className="px-3 py-2.5 text-emerald-300">Норма мин</th>
                <th className="px-3 py-2.5 text-emerald-300">Норма макс</th>
                <th className="px-3 py-2.5 text-amber-300">Пред. мин</th>
                <th className="px-3 py-2.5 text-amber-300">Пред. макс</th>
                <th className="px-3 py-2.5 text-red-300">Авария &lt;</th>
                <th className="px-3 py-2.5 text-red-300">Авария &gt;</th>
                <th className="px-3 py-2.5 text-right">Действие</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-slate-800/75">
              {thresholdRows.map((row) => (
                <tr key={row.instrument_type}>
                  <td className="px-3 py-2.5">
                    <div className="flex items-center gap-2">
                      <InstrumentIcon type={row.instrument_type} className="w-4 h-4" />
                      <div>
                        <div className="font-semibold text-slate-100">
                          {getInstrumentTypeName(row.instrument_type)}
                        </div>
                        <div className="text-[10px] text-slate-500 font-mono">
                          {row.instrument_type} • {row.unit}
                        </div>
                      </div>
                    </div>
                  </td>
                  {(['norm_min', 'norm_max', 'warn_min', 'warn_max', 'alarm_low', 'alarm_high'] as const).map(
                    (field) => (
                      <td key={field} className="px-2 py-2">
                        <input
                          type="number"
                          step="any"
                          value={row[field]}
                          onChange={(e) =>
                            updateThField(row.instrument_type, field, Number(e.target.value))
                          }
                          className="w-20 px-2 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
                        />
                      </td>
                    )
                  )}
                  <td className="px-3 py-2 text-right">
                    <button
                      type="button"
                      disabled={savingThreshold === row.instrument_type}
                      onClick={() => void handleSaveThreshold(row)}
                      className="inline-flex items-center gap-1 px-3 py-1.5 rounded-lg bg-cyan-600 hover:bg-cyan-500 disabled:opacity-50 text-white text-xs font-semibold"
                    >
                      {savingThreshold === row.instrument_type ? (
                        <Loader2 className="w-3.5 h-3.5 animate-spin" />
                      ) : (
                        <Save className="w-3.5 h-3.5" />
                      )}
                      <span>Сохранить</span>
                    </button>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </div>

      {/* 2. Safety, Retries, Battery & Obstacle Rules */}
      <div className="grid grid-cols-1 xl:grid-cols-12 gap-4">
        <div className="xl:col-span-7 scada-card rounded-2xl p-5 space-y-4">
          <div className="flex items-center justify-between gap-2">
            <div className="flex items-center gap-2.5">
              <Shield className="w-[18px] h-[18px] text-emerald-400" />
              <div>
                <h2 className="text-sm font-bold text-white">
                  Регламент безопасности, повторов и энергоменеджмента (ТЗ §7, §12)
                </h2>
                <p className="text-[11px] text-slate-400">
                  Лимиты повторных попыток, пороги батареи и параметры остановки перед человеком
                </p>
              </div>
            </div>
            <button
              type="button"
              disabled={savingSettings}
              onClick={handleSaveSettings}
              className="inline-flex items-center gap-1.5 px-4 py-2 rounded-lg bg-cyan-600 hover:bg-cyan-500 disabled:opacity-50 text-white text-xs font-bold shadow-glowCyan"
            >
              {savingSettings ? (
                <Loader2 className="w-3.5 h-3.5 animate-spin" />
              ) : (
                <Save className="w-3.5 h-3.5" />
              )}
              <span>Применить</span>
            </button>
          </div>

          <div className="grid grid-cols-2 sm:grid-cols-4 gap-3">
            <label className="space-y-1">
              <span className="text-[11px] text-slate-400">Повторы съёмки CV</span>
              <input
                type="number"
                min={0}
                max={5}
                value={settings.max_capture_retries}
                onChange={(e) =>
                  setSettings((s) => ({ ...s, max_capture_retries: Number(e.target.value) }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>
            <label className="space-y-1">
              <span className="text-[11px] text-slate-400">Повторы локализации</span>
              <input
                type="number"
                min={1}
                max={10}
                value={settings.max_localization_retries}
                onChange={(e) =>
                  setSettings((s) => ({ ...s, max_localization_retries: Number(e.target.value) }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>
            <label className="space-y-1">
              <span className="text-[11px] text-slate-400">Стоп до препятствия (м)</span>
              <input
                type="number"
                step="0.1"
                min={0.8}
                max={3.0}
                value={settings.obstacle_stop_distance_m}
                onChange={(e) =>
                  setSettings((s) => ({ ...s, obstacle_stop_distance_m: Number(e.target.value) }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>
            <label className="space-y-1">
              <span className="text-[11px] text-slate-400">Ожидание пути (с)</span>
              <input
                type="number"
                step="1"
                min={3}
                max={60}
                value={settings.obstacle_wait_limit_s}
                onChange={(e) =>
                  setSettings((s) => ({ ...s, obstacle_wait_limit_s: Number(e.target.value) }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>

            <label className="space-y-1">
              <span className="text-[11px] text-slate-400 flex items-center gap-1">
                <BatteryCharging className="w-3 h-3 text-amber-400" />
                Возврат на док (%)
              </span>
              <input
                type="number"
                min={10}
                max={40}
                value={settings.battery_return_pct}
                onChange={(e) =>
                  setSettings((s) => ({ ...s, battery_return_pct: Number(e.target.value) }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>
            <label className="space-y-1">
              <span className="text-[11px] text-slate-400">Возобновление (%)</span>
              <input
                type="number"
                min={50}
                max={100}
                value={settings.battery_resume_pct}
                onChange={(e) =>
                  setSettings((s) => ({ ...s, battery_resume_pct: Number(e.target.value) }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>
            <label className="space-y-1">
              <span className="text-[11px] text-slate-400">Разряд (%/мин)</span>
              <input
                type="number"
                step="0.5"
                min={0.5}
                max={20}
                value={settings.battery_discharge_pct_per_min}
                onChange={(e) =>
                  setSettings((s) => ({
                    ...s,
                    battery_discharge_pct_per_min: Number(e.target.value),
                  }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>
            <label className="space-y-1">
              <span className="text-[11px] text-slate-400">Зарядка (%/мин)</span>
              <input
                type="number"
                step="1"
                min={2}
                max={100}
                value={settings.battery_charge_pct_per_min}
                onChange={(e) =>
                  setSettings((s) => ({
                    ...s,
                    battery_charge_pct_per_min: Number(e.target.value),
                  }))
                }
                className="w-full px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-100"
              />
            </label>
          </div>
        </div>

        {/* 3. Users & Roles Management */}
        <div className="xl:col-span-5 scada-card rounded-2xl p-5 space-y-4">
          <div className="flex items-center gap-2.5">
            <Users className="w-[18px] h-[18px] text-cyan-400" />
            <div>
              <h2 className="text-sm font-bold text-white">Пользователи и роли доступа</h2>
              <p className="text-[11px] text-slate-400">
                Мгновенное переключение профиля для аудита команд (operator / admin)
              </p>
            </div>
          </div>

          <div className="space-y-2 max-h-44 overflow-y-auto pr-1">
            {users.map((u) => {
              const active = systemStatus.active_user.username === u.username;
              return (
                <div
                  key={u.id}
                  className={`rounded-xl px-3 py-2 border flex items-center justify-between gap-2 ${
                    active
                      ? 'bg-cyan-500/15 border-cyan-400/40'
                      : 'bg-[#0B1120] border-slate-800'
                  }`}
                >
                  <div className="min-w-0">
                    <div className="text-xs font-semibold text-slate-100 flex items-center gap-1.5">
                      <span className="truncate">{u.display_name}</span>
                      <span
                        className={`px-1.5 py-0.5 rounded text-[10px] font-mono ${
                          u.role === 'admin'
                            ? 'bg-violet-500/20 text-violet-300'
                            : 'bg-slate-800 text-slate-300'
                        }`}
                      >
                        {u.role === 'admin' ? 'Администратор' : 'Оператор'}
                      </span>
                    </div>
                    <div className="text-[11px] text-slate-500 font-mono">@{u.username}</div>
                  </div>

                  {active ? (
                    <span className="inline-flex items-center gap-1 text-[11px] font-semibold text-emerald-300 shrink-0">
                      <CheckCircle2 className="w-3.5 h-3.5" />
                      Активен
                    </span>
                  ) : (
                    <button
                      type="button"
                      disabled={switchingUser === u.username}
                      onClick={() => void handleSwitchUser(u.username)}
                      className="px-2.5 py-1 rounded-lg bg-slate-800 hover:bg-cyan-600 text-xs font-medium text-slate-200 hover:text-white transition-colors shrink-0"
                    >
                      Выбрать
                    </button>
                  )}
                </div>
              );
            })}
          </div>

          {/* Add new user form */}
          <form onSubmit={handleAddUser} className="pt-3 border-t border-slate-800 space-y-2">
            <div className="text-[11px] font-semibold text-slate-400 flex items-center gap-1.5">
              <UserPlus className="w-3.5 h-3.5 text-cyan-400" />
              <span>Добавить пользователя</span>
            </div>
            <div className="grid grid-cols-12 gap-2">
              <input
                type="text"
                placeholder="Логин (eng)"
                value={newUser.username}
                onChange={(e) => setNewUser((u) => ({ ...u, username: e.target.value }))}
                className="col-span-4 px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 text-xs text-slate-100"
              />
              <input
                type="text"
                placeholder="ФИО / должность"
                value={newUser.display_name}
                onChange={(e) => setNewUser((u) => ({ ...u, display_name: e.target.value }))}
                className="col-span-5 px-2.5 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 text-xs text-slate-100"
              />
              <select
                value={newUser.role}
                onChange={(e) =>
                  setNewUser((u) => ({ ...u, role: e.target.value as 'operator' | 'admin' }))
                }
                className="col-span-3 px-2 py-1.5 rounded-lg bg-[#090D16] border border-slate-700 text-xs text-slate-200"
              >
                <option value="operator">Оператор</option>
                <option value="admin">Админ</option>
              </select>
            </div>
            <button
              type="submit"
              disabled={addingUser || !newUser.username.trim() || !newUser.display_name.trim()}
              className="w-full py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 disabled:opacity-45 text-xs font-semibold text-cyan-300 border border-slate-700"
            >
              {addingUser ? 'Создание...' : 'Создать профиль'}
            </button>
          </form>
        </div>
      </div>

      {/* 4. Robot Connection Profile Panel (Sim-to-Real HAL) */}
      <div className="scada-card rounded-2xl p-5 space-y-4">
        <div className="flex items-center justify-between flex-wrap gap-2">
          <div className="flex items-center gap-2.5">
            <Cpu className="w-[18px] h-[18px] text-cyan-400" />
            <div>
              <h2 className="text-sm font-bold text-white">
                Профиль подключения робота (единая граница Sim-to-Real RobotHAL)
              </h2>
              <p className="text-[11px] text-slate-400">
                Переключение между автономным стендом, симулятором NVIDIA Isaac Sim 6.1 и физическим Unitree Go2 EDU без изменения прикладной логики
              </p>
            </div>
          </div>
          {modeBusy && <Loader2 className="w-4 h-4 animate-spin text-cyan-400" />}
        </div>

        <div className="grid grid-cols-1 lg:grid-cols-3 gap-3.5">
          {/* MockGo2Adapter */}
          <div
            className={`rounded-xl p-4 border transition-all flex flex-col justify-between gap-3 ${
              systemStatus.active_mode === 'mock'
                ? 'bg-cyan-500/10 border-cyan-400/50'
                : 'bg-[#0B1120] border-slate-800'
            }`}
          >
            <div>
              <div className="flex items-center justify-between">
                <span className="text-sm font-bold text-white">Автономный стенд (Mock)</span>
                {systemStatus.active_mode === 'mock' && (
                  <span className="px-2 py-0.5 rounded-full bg-cyan-500/20 text-cyan-200 text-[10px] font-bold">
                    АКТИВЕН
                  </span>
                )}
              </div>
              <p className="text-xs text-slate-400 mt-1.5 leading-relaxed">
                {ADAPTER_MODE_META.mock.desc}
              </p>
              <div className="mt-3 text-[11px] font-mono text-slate-400 space-y-0.5">
                <div>Адаптер: adapters/mock_go2.py</div>
                <div>Карта: Factory V2 (34×22 м, 16 станций)</div>
                <div>CV: реальный OpenCV + AprilTag 36h11</div>
              </div>
            </div>
            <button
              type="button"
              disabled={modeBusy || systemStatus.active_mode === 'mock'}
              onClick={() => void handleSelectProfile('mock')}
              className="w-full py-2 rounded-lg bg-slate-800 hover:bg-cyan-600 disabled:opacity-45 text-xs font-semibold text-white transition-colors"
            >
              {systemStatus.active_mode === 'mock' ? 'Выбран по умолчанию' : 'Переключить на стенд'}
            </button>
          </div>

          {/* Isaac Sim 6.1 (V2) */}
          <div
            className={`rounded-xl p-4 border transition-all flex flex-col justify-between gap-3 ${
              systemStatus.active_mode === 'isaac'
                ? 'bg-cyan-500/10 border-cyan-400/50'
                : 'bg-[#0B1120] border-slate-800'
            }`}
          >
            <div className="space-y-2.5">
              <div className="flex items-center justify-between">
                <span className="text-sm font-bold text-white flex items-center gap-1.5">
                  <Box className="w-4 h-4 text-cyan-400" />
                  Isaac Sim 6.1 (V2)
                </span>
                <span
                  className={`px-2 py-0.5 rounded-full text-[10px] font-bold ${
                    systemStatus.isaac_sim.connected
                      ? 'bg-emerald-500/20 text-emerald-300'
                      : 'bg-slate-800 text-slate-400'
                  }`}
                >
                  {systemStatus.isaac_sim.connected ? 'ПОДКЛЮЧЁН' : 'ОФЛАЙН'}
                </span>
              </div>
              <div className="grid grid-cols-3 gap-2">
                <label className="col-span-2 space-y-0.5">
                  <span className="text-[10px] text-slate-500">Хост Isaac Kit</span>
                  <input
                    type="text"
                    value={settings.isaac_host}
                    onChange={(e) => setSettings((s) => ({ ...s, isaac_host: e.target.value }))}
                    className="w-full px-2 py-1 rounded bg-[#090D16] border border-slate-700 font-mono text-xs text-slate-200"
                  />
                </label>
                <label className="space-y-0.5">
                  <span className="text-[10px] text-slate-500">Порт</span>
                  <input
                    type="number"
                    value={settings.isaac_port}
                    onChange={(e) => setSettings((s) => ({ ...s, isaac_port: Number(e.target.value) }))}
                    className="w-full px-2 py-1 rounded bg-[#090D16] border border-slate-700 font-mono-num text-xs text-slate-200"
                  />
                </label>
              </div>
              <div className="flex items-center justify-between text-[11px] font-mono text-slate-400">
                <span className="flex items-center gap-1">
                  <Radio className="w-3 h-3 text-cyan-400" />
                  ROS_DOMAIN_ID={settings.ros2_domain_id}
                </span>
                <span>Сцена: {systemStatus.isaac_sim.scene}</span>
              </div>
            </div>
            <button
              type="button"
              disabled={modeBusy || systemStatus.active_mode === 'isaac'}
              onClick={() => void handleSelectProfile('isaac')}
              className="w-full py-2 rounded-lg bg-slate-800 hover:bg-cyan-600 disabled:opacity-45 text-xs font-semibold text-white transition-colors"
            >
              {systemStatus.active_mode === 'isaac' ? 'Активен' : 'Выбрать Isaac Sim 6.1'}
            </button>
          </div>

          {/* Real Unitree Go2 EDU */}
          <div
            className={`rounded-xl p-4 border transition-all flex flex-col justify-between gap-3 ${
              systemStatus.active_mode === 'real_go2_edu'
                ? 'bg-cyan-500/10 border-cyan-400/50'
                : 'bg-[#0B1120] border-slate-800'
            }`}
          >
            <div className="space-y-2.5">
              <div className="flex items-center justify-between">
                <span className="text-sm font-bold text-white">Unitree Go2 EDU</span>
                <span className="px-2 py-0.5 rounded-full bg-violet-500/20 text-violet-300 text-[10px] font-bold">
                  Sim-to-Real
                </span>
              </div>
              <div className="grid grid-cols-2 gap-2">
                <label className="space-y-0.5">
                  <span className="text-[10px] text-slate-500">IP контроллера Go2</span>
                  <input
                    type="text"
                    value={settings.real_go2_ip}
                    onChange={(e) => setSettings((s) => ({ ...s, real_go2_ip: e.target.value }))}
                    className="w-full px-2 py-1 rounded bg-[#090D16] border border-slate-700 font-mono text-xs text-slate-200"
                  />
                </label>
                <label className="space-y-0.5">
                  <span className="text-[10px] text-slate-500">Интерфейс DDS</span>
                  <input
                    type="text"
                    value={settings.real_go2_interface}
                    onChange={(e) =>
                      setSettings((s) => ({ ...s, real_go2_interface: e.target.value }))
                    }
                    className="w-full px-2 py-1 rounded bg-[#090D16] border border-slate-700 font-mono text-xs text-slate-200"
                  />
                </label>
              </div>
              <div className="text-[11px] font-mono text-slate-400">
                SDK2 SportClient • Watchdog 0.5 с • v_max={settings.real_go2_max_vx} м/с
              </div>
            </div>
            <button
              type="button"
              disabled={modeBusy || systemStatus.active_mode === 'real_go2_edu'}
              onClick={() => void handleSelectProfile('real_go2_edu')}
              className="w-full py-2 rounded-lg bg-slate-800 hover:bg-cyan-600 disabled:opacity-45 text-xs font-semibold text-white transition-colors"
            >
              {systemStatus.active_mode === 'real_go2_edu'
                ? 'Активен'
                : 'Переключить на Go2 EDU (каркас)'}
            </button>
          </div>
        </div>
      </div>
    </div>
  );
};
