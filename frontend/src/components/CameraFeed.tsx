import React, { useEffect, useState } from 'react';
import { Camera, Eye, EyeOff, Maximize2, OctagonAlert, RefreshCw, ShieldAlert } from 'lucide-react';
import { useApp } from '../context/AppContext';

interface CameraFeedProps {
  compact?: boolean;
  className?: string;
}

export const CameraFeed: React.FC<CameraFeedProps> = ({ compact = false, className = '' }) => {
  const { telemetry, systemStatus, setLightbox } = useApp();
  const [overlay, setOverlay] = useState(true);
  const [usePolling, setUsePolling] = useState(false);
  const [pollTick, setPollTick] = useState(0);
  const [frameFailed, setFrameFailed] = useState(false);
  const [streamKey, setStreamKey] = useState(0);

  // Automatic fallback polling if MJPEG stream fails
  useEffect(() => {
    if (!usePolling) return;
    const id = window.setInterval(() => {
      setPollTick((t) => t + 1);
    }, compact ? 1100 : 500);
    return () => window.clearInterval(id);
  }, [usePolling, compact]);

  const overlayParam = overlay ? '1' : '0';
  const imgSrc = usePolling
    ? `/api/v1/camera/latest.jpg?overlay=${overlayParam}&t=${pollTick}`
    : `/api/v1/camera/stream?overlay=${overlayParam}&k=${streamKey}`;

  const handleRetryStream = () => {
    setFrameFailed(false);
    setUsePolling(false);
    setStreamKey((k) => k + 1);
  };

  const handleOpenFullscreen = () => {
    setLightbox({
      title: 'Камера Unitree Go2 EDU — Текущий кадр',
      subtitle: telemetry.progress.current_station_id
        ? `Станция ${telemetry.progress.current_station_id} • ${telemetry.mission_state_ru}`
        : telemetry.mission_state_ru,
      rawUrl: `/api/v1/camera/latest.jpg?overlay=0&t=${Date.now()}`,
      annotatedUrl: `/api/v1/camera/latest.jpg?overlay=1&t=${Date.now()}`,
      initialMode: overlay ? 'annotated' : 'raw',
      metadata: [
        { label: 'Позиция', value: `X=${telemetry.robot.x.toFixed(2)} Y=${telemetry.robot.y.toFixed(2)} м` },
        { label: 'Курс', value: `${Math.round(telemetry.robot.yaw_deg)}°` },
        { label: 'Движок CV', value: `${systemStatus.cv.engine} (${Math.round(systemStatus.cv.avg_ms)} мс)` },
      ],
    });
  };

  return (
    <div
      className={`relative rounded-xl overflow-hidden bg-[#060A12] border border-slate-800/90 flex flex-col ${className}`}
    >
      {/* Top HUD bar */}
      <div className="px-3 py-2 bg-[#0D1526]/95 border-b border-slate-800/80 flex items-center justify-between gap-2">
        <div className="flex items-center gap-2 min-w-0">
          <Camera className="w-3.5 h-3.5 text-cyan-400 shrink-0" />
          <span className="text-xs font-semibold text-slate-100 truncate">
            Фронтальная камера Go2
          </span>
          <span className="inline-flex items-center gap-1 px-1.5 py-0.5 rounded bg-emerald-500/15 border border-emerald-500/30 text-[10px] font-mono text-emerald-300">
            <span className="w-1.5 h-1.5 rounded-full bg-emerald-400 animate-pulse" />
            {usePolling ? 'JPG' : 'LIVE'}
          </span>
        </div>

        <div className="flex items-center gap-1.5 shrink-0">
          <button
            type="button"
            onClick={() => {
              setOverlay((o) => !o);
              setFrameFailed(false);
            }}
            className={`inline-flex items-center gap-1 px-2 py-1 rounded-md border text-[11px] font-medium transition-colors ${
              overlay
                ? 'bg-cyan-500/15 border-cyan-400/40 text-cyan-200'
                : 'bg-slate-800/80 border-slate-700 text-slate-400 hover:text-slate-200'
            }`}
          >
            {overlay ? <Eye className="w-3 h-3" /> : <EyeOff className="w-3 h-3" />}
            <span>CV-разметка {overlay ? 'ВКЛ' : 'ВЫКЛ'}</span>
          </button>

          {!compact && (
            <button
              type="button"
              onClick={handleOpenFullscreen}
              className="p-1 rounded-md bg-slate-800/80 hover:bg-slate-700 border border-slate-700 text-slate-300"
              title="Открыть кадр на весь экран"
            >
              <Maximize2 className="w-3.5 h-3.5" />
            </button>
          )}
        </div>
      </div>

      {/* Camera canvas */}
      <div className={`relative w-full bg-[#050811] flex items-center justify-center overflow-hidden ${compact ? 'aspect-[16/9]' : 'aspect-[16/9]'}`}>
        {!frameFailed ? (
          <img
            key={`${usePolling ? 'poll' : 'mjpeg'}-${overlayParam}-${streamKey}`}
            src={imgSrc}
            alt="Видеопоток фронтальной камеры Go2"
            className="w-full h-full object-cover"
            onLoad={() => setFrameFailed(false)}
            onError={() => {
              if (!usePolling) {
                setUsePolling(true);
              } else {
                setFrameFailed(true);
              }
            }}
          />
        ) : (
          <div className="flex flex-col items-center justify-center text-center p-6 scada-grid-bg w-full h-full">
            <Camera className="w-8 h-8 text-slate-600 mb-2" />
            <div className="text-xs font-semibold text-slate-300">
              Ожидание видеопотока камеры
            </div>
            <div className="text-[11px] text-slate-500 mt-1 max-w-xs">
              Канал /api/v1/camera/stream подключится автоматически при запуске сервера.
            </div>
            <button
              type="button"
              onClick={handleRetryStream}
              className="mt-3 inline-flex items-center gap-1.5 px-2.5 py-1 rounded-md bg-slate-800 hover:bg-slate-700 text-xs text-cyan-300 border border-slate-700"
            >
              <RefreshCw className="w-3 h-3" />
              <span>Повторить подключение</span>
            </button>
          </div>
        )}

        {/* Corner tactical reticles */}
        <div className="pointer-events-none absolute inset-2.5">
          <div className="absolute top-0 left-0 w-3.5 h-3.5 border-t-2 border-l-2 border-cyan-400/50" />
          <div className="absolute top-0 right-0 w-3.5 h-3.5 border-t-2 border-r-2 border-cyan-400/50" />
          <div className="absolute bottom-0 left-0 w-3.5 h-3.5 border-b-2 border-l-2 border-cyan-400/50" />
          <div className="absolute bottom-0 right-0 w-3.5 h-3.5 border-b-2 border-r-2 border-cyan-400/50" />
        </div>

        {/* Bottom HUD telemetry overlay */}
        <div className="pointer-events-none absolute bottom-2 left-2.5 right-2.5 flex items-center justify-between gap-2 text-[10px] font-mono-num">
          <div className="px-2 py-0.5 rounded bg-black/65 backdrop-blur-sm text-slate-200 border border-white/10">
            1280×720 • CV {Math.round(systemStatus.cv.avg_ms)} мс
            {telemetry.progress.current_station_id
              ? ` • Станция ${telemetry.progress.current_station_id}`
              : ''}
          </div>
          <div className="px-2 py-0.5 rounded bg-black/65 backdrop-blur-sm text-cyan-300 border border-cyan-400/20">
            X {telemetry.robot.x.toFixed(1)} • Y {telemetry.robot.y.toFixed(1)} • {Math.round(telemetry.robot.yaw_deg)}°
          </div>
        </div>

        {/* Critical safety overlays */}
        {telemetry.safety.estop_active && (
          <div className="pointer-events-none absolute inset-x-4 top-3 px-3 py-2 rounded-lg bg-red-600/90 border border-red-300/60 text-white text-xs font-bold flex items-center justify-center gap-2 shadow-glowRed">
            <OctagonAlert className="w-4 h-4 shrink-0" />
            <span>БЕЗОПАСНАЯ ОСТАНОВКА (E-STOP) — ДВИЖЕНИЕ ЗАБЛОКИРОВАНО</span>
          </div>
        )}

        {!telemetry.safety.estop_active && telemetry.safety.obstacle_detected && (
          <div className="pointer-events-none absolute inset-x-4 top-3 px-3 py-2 rounded-lg bg-amber-600/90 border border-amber-300/60 text-white text-xs font-bold flex items-center justify-center gap-2">
            <ShieldAlert className="w-4 h-4 shrink-0" />
            <span>
              ПРЕПЯТСТВИЕ {telemetry.safety.obstacle_distance_m?.toFixed(2) ?? '1.00'} м • Ожидание{' '}
              {telemetry.safety.obstacle_wait_elapsed_s.toFixed(1)} / {telemetry.safety.obstacle_wait_limit_s.toFixed(1)} с
            </span>
          </div>
        )}
      </div>
    </div>
  );
};
