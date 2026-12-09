import React, { useEffect, useRef, useState } from 'react';
import { Camera, Eye, EyeOff, Maximize2, OctagonAlert, RefreshCw, ShieldAlert } from 'lucide-react';
import { useApp } from '../context/AppContext';

const BLANK_GIF =
  'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';

interface CameraFeedProps {
  compact?: boolean;
  className?: string;
}

export const CameraFeed: React.FC<CameraFeedProps> = ({ compact = false, className = '' }) => {
  const { telemetry, systemStatus, setLightbox } = useApp();
  const [overlay, setOverlay] = useState(true);
  // Default to chained double-buffered latest.jpg polling so Chrome never leaks
  // long-lived HTTP/1.1 MJPEG sockets across tab switches.
  const [streamMode, setStreamMode] = useState<'jpg' | 'mjpeg'>('jpg');
  const [displaySrc, setDisplaySrc] = useState<string | null>(null);
  const [frameFailed, setFrameFailed] = useState(false);
  const [retrySeed, setRetrySeed] = useState(0);

  const mjpegImgRef = useRef<HTMLImageElement | null>(null);
  const mountIdRef = useRef<string>(`${Date.now()}-${Math.random().toString(36).slice(2, 7)}`);

  const overlayParam = overlay ? '1' : '0';

  // Chained double-buffered /api/v1/camera/latest.jpg loader (zero flicker, zero socket leak)
  useEffect(() => {
    if (streamMode !== 'jpg') return;

    let cancelled = false;
    let timerId: number | null = null;
    let seq = 0;
    let consecutiveErrors = 0;
    let activeLoader: HTMLImageElement | null = null;
    const intervalMs = compact
      ? 650
      : systemStatus.active_mode === 'isaac'
        ? 150
        : 220;

    const loadNext = () => {
      if (cancelled) return;
      seq += 1;
      const url = `/api/v1/camera/latest.jpg?overlay=${overlayParam}&t=${Date.now()}_${seq}`;
      const loader = new Image();
      activeLoader = loader;

      loader.onload = () => {
        if (cancelled) return;
        consecutiveErrors = 0;
        setDisplaySrc(url);
        setFrameFailed(false);
        timerId = window.setTimeout(loadNext, intervalMs);
      };

      loader.onerror = () => {
        if (cancelled) return;
        consecutiveErrors += 1;
        if (consecutiveErrors >= 2) {
          setFrameFailed(true);
        }
        timerId = window.setTimeout(loadNext, 1400);
      };

      loader.src = url;
    };

    loadNext();

    return () => {
      cancelled = true;
      if (timerId !== null) window.clearTimeout(timerId);
      if (activeLoader) {
        activeLoader.onload = null;
        activeLoader.onerror = null;
        activeLoader.src = BLANK_GIF;
        activeLoader = null;
      }
    };
  }, [compact, overlayParam, retrySeed, streamMode, systemStatus.active_mode]);

  // Explicit MJPEG teardown on unmount / mode change to abort HTTP/1.1 stream cleanly in Chrome
  useEffect(() => {
    if (streamMode !== 'mjpeg') return;
    const imgEl = mjpegImgRef.current;
    return () => {
      if (imgEl) {
        imgEl.src = BLANK_GIF;
      }
    };
  }, [overlayParam, retrySeed, streamMode]);

  const mjpegSrc = `/api/v1/camera/stream?overlay=${overlayParam}&sid=${mountIdRef.current}_${retrySeed}`;

  const handleRetryStream = () => {
    setFrameFailed(false);
    setRetrySeed((k) => k + 1);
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
      <div className="px-3 py-2 bg-[#0D1526]/95 border-b border-slate-800/80 flex items-center justify-between gap-2 min-w-0">
        <div className="flex items-center gap-2 min-w-0">
          <Camera className="w-3.5 h-3.5 text-cyan-400 shrink-0" />
          <span className="hidden 2xl:inline text-xs font-semibold text-slate-100 truncate">
            Камера Go2
          </span>
          {systemStatus.active_mode === 'isaac' ? (
            <div className="inline-flex items-center gap-1.5 min-w-0">
              <span
                className="inline-flex items-center gap-1.5 px-2 py-0.5 rounded-md bg-emerald-500/20 border border-emerald-400/50 text-[10px] font-bold tracking-wide text-emerald-200 whitespace-nowrap"
                title={
                  systemStatus.isaac_sim.connected && systemStatus.robot_connected
                    ? `Живой поток 3D PTZ из Isaac Sim (порт ${systemStatus.isaac_sim.camera_http_port ?? 8765})`
                    : 'Режим Isaac Sim выбран, ожидание подключения 3D-адаптера'
                }
              >
                <span
                  className={`w-1.5 h-1.5 rounded-full ${
                    systemStatus.isaac_sim.connected && systemStatus.robot_connected
                      ? 'bg-emerald-400 animate-pulse'
                      : 'bg-amber-400/70'
                  }`}
                />
                <span>
                  {systemStatus.isaac_sim.connected && systemStatus.robot_connected
                    ? '3D ISAAC PTZ • LIVE'
                    : 'ISAAC 3D • ПОДКЛЮЧЕНИЕ'}
                </span>
              </span>
              {(!systemStatus.isaac_sim.connected || !systemStatus.robot_connected) && (
                <span className="inline-flex items-center px-1.5 py-0.5 rounded bg-slate-800/90 border border-amber-400/40 text-[10px] font-mono text-amber-300 whitespace-nowrap">
                  офлайн
                </span>
              )}
            </div>
          ) : systemStatus.active_mode === 'mock' ? (
            <span
              className="inline-flex items-center gap-1.5 px-2 py-0.5 rounded-md bg-amber-500/15 border border-amber-400/45 text-[10px] font-bold tracking-wide text-amber-200 whitespace-nowrap"
              title="Автономный демонстрационный стенд без 3D-рендера Isaac Sim"
            >
              <span className="w-1.5 h-1.5 rounded-full bg-amber-400" />
              <span>АВТОНОМНЫЙ СТЕНД (БЕЗ 3D)</span>
            </span>
          ) : (
            <span className="inline-flex items-center gap-1.5 px-2 py-0.5 rounded-md bg-violet-500/20 border border-violet-400/45 text-[10px] font-bold tracking-wide text-violet-200 whitespace-nowrap">
              <span className="w-1.5 h-1.5 rounded-full bg-violet-400" />
              <span>GO2 EDU • REAL</span>
            </span>
          )}
        </div>

        <div className="flex items-center gap-1.5 shrink-0">
          {!compact && (
            <button
              type="button"
              onClick={() => {
                setFrameFailed(false);
                setStreamMode((m) => (m === 'jpg' ? 'mjpeg' : 'jpg'));
                setRetrySeed((k) => k + 1);
              }}
              title="Переключить транспорт видео (безопасный JPG / потоковый MJPEG)"
              className="px-2 py-1 rounded-md border border-slate-700 bg-slate-800/80 hover:bg-slate-700 text-[10px] font-mono text-slate-300"
            >
              {streamMode === 'jpg' ? 'JPG' : 'MJPEG'}
            </button>
          )}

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
      <div className="relative w-full bg-[#050811] flex items-center justify-center overflow-hidden aspect-[16/9]">
        {streamMode === 'mjpeg' && !frameFailed ? (
          <img
            ref={mjpegImgRef}
            key={`mjpeg-${overlayParam}-${retrySeed}`}
            src={mjpegSrc}
            alt="Видеопоток фронтальной камеры Go2"
            className="w-full h-full object-cover"
            onLoad={() => setFrameFailed(false)}
            onError={() => {
              setStreamMode('jpg');
            }}
          />
        ) : !frameFailed && displaySrc ? (
          <img
            src={displaySrc}
            alt="Видеопоток фронтальной камеры Go2"
            className="w-full h-full object-cover"
          />
        ) : !frameFailed ? (
          <div className="flex flex-col items-center justify-center text-center p-6 scada-grid-bg w-full h-full">
            <Camera className="w-7 h-7 text-cyan-400/60 animate-pulse mb-2" />
            <div className="text-xs text-slate-400">Подключение к камере Go2...</div>
          </div>
        ) : (
          <div className="flex flex-col items-center justify-center text-center p-6 scada-grid-bg w-full h-full">
            <Camera className="w-8 h-8 text-slate-600 mb-2" />
            <div className="text-xs font-semibold text-slate-300">
              Ожидание видеопотока камеры
            </div>
            <div className="text-[11px] text-slate-500 mt-1 max-w-xs">
              Канал /api/v1/camera/latest.jpg подключится автоматически при запуске сервера.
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
            {overlay ? 'CV ВКЛ' : 'RAW'} • {Math.round(systemStatus.cv.avg_ms)} мс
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
