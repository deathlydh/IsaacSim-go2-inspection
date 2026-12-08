import React, { useEffect, useState } from 'react';
import { Eye, Image as ImageIcon, RotateCcw, X, ZoomIn, ZoomOut } from 'lucide-react';
import { useApp } from '../context/AppContext';

export const LightboxModal: React.FC = () => {
  const { lightbox, setLightbox } = useApp();
  const [mode, setMode] = useState<'annotated' | 'raw'>('annotated');
  const [zoom, setZoom] = useState(1);

  useEffect(() => {
    if (!lightbox) return;
    setMode(
      lightbox.initialMode ??
        (lightbox.annotatedUrl ? 'annotated' : 'raw')
    );
    setZoom(1);
  }, [lightbox]);

  useEffect(() => {
    if (!lightbox) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') setLightbox(null);
      if (e.key === '+' || e.key === '=') setZoom((z) => Math.min(3.5, +(z + 0.25).toFixed(2)));
      if (e.key === '-') setZoom((z) => Math.max(0.5, +(z - 0.25).toFixed(2)));
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [lightbox, setLightbox]);

  if (!lightbox) return null;

  const currentUrl =
    mode === 'annotated'
      ? lightbox.annotatedUrl || lightbox.rawUrl
      : lightbox.rawUrl || lightbox.annotatedUrl;

  const hasBoth = Boolean(lightbox.rawUrl && lightbox.annotatedUrl);

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center p-4">
      <div
        className="absolute inset-0 bg-black/80 backdrop-blur-md"
        onClick={() => setLightbox(null)}
      />

      <div className="relative w-full max-w-5xl max-h-[92vh] rounded-2xl bg-[#0D1426] border border-slate-700/80 shadow-2xl flex flex-col overflow-hidden">
        {/* Top bar */}
        <div className="px-5 py-3.5 border-b border-slate-800 flex items-center justify-between gap-4 flex-wrap">
          <div>
            <h3 className="text-sm font-bold text-white">{lightbox.title}</h3>
            {lightbox.subtitle && (
              <p className="text-xs text-slate-400 mt-0.5">{lightbox.subtitle}</p>
            )}
          </div>

          <div className="flex items-center gap-2">
            {/* Original / Annotated switch */}
            <div className="inline-flex rounded-lg bg-slate-900 p-0.5 border border-slate-700/80">
              <button
                type="button"
                disabled={!lightbox.rawUrl}
                onClick={() => setMode('raw')}
                className={`inline-flex items-center gap-1.5 px-2.5 py-1 rounded-md text-xs font-medium transition-colors ${
                  mode === 'raw'
                    ? 'bg-cyan-600 text-white'
                    : 'text-slate-400 hover:text-slate-200 disabled:opacity-40'
                }`}
              >
                <ImageIcon className="w-3.5 h-3.5" />
                <span>Оригинал</span>
              </button>
              <button
                type="button"
                disabled={!lightbox.annotatedUrl}
                onClick={() => setMode('annotated')}
                className={`inline-flex items-center gap-1.5 px-2.5 py-1 rounded-md text-xs font-medium transition-colors ${
                  mode === 'annotated'
                    ? 'bg-cyan-600 text-white'
                    : 'text-slate-400 hover:text-slate-200 disabled:opacity-40'
                }`}
              >
                <Eye className="w-3.5 h-3.5" />
                <span>Разметка CV</span>
              </button>
            </div>

            {/* Zoom controls */}
            <div className="inline-flex items-center gap-1 rounded-lg bg-slate-900 px-1.5 py-1 border border-slate-700/80">
              <button
                type="button"
                onClick={() => setZoom((z) => Math.max(0.5, +(z - 0.25).toFixed(2)))}
                className="p-1 text-slate-300 hover:text-white rounded hover:bg-slate-800"
                title="Уменьшить"
              >
                <ZoomOut className="w-3.5 h-3.5" />
              </button>
              <span className="font-mono-num text-xs text-slate-200 min-w-[44px] text-center">
                {Math.round(zoom * 100)}%
              </span>
              <button
                type="button"
                onClick={() => setZoom((z) => Math.min(3.5, +(z + 0.25).toFixed(2)))}
                className="p-1 text-slate-300 hover:text-white rounded hover:bg-slate-800"
                title="Увеличить"
              >
                <ZoomIn className="w-3.5 h-3.5" />
              </button>
              <button
                type="button"
                onClick={() => setZoom(1)}
                className="p-1 text-slate-400 hover:text-white rounded hover:bg-slate-800"
                title="Сбросить масштаб"
              >
                <RotateCcw className="w-3.5 h-3.5" />
              </button>
            </div>

            <button
              type="button"
              onClick={() => setLightbox(null)}
              className="p-1.5 rounded-lg text-slate-400 hover:text-white hover:bg-slate-800"
              aria-label="Закрыть просмотр"
            >
              <X className="w-5 h-5" />
            </button>
          </div>
        </div>

        {/* Viewport */}
        <div
          className="flex-1 bg-[#070B14] overflow-auto flex items-center justify-center p-4 min-h-[380px]"
          onWheel={(e) => {
            if (e.ctrlKey || e.deltaY !== 0) {
              setZoom((z) =>
                Math.min(3.5, Math.max(0.5, +(z + (e.deltaY < 0 ? 0.15 : -0.15)).toFixed(2)))
              );
            }
          }}
        >
          {currentUrl ? (
            <img
              src={currentUrl}
              alt={lightbox.title}
              style={{ transform: `scale(${zoom})`, transformOrigin: 'center center' }}
              className="max-h-[66vh] max-w-full object-contain rounded-lg border border-slate-800 transition-transform duration-150 select-none"
            />
          ) : (
            <div className="text-sm text-slate-500">Изображение недоступно</div>
          )}
        </div>

        {/* Metadata bar */}
        {lightbox.metadata && lightbox.metadata.length > 0 && (
          <div className="px-5 py-3 bg-[#10182B] border-t border-slate-800 flex items-center justify-between flex-wrap gap-3">
            <div className="flex items-center flex-wrap gap-x-5 gap-y-1.5">
              {lightbox.metadata.map((m) => (
                <div key={m.label} className="text-xs">
                  <span className="text-slate-500 mr-1.5">{m.label}:</span>
                  <span className="font-mono-num text-slate-200 font-medium">{m.value}</span>
                </div>
              ))}
            </div>
            {hasBoth && (
              <span className="text-[11px] text-slate-500">
                Колесо мыши: масштаб • Esc: закрыть
              </span>
            )}
          </div>
        )}
      </div>
    </div>
  );
};
