import React, { useCallback, useEffect, useRef, useState } from 'react';
import { Maximize, Minus, Plus, RotateCcw } from 'lucide-react';
import { THRESHOLD_META, ZONE_META } from '../constants/factory';
import type { FactoryMapData, RouteWaypoint, Station, TelemetryFrame } from '../types/api';

export interface MapLayerOptions {
  showSlam: boolean;
  showRoutes: boolean;
  showLidar: boolean;
  showZoneLabels: boolean;
}

interface FactoryMapCanvasProps {
  mapData: FactoryMapData;
  stations: Station[];
  telemetry: TelemetryFrame;
  layers?: MapLayerOptions;
  selectedStationId?: string | null;
  onSelectStation?: (stationId: string) => void;
  editorWaypoints?: RouteWaypoint[] | null;
  interactive?: boolean;
  compact?: boolean;
  className?: string;
}

const DEFAULT_LAYERS: MapLayerOptions = {
  showSlam: false,
  showRoutes: true,
  showLidar: true,
  showZoneLabels: true,
};

export const FactoryMapCanvas: React.FC<FactoryMapCanvasProps> = ({
  mapData,
  stations,
  telemetry,
  layers = DEFAULT_LAYERS,
  selectedStationId = null,
  onSelectStation,
  editorWaypoints = null,
  interactive = true,
  compact = false,
  className = '',
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const slamImgRef = useRef<HTMLImageElement | null>(null);
  const slamReadyRef = useRef(false);

  const [view, setView] = useState({ zoom: 1, panX: 0, panY: 0 });
  const viewRef = useRef(view);
  viewRef.current = view;

  const [hoverCoords, setHoverCoords] = useState<{ x: number; y: number } | null>(null);
  const [hoveredStationId, setHoveredStationId] = useState<string | null>(null);
  const hoveredStationRef = useRef<string | null>(null);
  hoveredStationRef.current = hoveredStationId;

  const dragRef = useRef<{ dragging: boolean; moved: boolean; startX: number; startY: number; origPanX: number; origPanY: number }>({
    dragging: false,
    moved: false,
    startX: 0,
    startY: 0,
    origPanX: 0,
    origPanY: 0,
  });

  // Load SLAM occupancy image once if URL present
  useEffect(() => {
    if (!mapData.slam_image_url) {
      slamReadyRef.current = false;
      slamImgRef.current = null;
      return;
    }
    const img = new Image();
    img.crossOrigin = 'anonymous';
    img.onload = () => {
      slamImgRef.current = img;
      slamReadyRef.current = true;
    };
    img.onerror = () => {
      slamReadyRef.current = false;
      slamImgRef.current = null;
    };
    img.src = mapData.slam_image_url;
  }, [mapData.slam_image_url]);

  // Compute world <-> canvas transform
  const getTransform = useCallback(
    (width: number, height: number) => {
      const [xmin, xmax, ymin, ymax] = mapData.bounds;
      const worldW = xmax - xmin;
      const worldH = ymax - ymin;
      const pad = compact ? 16 : 28;
      const baseScale = Math.min((width - pad * 2) / worldW, (height - pad * 2) / worldH);
      const scale = baseScale * viewRef.current.zoom;
      const cx = width / 2 + viewRef.current.panX;
      const cy = height / 2 + viewRef.current.panY;
      const worldCx = (xmin + xmax) / 2;
      const worldCy = (ymin + ymax) / 2;

      const toScreen = (wx: number, wy: number): [number, number] => [
        cx + (wx - worldCx) * scale,
        cy - (wy - worldCy) * scale,
      ];
      const toWorld = (sx: number, sy: number): [number, number] => [
        worldCx + (sx - cx) / scale,
        worldCy - (sy - cy) / scale,
      ];
      return { scale, toScreen, toWorld };
    },
    [compact, mapData.bounds]
  );

  // Main 60 FPS render loop
  useEffect(() => {
    let rafId = 0;

    const draw = (now: number) => {
      const canvas = canvasRef.current;
      const container = containerRef.current;
      if (!canvas || !container) {
        rafId = window.requestAnimationFrame(draw);
        return;
      }

      const rect = container.getBoundingClientRect();
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(100, Math.floor(rect.width));
      const h = Math.max(100, Math.floor(rect.height));

      if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
        canvas.width = Math.floor(w * dpr);
        canvas.height = Math.floor(h * dpr);
      }

      const ctx = canvas.getContext('2d');
      if (!ctx) {
        rafId = window.requestAnimationFrame(draw);
        return;
      }

      ctx.save();
      ctx.scale(dpr, dpr);

      // Background canvas
      ctx.fillStyle = '#070B14';
      ctx.fillRect(0, 0, w, h);

      const { scale, toScreen } = getTransform(w, h);
      const [xmin, xmax, ymin, ymax] = mapData.bounds;
      const [x0, y1] = toScreen(xmin, ymax);
      const [x1, y0] = toScreen(xmax, ymin);
      const hallW = x1 - x0;
      const hallH = y0 - y1;

      // Factory interior floor
      ctx.fillStyle = '#0C1322';
      ctx.fillRect(x0, y1, hallW, hallH);

      // Metric grid (every 2m)
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.065)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let gx = Math.ceil(xmin / 2) * 2; gx <= xmax; gx += 2) {
        const [sx] = toScreen(gx, 0);
        ctx.moveTo(sx, y1);
        ctx.lineTo(sx, y0);
      }
      for (let gy = Math.ceil(ymin / 2) * 2; gy <= ymax; gy += 2) {
        const [, sy] = toScreen(0, gy);
        ctx.moveTo(x0, sy);
        ctx.lineTo(x1, sy);
      }
      ctx.stroke();

      // Optional SLAM occupancy layer
      if (layers.showSlam && slamReadyRef.current && slamImgRef.current) {
        ctx.save();
        ctx.globalAlpha = 0.42;
        if (mapData.slam_meta) {
          const { origin_x, origin_y, width_px, height_px, resolution_m } = mapData.slam_meta;
          const slamW = width_px * resolution_m;
          const slamH = height_px * resolution_m;
          const [sx0, syTop] = toScreen(origin_x, origin_y + slamH);
          const [sx1, syBot] = toScreen(origin_x + slamW, origin_y);
          ctx.drawImage(slamImgRef.current, sx0, syTop, sx1 - sx0, syBot - syTop);
        } else {
          ctx.drawImage(slamImgRef.current, x0, y1, hallW, hallH);
        }
        ctx.restore();
      }

      // 4 Functional Zones
      for (const z of mapData.zones) {
        const [zx0, zx1, zy0, zy1] = z.bounds;
        const [sx0, syTop] = toScreen(zx0, zy1);
        const [sx1, syBot] = toScreen(zx1, zy0);
        const meta = ZONE_META[z.code] ?? ZONE_META.receiving;

        ctx.fillStyle = meta.bg;
        ctx.fillRect(sx0, syTop, sx1 - sx0, syBot - syTop);

        ctx.strokeStyle = `${meta.color}40`;
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.strokeRect(sx0, syTop, sx1 - sx0, syBot - syTop);
        ctx.setLineDash([]);

        if (layers.showZoneLabels) {
          ctx.font = compact
            ? '600 9px Inter, Segoe UI, sans-serif'
            : '700 10.5px Inter, Segoe UI, sans-serif';
          ctx.fillStyle = `${meta.color}D8`;

          // Position each zone label inside clear open space away from stations & walls
          if (z.code === 'receiving') {
            ctx.textAlign = 'right';
            ctx.textBaseline = 'top';
            ctx.fillText(z.label_ru.toUpperCase(), sx1 - 8, syTop + 6);
          } else if (z.code === 'electrical') {
            ctx.textAlign = 'right';
            ctx.textBaseline = 'bottom';
            ctx.fillText(z.label_ru.toUpperCase(), sx1 - 10, syBot - Math.max(13, 0.42 * scale));
          } else if (z.code === 'water') {
            ctx.textAlign = 'left';
            ctx.textBaseline = 'bottom';
            ctx.fillText(z.label_ru.toUpperCase(), sx0 + 8, syBot - 5);
          } else {
            ctx.textAlign = 'left';
            ctx.textBaseline = 'top';
            ctx.fillText(z.label_ru.toUpperCase(), sx0 + 8, syTop + 6);
          }
        }
      }

      // Structural walls, equipment, racks, dock pad
      for (const ob of mapData.obstacles) {
        const [sx0, syTop] = toScreen(ob.x - ob.w / 2, ob.y + ob.h / 2);
        const [sx1, syBot] = toScreen(ob.x + ob.w / 2, ob.y - ob.h / 2);
        const rw = sx1 - sx0;
        const rh = syBot - syTop;

        if (ob.kind === 'wall') {
          ctx.fillStyle = '#334155';
          ctx.strokeStyle = '#64748B';
        } else if (ob.kind === 'dock') {
          ctx.fillStyle = 'rgba(16, 185, 129, 0.22)';
          ctx.strokeStyle = 'rgba(16, 185, 129, 0.7)';
        } else if (ob.kind === 'guard') {
          ctx.fillStyle = 'rgba(245, 158, 11, 0.35)';
          ctx.strokeStyle = 'rgba(245, 158, 11, 0.75)';
        } else if (ob.kind === 'rack') {
          ctx.fillStyle = 'rgba(30, 41, 59, 0.9)';
          ctx.strokeStyle = 'rgba(100, 116, 139, 0.45)';
        } else {
          ctx.fillStyle = 'rgba(23, 37, 64, 0.92)';
          ctx.strokeStyle = 'rgba(56, 189, 248, 0.28)';
        }
        ctx.lineWidth = 1.2;
        ctx.fillRect(sx0, syTop, rw, rh);
        ctx.strokeRect(sx0, syTop, rw, rh);

        if (!compact && ob.label && rw > 54 && rh > 22) {
          ctx.font = '500 9.5px Inter, Segoe UI, sans-serif';
          ctx.fillStyle = 'rgba(203, 213, 225, 0.7)';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText(ob.label, (sx0 + sx1) / 2, (syTop + syBot) / 2);
        }
      }

      // Outer factory perimeter walls
      ctx.strokeStyle = '#475569';
      ctx.lineWidth = 2.5;
      ctx.strokeRect(x0, y1, hallW, hallH);

      // Route polylines (primary & southern bypass)
      if (layers.showRoutes && !editorWaypoints) {
        if (mapData.routes.bypass.length >= 2) {
          ctx.save();
          ctx.strokeStyle = 'rgba(245, 158, 11, 0.42)';
          ctx.lineWidth = compact ? 1.5 : 2;
          ctx.setLineDash([6, 5]);
          ctx.beginPath();
          mapData.routes.bypass.forEach(([px, py], i) => {
            const [sx, sy] = toScreen(px, py);
            if (i === 0) ctx.moveTo(sx, sy);
            else ctx.lineTo(sx, sy);
          });
          ctx.stroke();
          ctx.restore();
        }

        if (mapData.routes.primary.length >= 2) {
          ctx.save();
          ctx.strokeStyle = 'rgba(6, 182, 212, 0.34)';
          ctx.lineWidth = compact ? 1.5 : 2;
          ctx.setLineDash([4, 4]);
          ctx.beginPath();
          mapData.routes.primary.forEach(([px, py], i) => {
            const [sx, sy] = toScreen(px, py);
            if (i === 0) ctx.moveTo(sx, sy);
            else ctx.lineTo(sx, sy);
          });
          ctx.stroke();
          ctx.restore();
        }
      }

      // Editor numbered route trajectory preview
      if (editorWaypoints && editorWaypoints.length > 0) {
        const enabled = editorWaypoints.filter((w) => w.enabled);
        if (enabled.length > 0) {
          ctx.save();
          ctx.strokeStyle = '#06B6D4';
          ctx.lineWidth = 2.4;
          ctx.beginPath();
          const [dockSx, dockSy] = toScreen(mapData.dock_xy[0], mapData.dock_xy[1]);
          ctx.moveTo(dockSx, dockSy);
          for (const wp of enabled) {
            const [sx, sy] = toScreen(wp.x, wp.y);
            ctx.lineTo(sx, sy);
          }
          ctx.lineTo(dockSx, dockSy);
          ctx.stroke();

          // Direction ticks & numbered circles
          enabled.forEach((wp, idx) => {
            const [sx, sy] = toScreen(wp.x, wp.y);
            ctx.beginPath();
            ctx.arc(sx, sy, 10, 0, Math.PI * 2);
            ctx.fillStyle = selectedStationId === wp.station_id ? '#06B6D4' : '#0F172A';
            ctx.fill();
            ctx.lineWidth = 2;
            ctx.strokeStyle = '#22D3EE';
            ctx.stroke();

            ctx.font = '700 10px JetBrains Mono, monospace';
            ctx.fillStyle = selectedStationId === wp.station_id ? '#090D16' : '#E0F2FE';
            ctx.textAlign = 'center';
            ctx.textBaseline = 'middle';
            ctx.fillText(String(idx + 1), sx, sy + 0.5);
          });
          ctx.restore();
        }
      }

      // Active dynamic navigation path
      if (!editorWaypoints && telemetry.active_path.length >= 2) {
        ctx.save();
        ctx.strokeStyle = telemetry.safety.rerouting ? '#F59E0B' : '#22D3EE';
        ctx.lineWidth = compact ? 2 : 3;
        ctx.shadowColor = telemetry.safety.rerouting ? 'rgba(245, 158, 11, 0.55)' : 'rgba(34, 211, 238, 0.55)';
        ctx.shadowBlur = 8;
        ctx.beginPath();
        telemetry.active_path.forEach(([px, py], i) => {
          const [sx, sy] = toScreen(px, py);
          if (i === 0) ctx.moveTo(sx, sy);
          else ctx.lineTo(sx, sy);
        });
        ctx.stroke();
        ctx.restore();
      }

      // Charging Dock marker [-12.0, -8.3]
      {
        const [dx, dy] = toScreen(mapData.dock_xy[0], mapData.dock_xy[1]);
        ctx.save();
        ctx.fillStyle = telemetry.battery.charging
          ? 'rgba(16, 185, 129, 0.35)'
          : 'rgba(16, 185, 129, 0.14)';
        ctx.strokeStyle = '#10B981';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.roundRect(dx - 11, dy - 11, 22, 22, 5);
        ctx.fill();
        ctx.stroke();

        // Lightning glyph
        ctx.fillStyle = '#34D399';
        ctx.font = '700 11px Inter, sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText('⚡', dx, dy + 0.5);

        if (!compact) {
          ctx.font = '600 9px JetBrains Mono, monospace';
          ctx.fillStyle = '#6EE7B7';
          ctx.fillText('ДОК', dx, dy + 19);
        }
        ctx.restore();
      }

      // 16 Stations as traffic-light markers
      const pulse = 0.5 + 0.5 * Math.sin(now / 260);
      for (const st of stations) {
        const [sx, sy] = toScreen(st.face_x, st.face_y);
        const [stopSx, stopSy] = toScreen(st.stop_x, st.stop_y);
        const isCurrent = telemetry.progress.current_station_id === st.id;
        const isSelected = selectedStationId === st.id;
        const isHovered = hoveredStationRef.current === st.id;

        const isUnreachable =
          st.status === 'unreachable' ||
          telemetry.progress.unreachable_station_ids?.includes(st.id);

        let color = '#64748B';
        if (isUnreachable) {
          color = '#F97316';
        } else if (st.status && st.status !== 'idle' && st.status in THRESHOLD_META) {
          color = THRESHOLD_META[st.status as keyof typeof THRESHOLD_META].color;
        }

        // Subtle sightline from stop pose to station face
        if (!compact) {
          ctx.strokeStyle = `${color}45`;
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(stopSx, stopSy);
          ctx.lineTo(sx, sy);
          ctx.stroke();
        }

        // Outer halo for active / selected / alarm stations
        if (isCurrent || isSelected || st.status === 'alarm') {
          ctx.beginPath();
          ctx.arc(sx, sy, (compact ? 9 : 13) + pulse * 4, 0, Math.PI * 2);
          ctx.fillStyle = isCurrent
            ? `rgba(6, 182, 212, ${0.18 + pulse * 0.16})`
            : st.status === 'alarm'
              ? `rgba(239, 68, 68, ${0.18 + pulse * 0.18})`
              : 'rgba(6, 182, 212, 0.25)';
          ctx.fill();
        }

        // Station node circle
        const r = compact ? 5.5 : isSelected || isHovered ? 9.5 : 8;
        ctx.beginPath();
        ctx.arc(sx, sy, r, 0, Math.PI * 2);
        ctx.fillStyle = '#0B1120';
        ctx.fill();
        ctx.lineWidth = isSelected ? 2.8 : 2.2;
        ctx.strokeStyle = isSelected ? '#22D3EE' : color;
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(sx, sy, r * 0.48, 0, Math.PI * 2);
        ctx.fillStyle = color;
        ctx.fill();

        // Station ID label
        if (!compact || isCurrent || st.status === 'alarm' || st.status === 'warning') {
          ctx.font = `${isSelected || isCurrent ? '700' : '600'} ${compact ? 8.5 : 10}px JetBrains Mono, monospace`;
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          const labelY = st.zone === 'electrical' ? sy - 16 : st.zone === 'water' ? sy + 16 : sy - 15;
          const labelX = st.zone === 'receiving' ? sx + 22 : st.zone === 'air' ? sx - 22 : sx;
          const labelPosY = st.zone === 'receiving' || st.zone === 'air' ? sy : labelY;

          // Pill backing for legibility
          const tw = ctx.measureText(st.id).width + 8;
          ctx.fillStyle = isSelected ? 'rgba(6, 182, 212, 0.92)' : 'rgba(9, 13, 22, 0.85)';
          ctx.beginPath();
          ctx.roundRect(labelX - tw / 2, labelPosY - 7, tw, 14, 3);
          ctx.fill();

          ctx.fillStyle = isSelected ? '#090D16' : '#E2E8F0';
          ctx.fillText(st.id, labelX, labelPosY + 0.5);
        }
      }

      // Live LiDAR point cloud (/scan)
      if (layers.showLidar && telemetry.lidar_points.length > 0 && !editorWaypoints) {
        ctx.fillStyle = 'rgba(34, 211, 238, 0.82)';
        for (const [lx, ly] of telemetry.lidar_points) {
          const [sx, sy] = toScreen(lx, ly);
          ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
        }
      }

      // Dynamic Obstacle (Human Worker) + Pulsing 1.0 m Safety Ring + Live Wait Timer!
      if (telemetry.safety.obstacle_detected && !editorWaypoints) {
        let ox = telemetry.safety.obstacle_xy?.[0];
        let oy = telemetry.safety.obstacle_xy?.[1];
        if (ox === undefined || oy === undefined) {
          const rad = (telemetry.robot.yaw_deg * Math.PI) / 180;
          const dist = telemetry.safety.obstacle_distance_m ?? 1.15;
          ox = telemetry.robot.x + Math.cos(rad) * dist;
          oy = telemetry.robot.y + Math.sin(rad) * dist;
        }
        const [osx, osy] = toScreen(ox, oy);
        const safetyRingPx = Math.max(18, 1.0 * scale);

        // Pulsing 1.0 m safety radius fill & dashed ring
        ctx.save();
        ctx.beginPath();
        ctx.arc(osx, osy, safetyRingPx, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(239, 68, 68, ${0.14 + pulse * 0.14})`;
        ctx.fill();
        ctx.lineWidth = 2;
        ctx.strokeStyle = `rgba(248, 113, 113, ${0.7 + pulse * 0.3})`;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);

        // Expanding radar pulse ring
        const expandR = safetyRingPx * (0.65 + ((now % 1400) / 1400) * 0.55);
        const expandAlpha = 1 - (now % 1400) / 1400;
        ctx.beginPath();
        ctx.arc(osx, osy, expandR, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(239, 68, 68, ${expandAlpha * 0.7})`;
        ctx.lineWidth = 1.5;
        ctx.stroke();

        // Worker marker icon
        ctx.beginPath();
        ctx.arc(osx, osy, 9, 0, Math.PI * 2);
        ctx.fillStyle = '#EF4444';
        ctx.fill();
        ctx.lineWidth = 2;
        ctx.strokeStyle = '#FEE2E2';
        ctx.stroke();

        ctx.fillStyle = '#FFFFFF';
        ctx.font = '700 10px Inter, sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText('!', osx, osy + 0.5);

        // Live countdown / elapsed badge
        const timerText = `Ожидание: ${telemetry.safety.obstacle_wait_elapsed_s.toFixed(1)} / ${telemetry.safety.obstacle_wait_limit_s.toFixed(1)} с`;
        ctx.font = '700 11px JetBrains Mono, monospace';
        const badgeW = ctx.measureText(timerText).width + 18;
        const bx = osx - badgeW / 2;
        const by = osy - safetyRingPx - 28;
        ctx.fillStyle = 'rgba(153, 27, 27, 0.94)';
        ctx.strokeStyle = '#FCA5A5';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.roundRect(bx, by, badgeW, 22, 6);
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = '#FFFFFF';
        ctx.fillText(timerText, osx, by + 11.5);
        ctx.restore();
      }

      // Live Go2 Robot Marker with Heading Arrow + Camera FOV Cone
      if (!editorWaypoints) {
        const [rx, ry] = toScreen(telemetry.robot.x, telemetry.robot.y);
        const headingRad = (-telemetry.robot.yaw_deg * Math.PI) / 180;
        const fovLen = Math.max(26, 2.3 * scale);
        const fovHalf = (28 * Math.PI) / 180;

        ctx.save();
        ctx.translate(rx, ry);
        ctx.rotate(headingRad);

        // Camera FOV cone
        const fovGrad = ctx.createRadialGradient(0, 0, 4, 0, 0, fovLen);
        fovGrad.addColorStop(0, 'rgba(6, 182, 212, 0.36)');
        fovGrad.addColorStop(1, 'rgba(6, 182, 212, 0.02)');
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.arc(0, 0, fovLen, -fovHalf, fovHalf);
        ctx.closePath();
        ctx.fillStyle = fovGrad;
        ctx.fill();

        // Robot localization ring
        ctx.beginPath();
        ctx.arc(0, 0, compact ? 10 : 14, 0, Math.PI * 2);
        ctx.strokeStyle = telemetry.safety.estop_active
          ? '#EF4444'
          : !telemetry.robot.localization_ok
            ? '#F59E0B'
            : `rgba(34, 211, 238, ${0.4 + pulse * 0.4})`;
        ctx.lineWidth = 1.8;
        ctx.stroke();

        // Go2 chassis rounded body
        const bw = compact ? 12 : 16;
        const bh = compact ? 7.5 : 10;
        ctx.fillStyle = telemetry.safety.estop_active ? '#DC2626' : '#0EA5E9';
        ctx.strokeStyle = '#E0F2FE';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.roundRect(-bw / 2, -bh / 2, bw, bh, 3);
        ctx.fill();
        ctx.stroke();

        // Heading nose arrow
        ctx.beginPath();
        ctx.moveTo(bw / 2 + 5, 0);
        ctx.lineTo(bw / 2 - 1, -4);
        ctx.lineTo(bw / 2 - 1, 4);
        ctx.closePath();
        ctx.fillStyle = '#FFFFFF';
        ctx.fill();

        ctx.restore();
      }

      ctx.restore();
      rafId = window.requestAnimationFrame(draw);
    };

    rafId = window.requestAnimationFrame(draw);
    return () => window.cancelAnimationFrame(rafId);
  }, [
    compact,
    editorWaypoints,
    getTransform,
    layers,
    mapData,
    selectedStationId,
    stations,
    telemetry,
  ]);

  // Hit-testing stations on click / hover
  const findStationAt = (clientX: number, clientY: number): Station | null => {
    const canvas = canvasRef.current;
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    const sx = clientX - rect.left;
    const sy = clientY - rect.top;
    const { toScreen } = getTransform(rect.width, rect.height);
    let best: Station | null = null;
    let bestDist = 20;
    for (const st of stations) {
      const [px, py] = toScreen(st.face_x, st.face_y);
      const d = Math.hypot(px - sx, py - sy);
      if (d < bestDist) {
        bestDist = d;
        best = st;
      }
    }
    return best;
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (!interactive) return;
    dragRef.current = {
      dragging: true,
      moved: false,
      startX: e.clientX,
      startY: e.clientY,
      origPanX: view.panX,
      origPanY: view.panY,
    };
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const canvas = canvasRef.current;
    if (canvas) {
      const rect = canvas.getBoundingClientRect();
      const { toWorld } = getTransform(rect.width, rect.height);
      const [wx, wy] = toWorld(e.clientX - rect.left, e.clientY - rect.top);
      setHoverCoords({ x: wx, y: wy });
      const hit = findStationAt(e.clientX, e.clientY);
      setHoveredStationId(hit ? hit.id : null);
    }

    if (!interactive || !dragRef.current.dragging) return;
    const dx = e.clientX - dragRef.current.startX;
    const dy = e.clientY - dragRef.current.startY;
    if (Math.hypot(dx, dy) > 4) {
      dragRef.current.moved = true;
    }
    setView((prev) => ({
      ...prev,
      panX: dragRef.current.origPanX + dx,
      panY: dragRef.current.origPanY + dy,
    }));
  };

  const handlePointerUp = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const wasMoved = dragRef.current.moved;
    dragRef.current.dragging = false;
    if (!wasMoved && onSelectStation) {
      const hit = findStationAt(e.clientX, e.clientY);
      if (hit) onSelectStation(hit.id);
    }
  };

  const handleWheel = (e: React.WheelEvent<HTMLCanvasElement>) => {
    if (!interactive) return;
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.12 : 0.89;
    setView((prev) => ({
      ...prev,
      zoom: Math.min(3.5, Math.max(0.65, prev.zoom * factor)),
    }));
  };

  const resetView = () => setView({ zoom: 1, panX: 0, panY: 0 });

  return (
    <div
      ref={containerRef}
      className={`relative w-full h-full overflow-hidden rounded-xl border border-slate-800/90 bg-[#070B14] select-none ${className}`}
    >
      <canvas
        ref={canvasRef}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={handlePointerUp}
        onPointerLeave={() => {
          dragRef.current.dragging = false;
          setHoverCoords(null);
          setHoveredStationId(null);
        }}
        onWheel={handleWheel}
        className={`w-full h-full block ${
          hoveredStationId ? 'cursor-pointer' : interactive ? 'cursor-grab active:cursor-grabbing' : 'cursor-default'
        }`}
      />

      {/* Scale / coords footer */}
      {!compact && hoverCoords && (
        <div className="pointer-events-none absolute bottom-2.5 left-3 px-2.5 py-1 rounded-md bg-slate-950/85 border border-slate-800 text-[11px] font-mono-num text-slate-300">
          X: {hoverCoords.x.toFixed(2)} м • Y: {hoverCoords.y.toFixed(2)} м
          {hoveredStationId ? ` • Станция ${hoveredStationId}` : ''}
        </div>
      )}

      {/* Zoom & Reset Controls */}
      {interactive && !compact && (
        <div className="absolute bottom-2.5 right-3 flex items-center gap-1 rounded-lg bg-slate-950/90 border border-slate-800 p-1">
          <button
            type="button"
            onClick={() => setView((v) => ({ ...v, zoom: Math.min(3.5, v.zoom * 1.2) }))}
            className="p-1.5 rounded hover:bg-slate-800 text-slate-300 hover:text-white"
            title="Приблизить"
          >
            <Plus className="w-3.5 h-3.5" />
          </button>
          <span className="font-mono-num text-[11px] text-slate-400 px-1 min-w-[40px] text-center">
            {Math.round(view.zoom * 100)}%
          </span>
          <button
            type="button"
            onClick={() => setView((v) => ({ ...v, zoom: Math.max(0.65, v.zoom * 0.84) }))}
            className="p-1.5 rounded hover:bg-slate-800 text-slate-300 hover:text-white"
            title="Отдалить"
          >
            <Minus className="w-3.5 h-3.5" />
          </button>
          <div className="w-px h-4 bg-slate-800 mx-0.5" />
          <button
            type="button"
            onClick={resetView}
            className="inline-flex items-center gap-1 px-2 py-1 rounded hover:bg-slate-800 text-[11px] text-slate-300 hover:text-white"
            title="Сбросить вид"
          >
            <RotateCcw className="w-3 h-3" />
            <span>Сброс</span>
          </button>
        </div>
      )}

      {compact && onSelectStation && (
        <div className="pointer-events-none absolute top-2 right-2 inline-flex items-center gap-1 px-2 py-0.5 rounded bg-slate-950/75 border border-slate-800 text-[10px] text-slate-300">
          <Maximize className="w-3 h-3 text-cyan-400" />
          <span>Нажмите на станцию</span>
        </div>
      )}
    </div>
  );
};
