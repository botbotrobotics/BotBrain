'use client';

import { useMemo, useRef, useEffect } from 'react';
import useRawTopicData from '@/hooks/ros/useRawTopicData';

interface Props {
  topicName: string;
  messageType: string;
}

interface Point {
  x: number;
  y: number;
}

function extractPosition(msg: any, messageType: string): Point | null {
  try {
    if (messageType.includes('Odometry')) {
      return {
        x: msg.pose?.pose?.position?.x ?? 0,
        y: msg.pose?.pose?.position?.y ?? 0,
      };
    }
    if (messageType.includes('PoseStamped') || messageType.includes('Pose')) {
      const pose = msg.pose?.position || msg.position;
      if (pose) return { x: pose.x ?? 0, y: pose.y ?? 0 };
    }
    return null;
  } catch {
    return null;
  }
}

export default function PoseTrailRenderer({ topicName, messageType }: Props) {
  const { history } = useRawTopicData({
    topicName,
    messageType,
    historySize: 200,
    maxFps: 10,
  });

  const canvasRef = useRef<HTMLCanvasElement>(null);

  const points = useMemo(() => {
    const pts: Point[] = [];
    for (const msg of history) {
      const p = extractPosition(msg, messageType);
      if (p) pts.push(p);
    }
    return pts;
  }, [history, messageType]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || points.length === 0) return;

    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = rect.width * dpr;
    canvas.height = rect.height * dpr;
    ctx.scale(dpr, dpr);

    const w = rect.width;
    const h = rect.height;
    const pad = 30;

    // Calculate bounds
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const p of points) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }

    // Add margin
    const rangeX = maxX - minX || 1;
    const rangeY = maxY - minY || 1;
    const margin = Math.max(rangeX, rangeY) * 0.1;
    minX -= margin; maxX += margin;
    minY -= margin; maxY += margin;

    const scaleX = (w - pad * 2) / (maxX - minX);
    const scaleY = (h - pad * 2) / (maxY - minY);
    const scale = Math.min(scaleX, scaleY);

    const cx = w / 2;
    const cy = h / 2;
    const midX = (minX + maxX) / 2;
    const midY = (minY + maxY) / 2;

    const toScreen = (p: Point) => ({
      sx: cx + (p.x - midX) * scale,
      sy: cy - (p.y - midY) * scale, // flip Y
    });

    // Clear
    ctx.clearRect(0, 0, w, h);

    // Grid
    ctx.strokeStyle = 'rgba(128,128,128,0.1)';
    ctx.lineWidth = 0.5;
    const gridStep = Math.pow(10, Math.floor(Math.log10(Math.max(rangeX, rangeY))));
    const gridStart = Math.floor(minX / gridStep) * gridStep;
    for (let gx = gridStart; gx <= maxX; gx += gridStep) {
      const { sx } = toScreen({ x: gx, y: 0 });
      ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, h); ctx.stroke();
    }
    const gridStartY = Math.floor(minY / gridStep) * gridStep;
    for (let gy = gridStartY; gy <= maxY; gy += gridStep) {
      const { sy } = toScreen({ x: 0, y: gy });
      ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(w, sy); ctx.stroke();
    }

    // Trail line
    ctx.strokeStyle = '#7C3AED';
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    for (let i = 0; i < points.length; i++) {
      const { sx, sy } = toScreen(points[i]);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    }
    ctx.stroke();

    // Fade trail (older points more transparent)
    for (let i = 0; i < points.length; i++) {
      const { sx, sy } = toScreen(points[i]);
      const alpha = 0.1 + 0.9 * (i / points.length);
      ctx.fillStyle = `rgba(124, 58, 237, ${alpha})`;
      ctx.beginPath();
      ctx.arc(sx, sy, i === points.length - 1 ? 4 : 1.5, 0, Math.PI * 2);
      ctx.fill();
    }

    // Current position highlight
    if (points.length > 0) {
      const last = toScreen(points[points.length - 1]);
      ctx.fillStyle = '#3B82F6';
      ctx.beginPath();
      ctx.arc(last.sx, last.sy, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = 'white';
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }

    // Axis labels
    ctx.fillStyle = 'rgba(128,128,128,0.5)';
    ctx.font = '9px sans-serif';
    ctx.fillText(`x: ${minX.toFixed(2)}..${maxX.toFixed(2)}`, 4, h - 4);
    ctx.fillText(`y: ${minY.toFixed(2)}..${maxY.toFixed(2)}`, 4, 10);
  }, [points]);

  if (points.length === 0) {
    return (
      <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
        Waiting for pose data...
      </div>
    );
  }

  return (
    <canvas
      ref={canvasRef}
      className="w-full h-full"
      style={{ display: 'block' }}
    />
  );
}
