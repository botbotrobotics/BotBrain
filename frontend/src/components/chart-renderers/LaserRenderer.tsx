'use client';

import { useMemo } from 'react';
import useRawTopicData from '@/hooks/ros/useRawTopicData';

interface Props {
  topicName: string;
  messageType: string;
}

export default function LaserRenderer({ topicName, messageType }: Props) {
  const { latest } = useRawTopicData({
    topicName,
    messageType,
    maxFps: 15,
  });

  const { points, maxRange } = useMemo(() => {
    if (!latest || !latest.ranges) return { points: [], maxRange: 10 };

    const ranges: number[] = latest.ranges;
    const angleMin: number = latest.angle_min ?? 0;
    const angleInc: number = latest.angle_increment ?? 0;
    const rMin: number = latest.range_min ?? 0;
    const rMax: number = latest.range_max ?? 30;

    let effectiveMax = 0;
    const pts: { x: number; y: number }[] = [];

    for (let i = 0; i < ranges.length; i++) {
      const r = ranges[i];
      if (r < rMin || r > rMax || !isFinite(r)) continue;
      const angle = angleMin + i * angleInc;
      // ROS convention: x forward, y left → SVG: y up, x right
      // Rotate so forward (x+) points up in SVG
      pts.push({
        x: -Math.sin(angle) * r, // left-right
        y: -Math.cos(angle) * r, // forward (negative = up in SVG)
      });
      if (r > effectiveMax) effectiveMax = r;
    }

    return { points: pts, maxRange: effectiveMax || 10 };
  }, [latest]);

  const viewSize = 200;
  const padding = 10;
  const scale = (viewSize / 2 - padding) / maxRange;

  const cx = viewSize / 2;
  const cy = viewSize / 2;

  // Range rings
  const ringCount = 3;
  const rings = Array.from({ length: ringCount }, (_, i) => ((i + 1) / ringCount) * maxRange);

  if (!latest) {
    return (
      <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
        Waiting for laser scan...
      </div>
    );
  }

  return (
    <div className="w-full h-full flex items-center justify-center">
      <svg viewBox={`0 0 ${viewSize} ${viewSize}`} className="w-full h-full max-w-full max-h-full">
        {/* Background */}
        <circle cx={cx} cy={cy} r={viewSize / 2 - 2} fill="rgba(0,0,0,0.05)" stroke="none" />

        {/* Range rings */}
        {rings.map((r, i) => (
          <g key={i}>
            <circle
              cx={cx}
              cy={cy}
              r={r * scale}
              fill="none"
              stroke="rgba(128,128,128,0.2)"
              strokeWidth={0.5}
              strokeDasharray="2 2"
            />
            <text
              x={cx + 2}
              y={cy - r * scale + 8}
              fontSize={7}
              fill="rgba(128,128,128,0.5)"
            >
              {r.toFixed(1)}m
            </text>
          </g>
        ))}

        {/* Cross axes */}
        <line x1={cx} y1={padding} x2={cx} y2={viewSize - padding} stroke="rgba(128,128,128,0.15)" strokeWidth={0.5} />
        <line x1={padding} y1={cy} x2={viewSize - padding} y2={cy} stroke="rgba(128,128,128,0.15)" strokeWidth={0.5} />

        {/* Scan points */}
        {points.map((p, i) => (
          <circle
            key={i}
            cx={cx + p.x * scale}
            cy={cy + p.y * scale}
            r={1}
            fill="#7C3AED"
            opacity={0.7}
          />
        ))}

        {/* Robot center */}
        <circle cx={cx} cy={cy} r={3} fill="#3B82F6" stroke="white" strokeWidth={1} />
        {/* Forward arrow */}
        <polygon
          points={`${cx},${cy - 8} ${cx - 3},${cy - 3} ${cx + 3},${cy - 3}`}
          fill="#3B82F6"
        />
      </svg>
    </div>
  );
}
