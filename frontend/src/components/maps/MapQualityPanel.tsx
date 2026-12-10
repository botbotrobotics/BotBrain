'use client';

import { useState } from 'react';
import { Gauge, ChevronDown, ChevronUp, AlertCircle } from 'lucide-react';
import { useLanguage } from '@/contexts/LanguageContext';
import type { MapAnalysis } from '@/hooks/ros/useRosMappingServices';

interface MapQualityPanelProps {
  /** Analysis for the loaded map, or null when it could not be produced. */
  analysis: MapAnalysis | null;
  isLoading: boolean;
}

/**
 * Buckets the robot's 0–5 quality score. The scale comes from
 * `_score_quality` in bot_localization: 2 points for having any global loop
 * closure, up to 2 for the loop-closure ratio and 1 for keyframe count. A map
 * with no global closure therefore cannot exceed 3, which is why the boundary
 * between "fair" and "good" sits there.
 */
function qualityBucket(score: number): 'excellent' | 'good' | 'fair' | 'poor' {
  if (score >= 5) return 'excellent';
  if (score >= 4) return 'good';
  if (score >= 2) return 'fair';
  return 'poor';
}

const BUCKET_STYLES = {
  excellent: {
    bar: 'bg-green-500',
    text: 'text-green-700 dark:text-green-300',
    chip: 'bg-green-50 dark:bg-green-900/20 border-green-200 dark:border-green-800',
  },
  good: {
    bar: 'bg-emerald-500',
    text: 'text-emerald-700 dark:text-emerald-300',
    chip: 'bg-emerald-50 dark:bg-emerald-900/20 border-emerald-200 dark:border-emerald-800',
  },
  fair: {
    bar: 'bg-amber-500',
    text: 'text-amber-700 dark:text-amber-300',
    chip: 'bg-amber-50 dark:bg-amber-900/20 border-amber-200 dark:border-amber-800',
  },
  poor: {
    bar: 'bg-red-500',
    text: 'text-red-700 dark:text-red-300',
    chip: 'bg-red-50 dark:bg-red-900/20 border-red-200 dark:border-red-800',
  },
} as const;

/** Compact metric cell. */
function Metric({ label, value }: { label: string; value: string }) {
  return (
    <div className="min-w-0">
      <p className="text-[10px] uppercase tracking-wide text-gray-500 dark:text-gray-400 truncate">
        {label}
      </p>
      <p className="text-sm font-medium text-gray-900 dark:text-white truncate">{value}</p>
    </div>
  );
}

export function MapQualityPanel({ analysis, isLoading }: MapQualityPanelProps) {
  const { t } = useLanguage();
  const [showDetails, setShowDetails] = useState(false);

  if (isLoading) {
    return (
      <div className="rounded-lg border border-gray-200 dark:border-gray-700 bg-gray-50 dark:bg-botbot-darkest/50 px-3 py-2.5">
        <div className="flex items-center gap-2">
          <Gauge className="w-4 h-4 text-gray-400 animate-pulse" />
          <span className="text-sm text-gray-500 dark:text-gray-400">
            {t('mapsPage', 'analyzingMap')}
          </span>
        </div>
      </div>
    );
  }

  // No analysis: an older robot without the service, or a map it could not
  // read. Say so quietly rather than implying the map itself is bad.
  if (!analysis?.quality) {
    return (
      <div className="rounded-lg border border-gray-200 dark:border-gray-700 bg-gray-50 dark:bg-botbot-darkest/50 px-3 py-2.5">
        <div className="flex items-center gap-2">
          <AlertCircle className="w-4 h-4 text-gray-400 flex-shrink-0" />
          <span className="text-sm text-gray-500 dark:text-gray-400">
            {t('mapsPage', 'qualityUnavailable')}
          </span>
        </div>
      </div>
    );
  }

  const score = analysis.quality.score ?? 0;
  const max = analysis.quality.max ?? 5;
  const bucket = qualityBucket(score);
  const styles = BUCKET_STYLES[bucket];
  const label = t('mapsPage', `quality${bucket[0].toUpperCase()}${bucket.slice(1)}` as never);
  const pct = max > 0 ? Math.min(100, Math.max(0, (score / max) * 100)) : 0;

  const num = (v: number | undefined, digits = 0) =>
    typeof v === 'number' && Number.isFinite(v) ? v.toFixed(digits) : '—';
  const int = (v: number | undefined) =>
    typeof v === 'number' && Number.isFinite(v) ? v.toLocaleString() : '—';

  const extent = analysis.extent_m;
  const areaText =
    typeof extent?.x === 'number' && typeof extent?.y === 'number'
      ? `${extent.x.toFixed(1)} × ${extent.y.toFixed(1)} m`
      : '—';

  return (
    <div className={`rounded-lg border ${styles.chip} px-3 py-2.5`}>
      {/* Score header */}
      <div className="flex items-center justify-between gap-2 mb-1.5 flex-wrap">
        <div className="flex items-center gap-2 min-w-0">
          <Gauge className={`w-4 h-4 flex-shrink-0 ${styles.text}`} />
          <span className="text-sm font-medium text-gray-700 dark:text-gray-300 truncate">
            {t('mapsPage', 'mapQuality')}
          </span>
        </div>
        <div className="flex items-baseline gap-1.5 flex-shrink-0">
          <span className={`text-sm font-semibold ${styles.text}`}>{label}</span>
          <span className="text-xs text-gray-500 dark:text-gray-400 tabular-nums">
            {score}/{max}
          </span>
        </div>
      </div>

      {/* Score bar */}
      <div
        className="h-1.5 w-full rounded-full bg-gray-200 dark:bg-gray-700 overflow-hidden"
        role="meter"
        aria-valuenow={score}
        aria-valuemin={0}
        aria-valuemax={max}
        aria-label={t('mapsPage', 'mapQuality')}
      >
        <div
          className={`h-full rounded-full transition-all duration-500 ${styles.bar}`}
          style={{ width: `${pct}%` }}
        />
      </div>

      <button
        onClick={() => setShowDetails((v) => !v)}
        className="mt-2 flex items-center gap-1 text-xs text-gray-600 dark:text-gray-400 hover:text-gray-900 dark:hover:text-gray-200 transition-colors"
      >
        {showDetails ? <ChevronUp className="w-3 h-3" /> : <ChevronDown className="w-3 h-3" />}
        {t('mapsPage', showDetails ? 'hideDetails' : 'showDetails')}
      </button>

      {showDetails && (
        <div className="mt-2.5 pt-2.5 border-t border-gray-200 dark:border-gray-700 animate-in fade-in duration-200">
          <div className="grid grid-cols-3 gap-x-3 gap-y-2">
            <Metric label={t('mapsPage', 'keyframes')} value={int(analysis.nodes)} />
            <Metric
              label={t('mapsPage', 'globalLoopClosures')}
              value={int(analysis.global_loop_closures)}
            />
            <Metric
              label={t('mapsPage', 'pathLength')}
              value={
                typeof analysis.path_length_m === 'number'
                  ? `${num(analysis.path_length_m, 1)} m`
                  : '—'
              }
            />
            <Metric label={t('mapsPage', 'loopClosures')} value={int(analysis.loop_closures)} />
            <Metric
              label={t('mapsPage', 'lcRatio')}
              value={
                typeof analysis.lc_ratio === 'number'
                  ? `${(analysis.lc_ratio * 100).toFixed(1)}%`
                  : '—'
              }
            />
            <Metric label={t('mapsPage', 'mapSessions')} value={int(analysis.map_sessions)} />
            <Metric label={t('mapsPage', 'mapArea')} value={areaText} />
            <Metric
              label={t('mapsPage', 'mapSize')}
              value={typeof analysis.size_mb === 'number' ? `${num(analysis.size_mb, 1)} MB` : '—'}
            />
            <Metric label="RTAB-Map" value={analysis.version ?? '—'} />
          </div>
        </div>
      )}
    </div>
  );
}
