'use client';

import { memo, useState, useMemo, useEffect } from 'react';
import {
  LineChart,
  Line,
  BarChart,
  Bar,
  AreaChart,
  Area,
  ScatterChart,
  Scatter,
  XAxis,
  YAxis,
  CartesianGrid,
  Tooltip,
  ResponsiveContainer,
  Legend,
} from 'recharts';
import useRosTopics, { RosTopicInfo } from '@/hooks/ros/useRosTopics';
import useMessageFields from '@/hooks/ros/useMessageFields';
import useGenericTopicData from '@/hooks/ros/useGenericTopicData';
import RingGauge from './ring-gauge';
import ImageRenderer from './chart-renderers/ImageRenderer';
import LogRenderer from './chart-renderers/LogRenderer';
import BooleanRenderer from './chart-renderers/BooleanRenderer';
import DiagnosticsRenderer from './chart-renderers/DiagnosticsRenderer';
import LaserRenderer from './chart-renderers/LaserRenderer';
import PoseTrailRenderer from './chart-renderers/PoseTrailRenderer';
import RawJsonRenderer from './chart-renderers/RawJsonRenderer';
import { Settings, X, Search, ChevronDown } from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

// ── Types ──────────────────────────────────────────────────────────────

export type VizMode =
  | 'line' | 'area' | 'bar' | 'scatter' | 'gauge'
  | 'image' | 'log' | 'boolean' | 'diagnostics'
  | 'laser' | 'pose-trail' | 'raw';

export interface ChartCardConfig {
  id: string;
  topicName: string | null;
  messageType: string | null;
  fieldPaths: string[];
  vizMode: VizMode;
  maxPoints: number;
}

const NUMERIC_MODES = new Set<VizMode>(['line', 'area', 'bar', 'scatter', 'gauge']);
const NO_FIELD_MODES = new Set<VizMode>(['image', 'log', 'boolean', 'diagnostics', 'laser', 'pose-trail', 'raw']);

const VIZ_MODE_OPTIONS: { group: string; modes: { label: string; value: VizMode }[] }[] = [
  {
    group: 'Charts',
    modes: [
      { label: 'Line', value: 'line' },
      { label: 'Area', value: 'area' },
      { label: 'Bar', value: 'bar' },
      { label: 'Scatter', value: 'scatter' },
      { label: 'Gauge', value: 'gauge' },
    ],
  },
  {
    group: 'Live Data',
    modes: [
      { label: 'Image', value: 'image' },
      { label: 'Laser Scan', value: 'laser' },
      { label: 'Pose Trail', value: 'pose-trail' },
    ],
  },
  {
    group: 'Text / Status',
    modes: [
      { label: 'Log', value: 'log' },
      { label: 'Boolean', value: 'boolean' },
      { label: 'Diagnostics', value: 'diagnostics' },
    ],
  },
  {
    group: 'Debug',
    modes: [
      { label: 'Raw JSON', value: 'raw' },
    ],
  },
];

const MAX_POINTS_OPTIONS = [
  { label: '30 pts', value: 30 },
  { label: '60 pts', value: 60 },
  { label: '120 pts', value: 120 },
  { label: '300 pts', value: 300 },
];

const SERIES_COLORS = [
  '#7C3AED', '#3B82F6', '#10B981', '#F59E0B', '#EC4899',
  '#EF4444', '#06B6D4', '#8B5CF6', '#F97316', '#14B8A6',
  '#E879F9', '#FB923C',
];

// ── Auto-detection ────────────────────────────────────────────────────

function detectBestVizMode(messageType: string): VizMode {
  if (messageType.includes('CompressedImage') || messageType.includes('sensor_msgs/Image')) return 'image';
  if (messageType.includes('LaserScan')) return 'laser';
  if (messageType === 'std_msgs/String' || messageType === 'std_msgs/msg/String') return 'log';
  if (messageType.includes('rcl_interfaces/msg/Log') || messageType.includes('rosgraph_msgs/Log')) return 'log';
  if (messageType === 'std_msgs/Bool' || messageType === 'std_msgs/msg/Bool') return 'boolean';
  if (messageType.includes('DiagnosticArray') || messageType.includes('diagnostic_msgs')) return 'diagnostics';
  if (messageType.includes('Odometry') || messageType.includes('PoseStamped')) return 'pose-trail';
  return 'line';
}

function getVizModeLabel(mode: VizMode): string {
  for (const group of VIZ_MODE_OPTIONS) {
    for (const m of group.modes) {
      if (m.value === mode) return m.label;
    }
  }
  return mode;
}

// ── Helpers ────────────────────────────────────────────────────────────

function formatTime(ts: number): string {
  const d = new Date(ts);
  return `${d.getHours().toString().padStart(2, '0')}:${d.getMinutes().toString().padStart(2, '0')}:${d.getSeconds().toString().padStart(2, '0')}`;
}

function shortFieldName(path: string): string {
  const parts = path.split('.');
  return parts.length > 2 ? parts.slice(-2).join('.') : path;
}

// ── Component ──────────────────────────────────────────────────────────

interface ChartCardProps {
  config: ChartCardConfig;
  onConfigChange: (config: ChartCardConfig) => void;
  onRemove: () => void;
}

const ChartCard = memo(function ChartCard({ config, onConfigChange, onRemove }: ChartCardProps) {
  const [showSettings, setShowSettings] = useState(!config.topicName);
  const [topicSearch, setTopicSearch] = useState('');
  const [showTopicDropdown, setShowTopicDropdown] = useState(false);

  const { connection } = useRobotConnection();
  const { topics } = useRosTopics();

  const isNumericMode = NUMERIC_MODES.has(config.vizMode);
  const needsFields = isNumericMode;

  // Only fetch fields for numeric modes
  const { fields, loading: fieldsLoading } = useMessageFields(
    needsFields ? config.messageType : null
  );

  // Only subscribe to generic topic data for numeric modes
  const series = useGenericTopicData({
    topicName: isNumericMode ? config.topicName : null,
    messageType: isNumericMode ? config.messageType : null,
    fieldPaths: config.fieldPaths,
    maxPoints: config.maxPoints,
  });

  // Numeric fields available for charting
  const numericFields = useMemo(() => fields.filter((f) => f.isNumeric), [fields]);

  // Auto-select fields when they load and none are selected (for numeric modes)
  useEffect(() => {
    if (isNumericMode && config.topicName && config.fieldPaths.length === 0 && numericFields.length > 0) {
      onConfigChange({
        ...config,
        fieldPaths: numericFields.map((f) => f.name),
      });
    }
  }, [numericFields, isNumericMode, config.topicName, config.fieldPaths.length]);

  // Filter topics by search
  const filteredTopics = useMemo(() => {
    if (!topicSearch) return topics;
    const q = topicSearch.toLowerCase();
    return topics.filter(
      (t) => t.name.toLowerCase().includes(q) || t.type.toLowerCase().includes(q)
    );
  }, [topics, topicSearch]);

  // Group topics by message type namespace
  const groupedTopics = useMemo(() => {
    const groups: Record<string, RosTopicInfo[]> = {};
    for (const t of filteredTopics) {
      const ns = t.type.split('/')[0] || 'other';
      if (!groups[ns]) groups[ns] = [];
      groups[ns].push(t);
    }
    return groups;
  }, [filteredTopics]);

  // Chart data for numeric modes
  const chartData = useMemo(() => {
    if (!isNumericMode) return [];
    const seriesKeys = Array.from(series.keys());
    if (seriesKeys.length === 0) return [];

    const tsSet = new Set<number>();
    for (const points of series.values()) {
      for (const p of points) tsSet.add(p.timestamp);
    }
    const timestamps = Array.from(tsSet).sort((a, b) => a - b);

    const indices = new Map<string, Map<number, number>>();
    for (const [key, points] of series) {
      const idx = new Map<number, number>();
      for (const p of points) idx.set(p.timestamp, p.value);
      indices.set(key, idx);
    }

    return timestamps.map((ts) => {
      const row: Record<string, any> = { timestamp: ts, time: formatTime(ts) };
      for (const key of seriesKeys) {
        const val = indices.get(key)?.get(ts);
        if (val !== undefined) row[key] = val;
      }
      return row;
    });
  }, [series, isNumericMode]);

  const seriesKeys = Array.from(series.keys());
  const latestValue = seriesKeys.length > 0
    ? (series.get(seriesKeys[0])?.slice(-1)[0]?.value ?? 0)
    : 0;

  // ── Topic selection with auto-detection ────────────────────────────

  function selectTopic(topic: RosTopicInfo) {
    const bestMode = detectBestVizMode(topic.type);
    onConfigChange({
      ...config,
      topicName: topic.name,
      messageType: topic.type,
      fieldPaths: [], // will be auto-filled by useEffect for numeric modes
      vizMode: bestMode,
    });
    setShowTopicDropdown(false);
    setTopicSearch('');
    // Auto-close settings if non-numeric mode (no further config needed)
    if (NO_FIELD_MODES.has(bestMode)) {
      setShowSettings(false);
    }
  }

  function toggleField(fieldName: string) {
    const current = config.fieldPaths;
    const updated = current.includes(fieldName)
      ? current.filter((f) => f !== fieldName)
      : [...current, fieldName];
    onConfigChange({ ...config, fieldPaths: updated });
  }

  function selectAllNumericFields() {
    onConfigChange({
      ...config,
      fieldPaths: numericFields.map((f) => f.name),
    });
  }

  // ── Render visualization ───────────────────────────────────────────

  function renderViz() {
    if (!connection.online && !config.topicName) {
      return (
        <div className="flex flex-col items-center justify-center h-full text-gray-500 dark:text-gray-400 text-center p-4">
          <div className="h-3 w-3 rounded-full bg-red-500 mx-auto mb-2" />
          <span className="text-sm">Robot disconnected</span>
        </div>
      );
    }

    if (!config.topicName || !config.messageType) {
      return (
        <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
          Select a topic to start
        </div>
      );
    }

    // Non-numeric renderers
    switch (config.vizMode) {
      case 'image':
        return <ImageRenderer topicName={config.topicName} messageType={config.messageType} />;
      case 'log':
        return <LogRenderer topicName={config.topicName} messageType={config.messageType} />;
      case 'boolean':
        return <BooleanRenderer topicName={config.topicName} messageType={config.messageType} />;
      case 'diagnostics':
        return <DiagnosticsRenderer topicName={config.topicName} messageType={config.messageType} />;
      case 'laser':
        return <LaserRenderer topicName={config.topicName} messageType={config.messageType} />;
      case 'pose-trail':
        return <PoseTrailRenderer topicName={config.topicName} messageType={config.messageType} />;
      case 'raw':
        return <RawJsonRenderer topicName={config.topicName} messageType={config.messageType} />;
    }

    // Numeric modes below
    if (config.fieldPaths.length === 0 && !fieldsLoading) {
      return (
        <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
          {numericFields.length === 0 ? 'No numeric fields — try Raw JSON mode' : 'Select fields to plot'}
        </div>
      );
    }

    if (chartData.length === 0) {
      return (
        <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
          Waiting for data...
        </div>
      );
    }

    if (config.vizMode === 'gauge') {
      return (
        <div className="flex items-center justify-center h-full">
          <RingGauge
            value={latestValue}
            label={seriesKeys[0] ? shortFieldName(seriesKeys[0]) : ''}
            unit=""
          />
        </div>
      );
    }

    if (config.vizMode === 'scatter') {
      return (
        <ScatterChart data={chartData}>
          <CartesianGrid strokeDasharray="3 3" stroke="rgba(128,128,128,0.2)" />
          <XAxis
            type="number"
            dataKey="timestamp"
            domain={['dataMin', 'dataMax']}
            tickFormatter={formatTime}
            tick={{ fontSize: 10 }}
          />
          <YAxis type="number" tick={{ fontSize: 10 }} />
          <Tooltip labelFormatter={formatTime} />
          <Legend />
          {seriesKeys.map((key, i) => (
            <Scatter
              key={key}
              name={shortFieldName(key)}
              dataKey={key}
              fill={SERIES_COLORS[i % SERIES_COLORS.length]}
            />
          ))}
        </ScatterChart>
      );
    }

    // Line, Area, Bar
    const ChartComponent = {
      line: LineChart,
      area: AreaChart,
      bar: BarChart,
    }[config.vizMode] || LineChart;

    return (
      <ChartComponent data={chartData}>
        <CartesianGrid strokeDasharray="3 3" stroke="rgba(128,128,128,0.2)" />
        <XAxis dataKey="time" tick={{ fontSize: 10 }} />
        <YAxis tick={{ fontSize: 10 }} />
        <Tooltip />
        <Legend />
        {seriesKeys.map((key, i) => {
          const color = SERIES_COLORS[i % SERIES_COLORS.length];
          const name = shortFieldName(key);
          if (config.vizMode === 'area') {
            return (
              <Area
                key={key}
                name={name}
                type="monotone"
                dataKey={key}
                stroke={color}
                fill={color}
                fillOpacity={0.2}
                strokeWidth={2}
                dot={false}
                animationDuration={200}
              />
            );
          }
          if (config.vizMode === 'bar') {
            return (
              <Bar
                key={key}
                name={name}
                dataKey={key}
                fill={color}
                radius={[2, 2, 0, 0]}
                animationDuration={200}
              />
            );
          }
          return (
            <Line
              key={key}
              name={name}
              type="monotone"
              dataKey={key}
              stroke={color}
              strokeWidth={2}
              dot={false}
              animationDuration={200}
            />
          );
        })}
      </ChartComponent>
    );
  }

  // ── Render ──────────────────────────────────────────────────────────

  const topicLabel = config.topicName || 'No topic selected';
  const showFieldSelector = needsFields && config.topicName;
  const showHistorySelector = isNumericMode || config.vizMode === 'pose-trail';

  return (
    <div className="bg-white dark:bg-botbot-dark rounded-lg shadow-md flex flex-col border border-gray-100 dark:border-botbot-darker overflow-hidden">
      {/* Header */}
      <div className="flex items-center justify-between px-3 py-2 border-b border-gray-100 dark:border-botbot-darker">
        <div className="flex-1 min-w-0">
          <div className="flex items-center gap-1.5">
            <p className="text-sm font-medium text-gray-800 dark:text-gray-200 truncate">
              {config.topicName || 'New Card'}
            </p>
            <span className="text-[10px] px-1.5 py-0.5 rounded bg-violet-100 dark:bg-violet-900/30 text-violet-600 dark:text-violet-400 flex-shrink-0">
              {getVizModeLabel(config.vizMode)}
            </span>
          </div>
          {config.fieldPaths.length > 0 && (
            <p className="text-xs text-gray-500 dark:text-gray-400 truncate">
              {config.fieldPaths.map(shortFieldName).join(', ')}
            </p>
          )}
        </div>
        <div className="flex items-center gap-1 ml-2">
          <button
            onClick={() => setShowSettings(!showSettings)}
            className="p-1 hover:bg-gray-100 dark:hover:bg-botbot-darker rounded transition-colors"
          >
            <Settings className="w-4 h-4 text-violet-500" />
          </button>
          <button
            onClick={onRemove}
            className="p-1 hover:bg-red-50 dark:hover:bg-red-900/20 rounded transition-colors"
          >
            <X className="w-4 h-4 text-gray-400 hover:text-red-500" />
          </button>
        </div>
      </div>

      {/* Settings */}
      {showSettings && (
        <div className="px-3 py-2 border-b border-gray-100 dark:border-botbot-darker bg-gray-50 dark:bg-botbot-darker/50 space-y-2 text-xs">
          {/* Topic selector */}
          <div className="relative">
            <label className="text-gray-500 dark:text-gray-400 mb-1 block">Topic</label>
            <button
              onClick={() => setShowTopicDropdown(!showTopicDropdown)}
              className="w-full flex items-center justify-between bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-600 rounded px-2 py-1.5 text-left"
            >
              <span className="truncate text-gray-700 dark:text-gray-300">{topicLabel}</span>
              <ChevronDown className="w-3 h-3 text-gray-400 flex-shrink-0" />
            </button>

            {showTopicDropdown && (
              <div className="absolute z-50 mt-1 w-full bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-600 rounded-md shadow-lg max-h-64 overflow-hidden">
                <div className="flex items-center border-b border-gray-200 dark:border-gray-600 px-2">
                  <Search className="w-3 h-3 text-gray-400" />
                  <input
                    type="text"
                    value={topicSearch}
                    onChange={(e) => setTopicSearch(e.target.value)}
                    placeholder="Search topics..."
                    className="w-full px-2 py-1.5 bg-transparent outline-none text-xs text-gray-700 dark:text-gray-300"
                    autoFocus
                  />
                </div>
                <div className="max-h-52 overflow-y-auto">
                  {Object.entries(groupedTopics).map(([ns, items]) => (
                    <div key={ns}>
                      <div className="px-2 py-1 text-[10px] font-semibold text-gray-400 dark:text-gray-500 uppercase bg-gray-50 dark:bg-botbot-dark sticky top-0">
                        {ns}
                      </div>
                      {items.map((t) => (
                        <button
                          key={t.name}
                          onClick={() => selectTopic(t)}
                          className={`w-full text-left px-2 py-1.5 hover:bg-violet-50 dark:hover:bg-violet-900/20 flex flex-col ${
                            config.topicName === t.name ? 'bg-violet-50 dark:bg-violet-900/20' : ''
                          }`}
                        >
                          <span className="text-gray-700 dark:text-gray-300">{t.name}</span>
                          <span className="text-[10px] text-gray-400">{t.type}</span>
                        </button>
                      ))}
                    </div>
                  ))}
                  {filteredTopics.length === 0 && (
                    <div className="px-2 py-3 text-center text-gray-400">
                      {topics.length === 0 ? 'Connect to a robot to discover topics' : 'No matching topics'}
                    </div>
                  )}
                </div>
              </div>
            )}
          </div>

          {/* Field selector (numeric modes only) */}
          {showFieldSelector && (
            <div>
              <div className="flex items-center justify-between mb-1">
                <label className="text-gray-500 dark:text-gray-400">Fields</label>
                {numericFields.length > 0 && (
                  <button
                    onClick={selectAllNumericFields}
                    className="text-violet-500 hover:text-violet-600 text-[10px]"
                  >
                    Select all
                  </button>
                )}
              </div>
              {fieldsLoading ? (
                <div className="text-gray-400 py-1">Loading fields...</div>
              ) : numericFields.length === 0 ? (
                <div className="text-gray-400 py-1">No numeric fields found</div>
              ) : (
                <div className="flex flex-wrap gap-1 max-h-24 overflow-y-auto">
                  {numericFields.map((f) => (
                    <button
                      key={f.name}
                      onClick={() => toggleField(f.name)}
                      className={`px-2 py-0.5 rounded-full border text-[11px] transition-colors ${
                        config.fieldPaths.includes(f.name)
                          ? 'bg-violet-100 dark:bg-violet-900/30 border-violet-300 dark:border-violet-600 text-violet-700 dark:text-violet-300'
                          : 'border-gray-200 dark:border-gray-600 text-gray-500 dark:text-gray-400 hover:border-violet-300'
                      }`}
                    >
                      {f.name}
                      {f.isArray && ' []'}
                    </button>
                  ))}
                </div>
              )}
            </div>
          )}

          {/* Viz mode + history */}
          <div className={`grid ${showHistorySelector ? 'grid-cols-2' : 'grid-cols-1'} gap-2`}>
            <div>
              <label className="text-gray-500 dark:text-gray-400 mb-1 block">Visualization</label>
              <select
                value={config.vizMode}
                onChange={(e) => onConfigChange({ ...config, vizMode: e.target.value as VizMode })}
                className="w-full bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-600 rounded px-2 py-1 text-xs outline-none dark:text-gray-300"
              >
                {VIZ_MODE_OPTIONS.map((group) => (
                  <optgroup key={group.group} label={group.group}>
                    {group.modes.map((m) => (
                      <option key={m.value} value={m.value}>{m.label}</option>
                    ))}
                  </optgroup>
                ))}
              </select>
            </div>
            {showHistorySelector && (
              <div>
                <label className="text-gray-500 dark:text-gray-400 mb-1 block">History</label>
                <select
                  value={config.maxPoints}
                  onChange={(e) => onConfigChange({ ...config, maxPoints: Number(e.target.value) })}
                  className="w-full bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-600 rounded px-2 py-1 text-xs outline-none dark:text-gray-300"
                >
                  {MAX_POINTS_OPTIONS.map((o) => (
                    <option key={o.value} value={o.value}>{o.label}</option>
                  ))}
                </select>
              </div>
            )}
          </div>
        </div>
      )}

      {/* Viz area */}
      <div className="h-56 w-full px-2 py-2">
        {isNumericMode ? (
          <ResponsiveContainer width="100%" height="100%">
            {renderViz()}
          </ResponsiveContainer>
        ) : (
          renderViz()
        )}
      </div>
    </div>
  );
});

export default ChartCard;
