'use client';

import { useMemo, useState } from 'react';
import useRawTopicData from '@/hooks/ros/useRawTopicData';

interface Props {
  topicName: string;
  messageType: string;
}

function JsonValue({ value, depth = 0 }: { value: any; depth?: number }) {
  const [collapsed, setCollapsed] = useState(depth > 1);

  if (value === null || value === undefined) {
    return <span className="text-gray-400">null</span>;
  }

  if (typeof value === 'boolean') {
    return <span className="text-orange-400">{value ? 'true' : 'false'}</span>;
  }

  if (typeof value === 'number') {
    return <span className="text-blue-400">{value}</span>;
  }

  if (typeof value === 'string') {
    const display = value.length > 80 ? value.slice(0, 80) + '...' : value;
    return <span className="text-green-400">&quot;{display}&quot;</span>;
  }

  if (Array.isArray(value)) {
    if (value.length === 0) return <span className="text-gray-400">[]</span>;

    // Large arrays of numbers: show summary
    if (value.length > 20 && typeof value[0] === 'number') {
      return (
        <span className="text-gray-400">
          [{value.length} numbers, min: {Math.min(...value.filter(isFinite)).toFixed(3)}, max: {Math.max(...value.filter(isFinite)).toFixed(3)}]
        </span>
      );
    }

    if (collapsed) {
      return (
        <button onClick={() => setCollapsed(false)} className="text-gray-400 hover:text-gray-300">
          [{value.length} items...]
        </button>
      );
    }

    return (
      <span>
        <button onClick={() => setCollapsed(true)} className="text-gray-400 hover:text-gray-300">[</button>
        <div className="ml-3 border-l border-gray-700 pl-2">
          {value.slice(0, 50).map((item, i) => (
            <div key={i}>
              <span className="text-gray-500">{i}: </span>
              <JsonValue value={item} depth={depth + 1} />
              {i < value.length - 1 && <span className="text-gray-600">,</span>}
            </div>
          ))}
          {value.length > 50 && (
            <div className="text-gray-500">...{value.length - 50} more</div>
          )}
        </div>
        <span className="text-gray-400">]</span>
      </span>
    );
  }

  if (typeof value === 'object') {
    const keys = Object.keys(value).filter((k) => !k.startsWith('_'));
    if (keys.length === 0) return <span className="text-gray-400">{'{}'}</span>;

    if (collapsed) {
      return (
        <button onClick={() => setCollapsed(false)} className="text-gray-400 hover:text-gray-300">
          {'{'}...{keys.length} fields{'}'}
        </button>
      );
    }

    return (
      <span>
        <button onClick={() => setCollapsed(true)} className="text-gray-400 hover:text-gray-300">{'{'}</button>
        <div className="ml-3 border-l border-gray-700 pl-2">
          {keys.map((key, i) => (
            <div key={key}>
              <span className="text-violet-400">{key}</span>
              <span className="text-gray-500">: </span>
              <JsonValue value={value[key]} depth={depth + 1} />
              {i < keys.length - 1 && <span className="text-gray-600">,</span>}
            </div>
          ))}
        </div>
        <span className="text-gray-400">{'}'}</span>
      </span>
    );
  }

  return <span className="text-gray-400">{String(value)}</span>;
}

export default function RawJsonRenderer({ topicName, messageType }: Props) {
  const { latest } = useRawTopicData({
    topicName,
    messageType,
    maxFps: 10,
  });

  if (!latest) {
    return (
      <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
        Waiting for data...
      </div>
    );
  }

  return (
    <div className="w-full h-full overflow-auto font-mono text-[11px] leading-relaxed p-2 bg-gray-900 rounded text-gray-300">
      <JsonValue value={latest} depth={0} />
    </div>
  );
}
