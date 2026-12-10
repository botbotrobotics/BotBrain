'use client';

import useRawTopicData from '@/hooks/ros/useRawTopicData';

interface Props {
  topicName: string;
  messageType: string;
}

const LEVEL_CONFIG: Record<number, { label: string; bg: string; text: string }> = {
  0: { label: 'OK', bg: 'bg-green-100 dark:bg-green-900/30', text: 'text-green-700 dark:text-green-400' },
  1: { label: 'WARN', bg: 'bg-yellow-100 dark:bg-yellow-900/30', text: 'text-yellow-700 dark:text-yellow-400' },
  2: { label: 'ERROR', bg: 'bg-red-100 dark:bg-red-900/30', text: 'text-red-700 dark:text-red-400' },
  3: { label: 'STALE', bg: 'bg-gray-100 dark:bg-gray-700/30', text: 'text-gray-600 dark:text-gray-400' },
};

export default function DiagnosticsRenderer({ topicName, messageType }: Props) {
  const { latest } = useRawTopicData({
    topicName,
    messageType,
    maxFps: 5,
  });

  const statuses: any[] = latest?.status || [];

  if (!latest) {
    return (
      <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
        Waiting for diagnostics...
      </div>
    );
  }

  if (statuses.length === 0) {
    return (
      <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
        No diagnostic statuses
      </div>
    );
  }

  return (
    <div className="w-full h-full overflow-y-auto text-xs">
      <table className="w-full">
        <thead className="sticky top-0 bg-white dark:bg-botbot-dark">
          <tr className="text-left text-gray-500 dark:text-gray-400 border-b border-gray-100 dark:border-gray-700">
            <th className="px-2 py-1 font-medium">Status</th>
            <th className="px-2 py-1 font-medium">Name</th>
            <th className="px-2 py-1 font-medium">Message</th>
          </tr>
        </thead>
        <tbody>
          {statuses.map((s: any, i: number) => {
            const level = LEVEL_CONFIG[s.level] || LEVEL_CONFIG[3];
            return (
              <tr key={i} className="border-b border-gray-50 dark:border-gray-800">
                <td className="px-2 py-1">
                  <span className={`inline-block px-1.5 py-0.5 rounded text-[10px] font-semibold ${level.bg} ${level.text}`}>
                    {level.label}
                  </span>
                </td>
                <td className="px-2 py-1 text-gray-700 dark:text-gray-300 truncate max-w-[120px]">
                  {s.name}
                </td>
                <td className="px-2 py-1 text-gray-500 dark:text-gray-400 truncate max-w-[160px]">
                  {s.message || '—'}
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </div>
  );
}
