'use client';

import useRawTopicData from '@/hooks/ros/useRawTopicData';

interface Props {
  topicName: string;
  messageType: string;
}

function formatTime(ts: number): string {
  const d = new Date(ts);
  return `${d.getHours().toString().padStart(2, '0')}:${d.getMinutes().toString().padStart(2, '0')}:${d.getSeconds().toString().padStart(2, '0')}`;
}

export default function BooleanRenderer({ topicName, messageType }: Props) {
  const { latest, history } = useRawTopicData({
    topicName,
    messageType,
    historySize: 30,
    maxFps: 10,
  });

  const isOn = latest?.data === true || latest?.data === 1;

  return (
    <div className="flex flex-col items-center justify-center h-full gap-3">
      {/* Main indicator */}
      <div className="flex items-center gap-3">
        <div
          className={`w-10 h-10 rounded-full transition-colors shadow-lg ${
            latest == null
              ? 'bg-gray-300 dark:bg-gray-600'
              : isOn
                ? 'bg-green-500 shadow-green-500/30'
                : 'bg-red-500 shadow-red-500/30'
          }`}
        />
        <span className="text-lg font-semibold text-gray-700 dark:text-gray-300">
          {latest == null ? '—' : isOn ? 'ON' : 'OFF'}
        </span>
      </div>

      {/* Toggle timeline */}
      {history.length > 1 && (
        <div className="w-full px-2 overflow-x-auto">
          <div className="flex items-center gap-0.5 justify-center">
            {history.map((msg, i) => {
              const val = msg.data === true || msg.data === 1;
              return (
                <div key={i} className="flex flex-col items-center" title={formatTime(msg._receivedAt)}>
                  <div
                    className={`w-3 h-3 rounded-sm ${val ? 'bg-green-500' : 'bg-red-500'}`}
                  />
                </div>
              );
            })}
          </div>
          <div className="flex justify-between text-[9px] text-gray-400 mt-1 px-1">
            <span>{history.length > 0 ? formatTime(history[0]._receivedAt) : ''}</span>
            <span>{history.length > 0 ? formatTime(history[history.length - 1]._receivedAt) : ''}</span>
          </div>
        </div>
      )}

      {!latest && (
        <span className="text-sm text-gray-400">Waiting for data...</span>
      )}
    </div>
  );
}
