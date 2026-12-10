'use client';

import { useMemo } from 'react';
import useRawTopicData from '@/hooks/ros/useRawTopicData';

interface Props {
  topicName: string;
  messageType: string;
}

export default function ImageRenderer({ topicName, messageType }: Props) {
  const { latest } = useRawTopicData({
    topicName,
    messageType,
    maxFps: 15,
  });

  const imageSrc = useMemo(() => {
    if (!latest) return null;
    try {
      const data = latest.data;
      const format = latest.format || 'jpeg';

      if (typeof data === 'string') {
        // Already base64
        return `data:image/${format};base64,${data}`;
      }

      // number[] or Uint8Array → base64
      const bytes = data instanceof Uint8Array ? data : new Uint8Array(data);
      let binary = '';
      for (let i = 0; i < bytes.length; i++) {
        binary += String.fromCharCode(bytes[i]);
      }
      return `data:image/${format};base64,${btoa(binary)}`;
    } catch {
      return null;
    }
  }, [latest]);

  if (!imageSrc) {
    return (
      <div className="flex items-center justify-center h-full text-gray-400 dark:text-gray-500 text-sm">
        Waiting for image...
      </div>
    );
  }

  return (
    <div className="w-full h-full flex items-center justify-center bg-black/5 dark:bg-black/20 rounded">
      <img
        src={imageSrc}
        alt="ROS2 camera feed"
        className="max-w-full max-h-full object-contain"
      />
    </div>
  );
}
