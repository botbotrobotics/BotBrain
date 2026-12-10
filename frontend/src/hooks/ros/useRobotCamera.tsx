'use client';

import { useState, useEffect, useCallback } from 'react';
import { topicsMessages } from '@/utils/ros/topics-and-services';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { Image } from '@/interfaces/ros/Image';
import { CameraType } from '@/types/CameraType';

const DEFAULT_IMAGE: Image = {
  header: {
    frame_id: '',
    seq: 0,
    stamp: { nanosec: 0, sec: 0 },
  },
  height: 0,
  width: 0,
  format: '',
  is_bigendian: 0,
  step: 0,
  data: '',
};

export default function useRobotCamera(
  useDummy: boolean = false,
  cameraType: CameraType,
  customTopic?: string
): Image {
  const { connection, topicManager } = useRobotConnection();

  const [image, setImage] = useState<Image>(() => {
    if (!topicManager) return DEFAULT_IMAGE;
    // Try to get cached image immediately
    const topicKey = customTopic ? undefined : (cameraType === 'yolo' ? 'camera' : cameraType);
    const cached = topicManager.getLastMessage<Image>(
      topicKey as keyof typeof topicsMessages || 'camera',
      customTopic
    );
    return cached ?? DEFAULT_IMAGE;
  });

  const handleImage = useCallback((msg: Image) => {
    setImage(msg);
  }, []);

  useEffect(() => {
    if (!connection.online || !topicManager) return;

    // Resolve topic key: for custom topics, pass via options; for standard, use the key
    const topicKey = cameraType === 'yolo' ? 'camera' : cameraType;

    const unsubscribe = topicManager.subscribe<Image>(
      customTopic ? 'camera' : (topicKey as keyof typeof topicsMessages),
      handleImage,
      {
        persistent: true,
        highFrequency: true,
        customTopic: customTopic,
        customMessageType: 'sensor_msgs/CompressedImage',
      }
    );

    return unsubscribe;
  }, [connection.online, topicManager, cameraType, customTopic, handleImage]);

  return image;
}
