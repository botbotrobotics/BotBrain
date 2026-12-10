'use client';

import { useCallback, useEffect, useRef, useState } from 'react';
import useVideoRecorder from '@/hooks/useVideoRecorder';
import { auditLogger } from '@/utils/audit-logger';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

export interface RecordingTarget {
  /** Stable recorder id, e.g. 'main-camera' */
  id: string;
  /** Audit/filename label, e.g. 'main' or 'back' */
  label: string;
  canvas: HTMLCanvasElement | null;
}

/**
 * Canvas recording orchestration (start/stop/download + audit logging),
 * extracted from robot-cams so the mobile cockpit can reuse it. Canvases are
 * passed in by the caller — never looked up via document.getElementById — so
 * each layout records its own visible canvases.
 */
export default function useCockpitRecorder() {
  const { connection } = useRobotConnection();
  const [isProcessing, setIsProcessing] = useState(false);
  const { isRecording, error, startRecording, downloadRecording } =
    useVideoRecorder();
  // Targets captured at start time so stop/download uses the labels that were
  // actually recorded, even if the camera selection changed mid-recording.
  const activeTargetsRef = useRef<RecordingTarget[]>([]);

  useEffect(() => {
    if (error) {
      console.error('Recording error:', error);
    }
  }, [error]);

  const isAnyRecording = activeTargetsRef.current.some((t) =>
    isRecording(t.id)
  );

  const stopAndDownload = useCallback(async () => {
    try {
      setIsProcessing(true);
      for (const target of activeTargetsRef.current) {
        if (!isRecording(target.id)) continue;
        await downloadRecording(target.id, `botbot-${target.label}-camera`);
        auditLogger.logRecordingStopped(
          target.label,
          0,
          connection.connectedRobot?.id,
          connection.connectedRobot?.name
        );
      }
      activeTargetsRef.current = [];
    } catch (err) {
      console.error('Error downloading recordings:', err);
    } finally {
      setIsProcessing(false);
    }
  }, [isRecording, downloadRecording, connection.connectedRobot]);

  const toggleRecording = useCallback(
    async (getTargets: () => RecordingTarget[]) => {
      if (isProcessing) return;

      if (activeTargetsRef.current.some((t) => isRecording(t.id))) {
        await stopAndDownload();
        return;
      }

      setIsProcessing(true);
      try {
        const targets = getTargets().filter((t) => t.canvas !== null);
        if (targets.length === 0) {
          console.warn('No recordable canvases found');
          return;
        }
        for (const target of targets) {
          await startRecording(target.id, target.canvas as HTMLCanvasElement);
          auditLogger.logRecordingStarted(
            target.label,
            connection.connectedRobot?.id,
            connection.connectedRobot?.name
          );
        }
        activeTargetsRef.current = targets;
      } catch (err) {
        console.error('Error toggling recording:', err);
      } finally {
        setIsProcessing(false);
      }
    },
    [isProcessing, isRecording, startRecording, stopAndDownload, connection.connectedRobot]
  );

  return { isAnyRecording, isProcessing, isRecording, toggleRecording, error };
}
