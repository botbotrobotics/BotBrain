'use client';

import { useState, useEffect, useRef } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import * as ROSLIB from 'roslib';

// Thresholds on standard deviation (sqrt of covariance diagonal), not variance.
// Sane indoor defaults; a warehouse robot might tolerate looser values.
const SIGMA_XY_GOOD_M = 0.15;
const SIGMA_YAW_GOOD_RAD = 0.10;
const SIGMA_XY_FAIR_M = 0.5;
const SIGMA_YAW_FAIR_RAD = 0.35;

// rtabmap publishes 9999 across the diagonal between localization updates,
// meaning "no covariance data right now" — not "lost". Variances at or above
// this (or <= 0, which some stacks publish) must not drive the meter.
const COVARIANCE_SENTINEL_MAX = 1000;

// No valid covariance for this long while connected → the localizer may have
// died; silence is also a signal.
const STALE_TIMEOUT_MS = 10_000;
const STALE_CHECK_INTERVAL_MS = 1_000;

// A pose displacement above this between consecutive updates AND faster than
// any plausible robot motion is flagged as a relocalization jump. Covariance
// can look fine right after a bad loop closure, so this is its own signal.
const JUMP_DISTANCE_M = 0.5;
const MAX_PLAUSIBLE_SPEED_MPS = 2.0;
const JUMP_DISPLAY_MS = 10_000;

// rtabmap and AMCL respectively; whichever publishes wins (last-writer).
const POSE_TOPICS = ['/localization_pose', '/amcl_pose'];
const POSE_MESSAGE_TYPE = 'geometry_msgs/PoseWithCovarianceStamped';

export type LocalizationLevel = 'good' | 'fair' | 'poor' | 'stale' | 'unknown';

export interface LocalizationJump {
  distance: number;
  timestamp: number;
}

export interface LocalizationConfidence {
  level: LocalizationLevel;
  /** Position standard deviation in meters (max of x/y). */
  sigmaXY: number | null;
  /** Yaw standard deviation in radians. */
  sigmaYaw: number | null;
  /** Topic that delivered the last valid covariance. */
  source: string | null;
  /** Date.now() of the last valid (non-sentinel) message. */
  lastMessageTime: number | null;
  /** Non-null for a short window after a pose jump is detected. */
  lastJump: LocalizationJump | null;
}

interface PoseWithCovarianceStampedMessage {
  pose: {
    pose: { position: { x: number; y: number; z: number } };
    covariance: number[];
  };
}

export default function useLocalizationConfidence(): LocalizationConfidence {
  const { connection } = useRobotConnection();

  const [sigmaXY, setSigmaXY] = useState<number | null>(null);
  const [sigmaYaw, setSigmaYaw] = useState<number | null>(null);
  const [source, setSource] = useState<string | null>(null);
  const [lastMessageTime, setLastMessageTime] = useState<number | null>(null);
  const [isStale, setIsStale] = useState(false);
  const [lastJump, setLastJump] = useState<LocalizationJump | null>(null);

  const lastValidTimeRef = useRef<number | null>(null);
  const prevPoseRef = useRef<{ x: number; y: number; t: number; source: string } | null>(null);
  const jumpTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  useEffect(() => {
    const reset = () => {
      setSigmaXY(null);
      setSigmaYaw(null);
      setSource(null);
      setLastMessageTime(null);
      setIsStale(false);
      setLastJump(null);
      lastValidTimeRef.current = null;
      prevPoseRef.current = null;
    };

    if (!connection.ros || !connection.online) {
      reset();
      return;
    }

    const handleMessage = (topicName: string, msg: PoseWithCovarianceStampedMessage) => {
      const now = Date.now();
      const position = msg.pose?.pose?.position;
      const cov = msg.pose?.covariance;

      // Jump detection runs even on sentinel messages: rtabmap's between-update
      // poses are valid odometry-propagated poses. Only compare within the same
      // source topic — an AMCL↔rtabmap frame offset is not a jump.
      if (position) {
        const prev = prevPoseRef.current;
        if (prev && prev.source === topicName) {
          const dx = position.x - prev.x;
          const dy = position.y - prev.y;
          const distance = Math.hypot(dx, dy);
          const dt = (now - prev.t) / 1000;
          // The speed gate keeps a robot moving at normal speed from tripping
          // the distance threshold at ~1 Hz sampling.
          if (distance > JUMP_DISTANCE_M && dt > 0 && distance / dt > MAX_PLAUSIBLE_SPEED_MPS) {
            setLastJump({ distance, timestamp: now });
            if (jumpTimerRef.current) clearTimeout(jumpTimerRef.current);
            jumpTimerRef.current = setTimeout(() => setLastJump(null), JUMP_DISPLAY_MS);
          }
        }
        prevPoseRef.current = { x: position.x, y: position.y, t: now, source: topicName };
      }

      if (!cov || cov.length < 36) return;
      const varX = cov[0];
      const varY = cov[7];
      const varYaw = cov[35];

      const isValid = (v: number) =>
        Number.isFinite(v) && v > 0 && v < COVARIANCE_SENTINEL_MAX;
      if (!isValid(varX) || !isValid(varY) || !isValid(varYaw)) return;

      setSigmaXY(Math.sqrt(Math.max(varX, varY)));
      setSigmaYaw(Math.sqrt(varYaw));
      setSource(topicName);
      setLastMessageTime(now);
      setIsStale(false);
      lastValidTimeRef.current = now;
    };

    const topics = POSE_TOPICS.map((name) => {
      const topic = new ROSLIB.Topic({
        ros: connection.ros!,
        name,
        messageType: POSE_MESSAGE_TYPE,
        throttle_rate: 1000, // 1 Hz is plenty for a meter
        queue_size: 1,
      });
      topic.subscribe((msg: unknown) =>
        handleMessage(name, msg as PoseWithCovarianceStampedMessage)
      );
      return topic;
    });

    // Staleness keys off the last VALID message so rtabmap's sentinel spam
    // can't keep the meter looking fresh after localization stops updating.
    const staleInterval = setInterval(() => {
      const lastValid = lastValidTimeRef.current;
      if (lastValid !== null && Date.now() - lastValid > STALE_TIMEOUT_MS) {
        setIsStale(true);
      }
    }, STALE_CHECK_INTERVAL_MS);

    return () => {
      topics.forEach((topic) => topic.unsubscribe());
      clearInterval(staleInterval);
      if (jumpTimerRef.current) {
        clearTimeout(jumpTimerRef.current);
        jumpTimerRef.current = null;
      }
      reset();
    };
  }, [connection.ros, connection.online]);

  let level: LocalizationLevel = 'unknown';
  if (sigmaXY !== null && sigmaYaw !== null) {
    if (isStale) level = 'stale';
    else if (sigmaXY < SIGMA_XY_GOOD_M && sigmaYaw < SIGMA_YAW_GOOD_RAD) level = 'good';
    else if (sigmaXY < SIGMA_XY_FAIR_M && sigmaYaw < SIGMA_YAW_FAIR_RAD) level = 'fair';
    else level = 'poor';
  }

  return { level, sigmaXY, sigmaYaw, source, lastMessageTime, lastJump };
}
