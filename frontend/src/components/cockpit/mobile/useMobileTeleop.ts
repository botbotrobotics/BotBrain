'use client';

import { useCallback, useEffect, useRef } from 'react';
import { Vector2 } from 'three';
import { Vector3 } from 'roslib';
import useJoystickMove from '@/hooks/useJoystickMove';
import type { TouchJoystickVector } from './MobileTouchJoystick';

// Immediate publishes are throttled to ~20 Hz; a 10 Hz heartbeat runs while a
// stick is engaged so the robot keeps receiving cmd_vel even when the thumb
// holds still. (The old nipplejs path effectively published at 4 Hz.)
const PUBLISH_MIN_INTERVAL_MS = 50;
const HEARTBEAT_MS = 100;

/**
 * Bridges the two MobileTouchJoystick zones into the shared publish pipeline
 * (useJoystickMove → useRobotVelocityPublisher → cmd_vel_nipple).
 *
 * Axis conventions (matching the desktop nipplejs mapping in ui/joysticks.tsx,
 * translated from nipplejs up-positive y to screen down-positive y):
 * - left zone  → linear  = Vector2(-y, -x)   (up = forward, left = strafe left)
 * - right zone → angular = Vector3({ y, z: -x })
 */
export default function useMobileTeleop() {
  const { joystickMove } = useJoystickMove();

  const joystickMoveRef = useRef(joystickMove);
  joystickMoveRef.current = joystickMove;

  const linearRef = useRef(new Vector2());
  const angularRef = useRef(new Vector3());
  const engagedCountRef = useRef(0);
  const heartbeatRef = useRef<ReturnType<typeof setInterval> | null>(null);
  const lastSentRef = useRef(0);

  const publish = useCallback((force = false) => {
    const now = performance.now();
    if (!force && now - lastSentRef.current < PUBLISH_MIN_INTERVAL_MS) return;
    lastSentRef.current = now;
    joystickMoveRef.current({
      stick: 'left',
      linear: linearRef.current,
      angular: angularRef.current,
      inputSource: 'joystick',
    });
  }, []);

  const stopHeartbeat = useCallback(() => {
    if (heartbeatRef.current !== null) {
      clearInterval(heartbeatRef.current);
      heartbeatRef.current = null;
    }
  }, []);

  const onEngage = useCallback(() => {
    engagedCountRef.current += 1;
    if (engagedCountRef.current === 1 && heartbeatRef.current === null) {
      heartbeatRef.current = setInterval(() => publish(true), HEARTBEAT_MS);
    }
  }, [publish]);

  const onRelease = useCallback(() => {
    engagedCountRef.current = Math.max(0, engagedCountRef.current - 1);
    if (engagedCountRef.current === 0) {
      stopHeartbeat();
      // Final publish carries the zero vector the stick sent on release
      publish(true);
    }
  }, [publish, stopHeartbeat]);

  const onLeftVector = useCallback(
    (v: TouchJoystickVector) => {
      linearRef.current.set(-v.y, -v.x);
      publish();
    },
    [publish]
  );

  const onRightVector = useCallback(
    (v: TouchJoystickVector) => {
      angularRef.current = new Vector3({ y: v.y, z: -v.x });
      publish();
    },
    [publish]
  );

  // Safety: if the overlay unmounts mid-drive (chrome hidden, tab switch),
  // stop the heartbeat and send one zero twist.
  useEffect(() => {
    return () => {
      stopHeartbeat();
      if (engagedCountRef.current > 0) {
        engagedCountRef.current = 0;
        linearRef.current.set(0, 0);
        angularRef.current = new Vector3();
        joystickMoveRef.current({
          stick: 'left',
          linear: linearRef.current,
          angular: angularRef.current,
          inputSource: 'joystick',
        });
      }
    };
  }, [stopHeartbeat]);

  return { onLeftVector, onRightVector, onEngage, onRelease };
}
