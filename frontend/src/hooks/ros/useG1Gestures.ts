'use client';

import { useSyncExternalStore } from 'react';
import { RobotActionTypeName } from '@/types/RobotActionTypes';
import { useLanguage } from '@/contexts/LanguageContext';

/**
 * G1 preset arm gestures. They go through the same `mode` service as the
 * other G1 commands; the value is the mode string the G1 backend expects.
 * They only run while the robot is walking (`run`), don't change its mode,
 * and the service only answers once the gesture is over (a few seconds).
 */
export const G1_GESTURE_MODES = {
  faceWave: 'face_wave',
  highWave: 'high_wave',
  rightKiss: 'right_kiss',
  clap: 'clap',
} as const satisfies Partial<Record<RobotActionTypeName, string>>;

export type G1GestureName = keyof typeof G1_GESTURE_MODES;

export const G1_GESTURES = Object.keys(G1_GESTURE_MODES) as G1GestureName[];

export function isG1Gesture(action: string): action is G1GestureName {
  return action in G1_GESTURE_MODES;
}

// The answer normally arrives within a few seconds. Past this, the gesture is
// treated as failed, so a lost response can't lock the buttons for good.
const GESTURE_TIMEOUT_MS = 30_000;

export interface G1GestureError {
  action: G1GestureName;
  message: string;
  // Tells two identical errors in a row apart
  at: number;
}

interface G1GestureState {
  pending: G1GestureName | null;
  lastError: G1GestureError | null;
}

// Module-level store, so every button (command bar, dashboard widgets, mobile
// cockpit) sees the same gesture in flight
let state: G1GestureState = { pending: null, lastError: null };
let runToken = 0;
let activeToken: number | null = null;
let timeoutTimer: ReturnType<typeof setTimeout> | null = null;
const listeners = new Set<() => void>();

function setState(next: Partial<G1GestureState>) {
  state = { ...state, ...next };
  listeners.forEach((listener) => listener());
}

function subscribe(listener: () => void) {
  listeners.add(listener);
  return () => {
    listeners.delete(listener);
  };
}

function clearTimeoutTimer() {
  if (timeoutTimer) clearTimeout(timeoutTimer);
  timeoutTimer = null;
}

/**
 * Marks `action` as the gesture in flight. Returns null when another gesture
 * is still running. Otherwise returns `finish`, to call when the response
 * arrives: it returns false if this run already ended (timed out or was
 * cancelled), in which case the late response should be ignored.
 */
export function startGesture(
  action: G1GestureName,
  onTimeout: () => void
): (() => boolean) | null {
  if (state.pending) return null;

  const token = ++runToken;
  activeToken = token;
  clearTimeoutTimer();
  timeoutTimer = setTimeout(() => {
    if (activeToken !== token) return;
    activeToken = null;
    timeoutTimer = null;
    setState({ pending: null });
    onTimeout();
  }, GESTURE_TIMEOUT_MS);
  setState({ pending: action });

  return () => {
    if (activeToken !== token) return false;
    activeToken = null;
    clearTimeoutTimer();
    setState({ pending: null });
    return true;
  };
}

/** Drops the gesture in flight without reporting it, e.g. on disconnect */
export function cancelGesture() {
  if (activeToken === null && !state.pending) return;
  activeToken = null;
  clearTimeoutTimer();
  setState({ pending: null });
}

export function reportGestureError(action: G1GestureName, message: string) {
  setState({ lastError: { action, message, at: Date.now() } });
}

export function useG1GestureState(): G1GestureState {
  return useSyncExternalStore(subscribe, () => state, () => state);
}

/**
 * How a robot action button should behave while a gesture runs: the running
 * gesture shows a spinner, and the other gestures are disabled until it ends.
 * Non-gesture actions are never affected.
 */
export function useGestureGate(action: RobotActionTypeName) {
  const { t } = useLanguage();
  const { pending } = useG1GestureState();
  const isGesture = isG1Gesture(action);
  const disabled = isGesture && pending !== null;
  return {
    isGesture,
    loading: isGesture && pending === action,
    disabled,
    reason: disabled ? t('actionButtons', 'gestureBusy') : undefined,
  };
}
