'use client';

import { useEffect, useMemo, useRef, useState } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import useRosTopics from './useRosTopics';
import { PointCloud2 } from '@/interfaces/ros/PointCloud2';
import { resolveStaticTransform } from '@/utils/ros/tf-static';

/**
 * Preferred 3D lidar sources, best first.
 *
 * The first two are a BotBrain-mounted lidar (frame `unilidar_lidar`), when one
 * is fitted; the deskewed stream is motion-corrected.
 * `/pointcloud` is the default source: each robot package bridges
 * its own sensor onto it — the Go2/Go2-W republish the robot's L1 (re-framed to
 * `radar`), the G1's livox driver remaps straight onto it, and the Tita feeds it
 * from its camera. Raw /utlidar/* stays off the list on purpose: it is stamped
 * with the lidar's own clock and labelled with a frame that has no TF, so it
 * cannot be placed.
 */
export const PREFERRED_POINTCLOUD_TOPICS = [
  '/pointcloud/deskewed',
  '/unilidar/cloud_raw',
  '/pointcloud',
];

/** ~5 Hz server-side cap — a raw L1 cloud is ~172KB/frame over CBOR; 10 Hz
 *  would flood remote proxy links shared with teleop video. */
const THROTTLE_MS = 200;
/** Silence window before the watchdog escalates (CBOR → JSON → next topic). */
const WATCHDOG_MS = 4000;

interface UseRosPointCloudResult {
  /** True when a live PointCloud2 source is selected (drives the LaserScan fallback). */
  hasPointCloud: boolean;
  topicName: string | null;
}

/**
 * Subscribes to the best available PointCloud2 topic and delivers raw messages
 * through a callback (no React state per frame — messages are ~170KB and go
 * straight to the viewer's worker).
 *
 * Also owns the one-shot /tf_static resolution of the cloud's frame →
 * base_link mount transform, passed alongside each message (null until
 * resolved; the viewer falls back to the legacy z=0.16 offset).
 *
 * A staged watchdog covers silent failure modes of a subscription that has
 * never delivered: 4s without a first message on CBOR resubscribes with JSON
 * (some rosbridge builds silently drop CBOR for certain types); 4 more seconds
 * moves to the next candidate topic (some topics exist but never publish);
 * when all candidates are exhausted, `hasPointCloud` goes false so the caller
 * can re-engage its 2D fallback.
 *
 * Once a subscription has delivered, silence is a publisher pause, not a
 * transport mismatch — the Go2's own L1 can stop for a few seconds, or a busy
 * tab can hold messages back. The watchdog then only re-arms: the subscription
 * stays up and the cloud resumes with the messages. Escalating there would
 * swap a working codec, then demote to the 2D fallback, which clears the cloud
 * and never comes back until the LIDAR toggle is cycled.
 */
export default function useRosPointCloud(opts: {
  enabled: boolean;
  onCloud: (msg: PointCloud2, lidarToBase: number[] | null) => void;
}): UseRosPointCloudResult {
  const { connection, topicManager } = useRobotConnection();
  const { topics, refresh } = useRosTopics();

  const onCloudRef = useRef(opts.onCloud);
  onCloudRef.current = opts.onCloud;

  const [candidateIdx, setCandidateIdx] = useState(0);
  const [useJson, setUseJson] = useState(false);
  const [demoted, setDemoted] = useState(false);

  // Key first, array derived from the key: candidates keeps a stable identity
  // across topic refetches with identical content, so the heavy subscription
  // effect doesn't tear down/recreate on every reconnect.
  const candidatesKey = useMemo(() => {
    const byName = new Map(topics.map((t) => [t.name, t.type]));
    return PREFERRED_POINTCLOUD_TOPICS.filter((name) =>
      byName.get(name)?.endsWith('PointCloud2')
    ).join('|');
  }, [topics]);
  const candidates = useMemo(
    () => (candidatesKey ? candidatesKey.split('|') : []),
    [candidatesKey]
  );

  // New robot / fresh topic list → restart the selection state machine.
  useEffect(() => {
    setCandidateIdx(0);
    setUseJson(false);
    setDemoted(false);
  }, [candidatesKey, connection.ros]);

  // Toggle-on rising edge → re-discover topics and re-arm escalation. Covers
  // lidar drivers that advertise after the dashboard connected (topic
  // discovery is otherwise one-shot per connection) and transient publisher
  // outages that demoted the source mid-session.
  const prevEnabledRef = useRef(false);
  useEffect(() => {
    if (opts.enabled && !prevEnabledRef.current) {
      refresh();
      setCandidateIdx(0);
      setUseJson(false);
      setDemoted(false);
    }
    prevEnabledRef.current = opts.enabled;
  }, [opts.enabled, refresh]);

  const selectedTopic = !demoted ? candidates[candidateIdx] ?? null : null;

  // TF mount transform, cached per (connection, frame).
  const tfMatrixRef = useRef<number[] | null>(null);
  const tfFrameRef = useRef<string | null>(null);
  const tfResolverRef = useRef<{ cancel(): void } | null>(null);
  // Backoff gate: after a resolution timeout, don't re-subscribe /tf_static
  // on the very next message.
  const tfRetryAtRef = useRef(0);

  useEffect(() => {
    // Connection changed → forget the cached transform.
    tfMatrixRef.current = null;
    tfFrameRef.current = null;
    tfRetryAtRef.current = 0;
    tfResolverRef.current?.cancel();
    tfResolverRef.current = null;
    return () => {
      // Unmount: don't leave an in-flight /tf_static subscription running
      // out its 5s timeout on the shared TopicManager.
      tfResolverRef.current?.cancel();
      tfResolverRef.current = null;
    };
  }, [connection.ros]);

  useEffect(() => {
    if (!opts.enabled || !connection.online || !topicManager || !selectedTopic) {
      return;
    }

    let disposed = false;
    let watchdog: ReturnType<typeof setTimeout> | null = null;
    // This subscription has delivered at least once, so the topic and codec work.
    let received = false;
    // Warn once per pause, not every watchdog period.
    let warnedPause = false;

    const escalate = () => {
      if (disposed) return;
      // rAF-coalesced dispatch pauses in hidden tabs — silence there is
      // expected, not a transport failure. Re-arm and check again later.
      if (typeof document !== 'undefined' && document.hidden) {
        restartWatchdog();
        return;
      }
      if (received) {
        if (!warnedPause) {
          warnedPause = true;
          console.warn(
            `[useRosPointCloud] ${selectedTopic} paused — keeping the subscription until it resumes`
          );
        }
        restartWatchdog();
        return;
      }
      if (!useJson) {
        console.warn(
          `[useRosPointCloud] No message from ${selectedTopic} over CBOR in ${WATCHDOG_MS}ms — retrying with JSON`
        );
        setUseJson(true);
      } else if (candidateIdx + 1 < candidates.length) {
        console.warn(
          `[useRosPointCloud] ${selectedTopic} is silent — trying ${candidates[candidateIdx + 1]}`
        );
        setUseJson(false);
        setCandidateIdx(candidateIdx + 1);
      } else {
        console.warn(
          '[useRosPointCloud] All pointcloud candidates silent — falling back to LaserScan'
        );
        setDemoted(true);
      }
    };

    const restartWatchdog = () => {
      if (watchdog) clearTimeout(watchdog);
      watchdog = setTimeout(escalate, WATCHDOG_MS);
    };

    const handleMessage = (msg: PointCloud2) => {
      if (disposed) return;
      received = true;
      warnedPause = false;
      restartWatchdog();

      const frame = msg.header?.frame_id ?? '';
      if (frame && frame !== tfFrameRef.current && Date.now() >= tfRetryAtRef.current) {
        tfFrameRef.current = frame;
        tfResolverRef.current?.cancel();
        const resolver = resolveStaticTransform({
          topicManager,
          targetFrame: frame,
        });
        tfResolverRef.current = resolver;
        resolver.promise.then((result) => {
          // A canceled/superseded resolver must not touch the latches.
          if (tfResolverRef.current !== resolver) return;
          if (result.resolved) {
            tfMatrixRef.current = result.matrix;
          } else {
            // Timeout: un-latch the frame so a later message retries (with
            // backoff) instead of pinning the session to the fallback mount.
            tfFrameRef.current = null;
            tfRetryAtRef.current = Date.now() + 10_000;
          }
        });
      }

      onCloudRef.current(msg, tfMatrixRef.current);
    };

    restartWatchdog();
    const unsubscribe = topicManager.subscribe<PointCloud2>(
      `pointcloud_${selectedTopic}`,
      handleMessage,
      {
        customTopic: selectedTopic,
        customMessageType: 'sensor_msgs/msg/PointCloud2',
        compression: useJson ? 'none' : 'cbor',
        throttleRateMs: THROTTLE_MS,
        highFrequency: true,
      }
    );

    return () => {
      disposed = true;
      if (watchdog) clearTimeout(watchdog);
      unsubscribe();
    };
  }, [
    opts.enabled,
    connection.online,
    topicManager,
    selectedTopic,
    useJson,
    candidateIdx,
    candidates,
  ]);

  return { hasPointCloud: selectedTopic !== null, topicName: selectedTopic };
}
