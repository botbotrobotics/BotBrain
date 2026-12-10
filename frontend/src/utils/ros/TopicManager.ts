import * as ROSLIB from 'roslib';
import {
  topicsMessages,
  TopicMsgType,
  getRosTopic,
} from './topics-and-services';
import { getRosMsgType } from './messages';

export interface SubscribeOptions {
  /** Keep subscription alive even when refCount reaches 0 */
  persistent?: boolean;
  /** Use high-frequency settings (33ms throttle at manager level) */
  highFrequency?: boolean;
  /** Raw ROS topic path (bypasses topicsMessages lookup) */
  customTopic?: string;
  /** Custom message type (required when using customTopic) */
  customMessageType?: string;
  /** rosbridge server-side throttle_rate in ms (0 = no throttle).
   *  Caps how often the *server* forwards messages — crucial for high-bandwidth
   *  streams (raw images, point clouds) to avoid WebSocket buffer backlog. */
  throttleRateMs?: number;
  /** Override default 'cbor' compression. Some third-party messages
   *  (e.g. rtabmap_msgs/RGBDImage) don't have CBOR serializers registered
   *  on rosbridge; subscribing with 'none' is the workaround. */
  compression?: 'cbor' | 'none';
}

interface ManagedTopic {
  /** Resolved ROS topic name (e.g. "/compressed_camera") */
  rosTopicName: string;
  /** ROS message type (e.g. "sensor_msgs/CompressedImage") */
  messageType: string;
  /** Active ROSLIB.Topic instance, null when disconnected */
  roslibTopic: ROSLIB.Topic<unknown> | null;
  /** Set of listener callbacks */
  listeners: Set<(msg: unknown) => void>;
  /** Number of active subscribers (each subscribe() call increments) */
  refCount: number;
  /** Whether to keep alive at refCount 0 */
  persistent: boolean;
  /** Whether to apply high-frequency rAF batching */
  highFrequency: boolean;
  /** Server-side throttle_rate in ms (0 = no throttle) */
  throttleRateMs: number;
  /** 'cbor' (default, smaller) or 'none' (JSON; required for some message types) */
  compression: 'cbor' | 'none';
  /** Most recent message received */
  lastMessage: unknown | null;
  /** Pending rAF handle for batched dispatch (high-frequency topics) */
  rafHandle: number | null;
  /** Pending message scheduled for next-frame dispatch */
  pendingMessage: unknown | null;
  /** Pending idle-stop timer for persistent topics at refCount 0 */
  idleTimer: ReturnType<typeof setTimeout> | null;
}

/** How long a persistent topic keeps streaming after its last subscriber
 *  leaves. Long enough to survive quick view-mode swaps and remounts during
 *  navigation; short enough that camera streams stop flowing (and being
 *  CBOR-decoded) in the background once the user has really left the page.
 *  The entry and its lastMessage survive, so returning paints the cached
 *  frame instantly while the stream re-subscribes. */
const PERSISTENT_IDLE_STOP_MS = 10_000;

// Scheduler helpers: fall back to setTimeout in non-DOM environments (tests, SSR)
const scheduleFrame: (cb: FrameRequestCallback) => number =
  typeof globalThis !== 'undefined' && typeof globalThis.requestAnimationFrame === 'function'
    ? globalThis.requestAnimationFrame.bind(globalThis)
    : (cb) => (setTimeout(() => cb(Date.now()), 16) as unknown as number);

const cancelFrame: (handle: number) => void =
  typeof globalThis !== 'undefined' && typeof globalThis.cancelAnimationFrame === 'function'
    ? globalThis.cancelAnimationFrame.bind(globalThis)
    : (h) => clearTimeout(h as unknown as NodeJS.Timeout);

export class TopicManager {
  private ros: ROSLIB.Ros | null = null;
  private isDummy: boolean;
  private topics: Map<string, ManagedTopic> = new Map();

  constructor(ros: ROSLIB.Ros, isDummy: boolean = false) {
    this.ros = ros;
    this.isDummy = isDummy;
  }

  /**
   * Subscribe to a ROS topic with reference counting and message caching.
   * Returns an unsubscribe function.
   */
  subscribe<T>(
    topicKey: keyof typeof topicsMessages | string,
    callback: (msg: T) => void,
    options: SubscribeOptions = {}
  ): () => void {
    const {
      persistent = false,
      highFrequency = false,
      customTopic,
      customMessageType,
      throttleRateMs = 0,
      compression = 'cbor',
    } = options;

    // Resolve the topic name and message type
    const resolvedName = customTopic
      ? customTopic.startsWith('/')
        ? customTopic
        : `/${customTopic}`
      : getRosTopic(topicKey as keyof typeof topicsMessages, this.isDummy);

    const resolvedMessageType = customTopic
      ? customMessageType || 'sensor_msgs/CompressedImage'
      : getRosMsgType(
          TopicMsgType[topicKey as keyof typeof topicsMessages]
        );

    // Use resolved name as the map key
    const key = resolvedName;

    let managed = this.topics.get(key);

    if (managed) {
      // Topic already exists — add listener and bump refCount
      managed.listeners.add(callback as (msg: unknown) => void);
      managed.refCount++;
      // Upgrade to persistent if any subscriber requests it
      if (persistent) managed.persistent = true;

      // Cancel a pending idle-stop and resume the stream if it was stopped
      if (managed.idleTimer !== null) {
        clearTimeout(managed.idleTimer);
        managed.idleTimer = null;
      }
      if (managed.roslibTopic === null && this.ros) {
        this.createRoslibSubscription(managed);
      }

      // Immediately deliver cached message if available
      if (managed.lastMessage !== null) {
        try {
          callback(managed.lastMessage as T);
        } catch {
          // Ignore errors from immediate delivery
        }
      }
    } else {
      // Create new managed topic entry
      managed = {
        rosTopicName: resolvedName,
        messageType: resolvedMessageType,
        roslibTopic: null,
        listeners: new Set([callback as (msg: unknown) => void]),
        refCount: 1,
        persistent,
        highFrequency,
        throttleRateMs,
        compression,
        lastMessage: null,
        rafHandle: null,
        pendingMessage: null,
        idleTimer: null,
      };
      this.topics.set(key, managed);

      // Create the actual ROSLIB subscription
      if (this.ros) {
        this.createRoslibSubscription(managed);
      }
    }

    // Return unsubscribe function
    let unsubscribed = false;
    return () => {
      if (unsubscribed) return;
      unsubscribed = true;

      const m = this.topics.get(key);
      if (!m) return;

      m.listeners.delete(callback as (msg: unknown) => void);
      m.refCount = Math.max(0, m.refCount - 1);

      if (m.refCount === 0) {
        if (!m.persistent) {
          this.teardownTopic(key);
          return;
        }
        // Persistent topic with no subscribers left: stop the stream after a
        // grace period but keep the entry + lastMessage for instant paint on
        // return. Without this, camera streams keep flowing (and decoding)
        // on every page after one cockpit visit, until disconnect.
        if (m.idleTimer !== null) clearTimeout(m.idleTimer);
        m.idleTimer = setTimeout(() => {
          m.idleTimer = null;
          if (m.refCount !== 0) return;
          if (m.roslibTopic) {
            try {
              m.roslibTopic.unsubscribe();
            } catch {
              // Ignore cleanup errors
            }
            m.roslibTopic = null;
          }
          if (m.rafHandle !== null) {
            cancelFrame(m.rafHandle);
            m.rafHandle = null;
          }
          m.pendingMessage = null;
        }, PERSISTENT_IDLE_STOP_MS);
      }
    };
  }

  /**
   * Get the cached last message for a topic.
   */
  getLastMessage<T>(
    topicKey: keyof typeof topicsMessages | string,
    customTopic?: string
  ): T | null {
    const resolvedName = customTopic
      ? customTopic.startsWith('/')
        ? customTopic
        : `/${customTopic}`
      : getRosTopic(topicKey as keyof typeof topicsMessages, this.isDummy);

    const managed = this.topics.get(resolvedName);
    return (managed?.lastMessage as T) ?? null;
  }

  /**
   * Reattach all managed topics to a new ROS connection.
   * Called after reconnection. Clears cached messages (stale from old robot).
   */
  setRos(ros: ROSLIB.Ros): void {
    // Tear down all existing ROSLIB subscriptions
    for (const managed of this.topics.values()) {
      if (managed.roslibTopic) {
        try {
          managed.roslibTopic.unsubscribe();
        } catch {
          // Ignore cleanup errors
        }
        managed.roslibTopic = null;
      }
      // Cancel any pending batched dispatch from the old connection
      if (managed.rafHandle !== null) {
        cancelFrame(managed.rafHandle);
        managed.rafHandle = null;
      }
      managed.pendingMessage = null;
      // Clear cached messages — they're from the old connection/robot
      managed.lastMessage = null;
    }

    this.ros = ros;

    // Recreate subscriptions for topics that still have listeners. Idle
    // persistent topics (refCount 0) keep their entry but stay stopped —
    // nobody is watching, and their cache was just cleared anyway; the next
    // subscribe() resumes them.
    for (const [key, managed] of this.topics.entries()) {
      if (managed.refCount > 0) {
        if (managed.idleTimer !== null) {
          clearTimeout(managed.idleTimer);
          managed.idleTimer = null;
        }
        this.createRoslibSubscription(managed);
      } else if (!managed.persistent) {
        // No listeners and not persistent — clean up
        this.topics.delete(key);
      }
    }
  }

  /**
   * Full cleanup — unsubscribe everything and clear state.
   */
  destroy(): void {
    for (const [key] of this.topics) {
      this.teardownTopic(key);
    }
    this.topics.clear();
    this.ros = null;
  }

  // --- Private helpers ---

  private createRoslibSubscription(managed: ManagedTopic): void {
    if (!this.ros) return;

    const roslibTopic = new ROSLIB.Topic({
      ros: this.ros,
      name: managed.rosTopicName,
      messageType: managed.messageType,
      compression: managed.compression,
      throttle_rate: managed.throttleRateMs,
      queue_size: 1,
    });

    roslibTopic.subscribe((msg: unknown) => {
      // Always cache the latest message for immediate delivery on new subscribes
      managed.lastMessage = msg;

      if (managed.highFrequency) {
        // Coalesce to one listener dispatch per animation frame.
        // Latest message wins; intermediate messages between frames are dropped.
        managed.pendingMessage = msg;
        if (managed.rafHandle === null) {
          managed.rafHandle = scheduleFrame(() => {
            managed.rafHandle = null;
            const pending = managed.pendingMessage;
            managed.pendingMessage = null;
            if (pending === null) return;
            for (const listener of managed.listeners) {
              try {
                listener(pending);
              } catch {
                // Don't let one listener break others
              }
            }
          });
        }
        return;
      }

      // Non-high-frequency: dispatch synchronously
      for (const listener of managed.listeners) {
        try {
          listener(msg);
        } catch {
          // Don't let one listener break others
        }
      }
    });

    managed.roslibTopic = roslibTopic;
  }

  private teardownTopic(key: string): void {
    const managed = this.topics.get(key);
    if (!managed) return;

    if (managed.roslibTopic) {
      try {
        managed.roslibTopic.unsubscribe();
      } catch {
        // Ignore
      }
    }

    if (managed.rafHandle !== null) {
      cancelFrame(managed.rafHandle);
      managed.rafHandle = null;
    }
    managed.pendingMessage = null;

    if (managed.idleTimer !== null) {
      clearTimeout(managed.idleTimer);
      managed.idleTimer = null;
    }

    this.topics.delete(key);
  }
}
