/**
 * Standing watch system for long-horizon missions: arm a condition, the
 * robot keeps working (or waiting) locally, and the agent is woken with an
 * event message when the condition fires — no LLM polling loops.
 *
 * Two watcher types (per user's design choice):
 *  - vision: a natural-language condition checked by a cheap Gemini ER call
 *    on the live camera frame every N seconds ("a person is visible",
 *    "the door at the end of the hallway is open").
 *  - speech: fires when the robot's microphone hears speech (optionally
 *    containing a keyword), delivering the transcript.
 *
 * Events flow through the same channel as mid-mission user messages, so the
 * existing machinery (drain between iterations, defer queued writes, wake a
 * new turn when idle) applies unchanged.
 */

import * as ROSLIB from 'roslib';

export interface VisionWatchSpec {
  type: 'vision';
  condition: string;
  intervalS?: number; // default 20, min 10 (protects the shared ER quota)
  once?: boolean; // default true
}

export interface SpeechWatchSpec {
  type: 'speech';
  keyword?: string; // fire only when transcript contains this (else any speech)
  once?: boolean; // default true
}

export type WatchSpec = VisionWatchSpec | SpeechWatchSpec;

export interface WatchInfo {
  id: string;
  type: 'vision' | 'speech';
  description: string;
  armedAt: number;
  fires: number;
}

export interface WatcherDeps {
  /** Cheap ER yes/no check on the live frame. Returns null on error. */
  checkVisionCondition: (condition: string) => Promise<{ yes: boolean; evidence: string } | null>;
  /** roslib handle for the speech topic (null when offline). */
  getRos: () => ROSLIB.Ros | null;
  speechTopic?: string; // default /speech_to_text
  /** Deliver an event to the agent (injection queue or new turn). */
  onEvent: (text: string) => void;
}

interface ActiveWatch {
  info: WatchInfo;
  spec: WatchSpec;
  timer?: ReturnType<typeof setInterval>;
  speechSub?: { unsubscribe: () => void };
  checking?: boolean;
}

const MIN_VISION_INTERVAL_S = 10;

let idCounter = 0;

export class WatcherManager {
  private deps: WatcherDeps;
  private watches = new Map<string, ActiveWatch>();

  constructor(deps: WatcherDeps) {
    this.deps = deps;
  }

  list(): WatchInfo[] {
    return Array.from(this.watches.values()).map((w) => w.info);
  }

  hasArmed(): boolean {
    return this.watches.size > 0;
  }

  arm(spec: WatchSpec): WatchInfo {
    const id = `w${++idCounter}`;
    const description =
      spec.type === 'vision'
        ? `vision: "${spec.condition}" every ${Math.max(MIN_VISION_INTERVAL_S, spec.intervalS ?? 20)}s`
        : `speech${spec.keyword ? ` containing "${spec.keyword}"` : ''}`;
    const watch: ActiveWatch = {
      info: { id, type: spec.type, description, armedAt: Date.now(), fires: 0 },
      spec,
    };

    if (spec.type === 'vision') {
      const intervalMs =
        Math.max(MIN_VISION_INTERVAL_S, spec.intervalS ?? 20) * 1000;
      watch.timer = setInterval(() => void this.runVisionCheck(watch), intervalMs);
    } else {
      this.attachSpeech(watch, spec);
    }

    this.watches.set(id, watch);
    return watch.info;
  }

  disarm(id: string): boolean {
    const watch = this.watches.get(id);
    if (!watch) return false;
    this.teardown(watch);
    this.watches.delete(id);
    return true;
  }

  disarmAll(): void {
    for (const watch of this.watches.values()) this.teardown(watch);
    this.watches.clear();
  }

  private teardown(watch: ActiveWatch): void {
    if (watch.timer) clearInterval(watch.timer);
    if (watch.speechSub) {
      try {
        watch.speechSub.unsubscribe();
      } catch {
        // already gone
      }
    }
  }

  private fire(watch: ActiveWatch, text: string): void {
    watch.info.fires++;
    const once = watch.spec.once !== false;
    if (once) this.disarm(watch.info.id);
    this.deps.onEvent(text);
  }

  private async runVisionCheck(watch: ActiveWatch): Promise<void> {
    if (watch.checking) return; // previous check still in flight
    const spec = watch.spec as VisionWatchSpec;
    watch.checking = true;
    try {
      const result = await this.deps.checkVisionCondition(spec.condition);
      if (result?.yes) {
        this.fire(
          watch,
          `[watch ${watch.info.id} triggered] Vision condition is now TRUE: "${spec.condition}". Evidence: ${result.evidence}`
        );
      }
    } catch {
      // Transient check failure — next interval retries.
    } finally {
      watch.checking = false;
    }
  }

  private attachSpeech(watch: ActiveWatch, spec: SpeechWatchSpec): void {
    const ros = this.deps.getRos();
    if (!ros) return; // armed but dormant; re-arm after reconnect
    const topic = new ROSLIB.Topic({
      ros,
      name: this.deps.speechTopic ?? '/speech_to_text',
      messageType: 'speech_recognition_msgs/SpeechRecognitionCandidates',
    });
    topic.subscribe((msg: any) => {
      const transcript: string = Array.isArray(msg?.transcript)
        ? msg.transcript.join(' ')
        : String(msg?.transcript ?? '');
      if (!transcript.trim()) return;
      if (
        spec.keyword &&
        !transcript.toLowerCase().includes(spec.keyword.toLowerCase())
      ) {
        return;
      }
      this.fire(
        watch,
        `[watch ${watch.info.id} triggered] The robot heard speech: "${transcript.trim()}"`
      );
    });
    watch.speechSub = topic;
  }
}
