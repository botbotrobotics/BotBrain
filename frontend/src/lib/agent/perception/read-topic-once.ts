/**
 * One-shot topic read for the read_sensors tool: subscribe directly with
 * roslib, resolve on the first message, unsubscribe. Resolves the message
 * type via /rosapi/topic_type when not supplied.
 */

import * as ROSLIB from 'roslib';

export async function resolveTopicType(
  ros: ROSLIB.Ros,
  topic: string,
  timeoutMs = 3000
): Promise<string | null> {
  return new Promise((resolve) => {
    let settled = false;
    const finish = (v: string | null) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      resolve(v);
    };
    const timer = setTimeout(() => finish(null), timeoutMs);
    try {
      const service = new ROSLIB.Service({
        ros,
        name: '/rosapi/topic_type',
        serviceType: 'rosapi/srv/TopicType',
      });
      service.callService(
        { topic } as any,
        (res: any) => finish(res?.type || null),
        () => finish(null)
      );
    } catch {
      finish(null);
    }
  });
}

export async function readTopicOnce(
  ros: ROSLIB.Ros,
  topic: string,
  opts: { messageType?: string; timeoutMs?: number } = {}
): Promise<unknown | null> {
  const timeoutMs = opts.timeoutMs ?? 3000;
  const normalized = topic.startsWith('/') ? topic : `/${topic}`;
  const messageType =
    opts.messageType ?? (await resolveTopicType(ros, normalized, timeoutMs));
  if (!messageType) return null;

  return new Promise((resolve) => {
    let settled = false;
    const listener = new ROSLIB.Topic({
      ros,
      name: normalized,
      messageType,
    });
    const finish = (v: unknown | null) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      try {
        listener.unsubscribe();
      } catch {
        // already gone
      }
      resolve(v);
    };
    const timer = setTimeout(() => finish(null), timeoutMs);
    listener.subscribe((msg: unknown) => finish(msg));
  });
}
