import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { readTopicOnce } from '../../perception/read-topic-once';

const SENSOR_KEYS = ['gas', 'environment', 'battery', 'motor_temp', 'imu'] as const;

const schema = z.object({
  sensors: z
    .array(z.enum(SENSOR_KEYS))
    .optional()
    .describe('Which sensors to read. Omit for all available.'),
});

/** Compact a raw ROS message into a short JSON-ish line for the model. */
function compact(value: unknown, maxLen = 400): string {
  try {
    const s = JSON.stringify(value, (key, v) => {
      // Drop bulky array payloads (covariances etc.) — keep scalars.
      if (Array.isArray(v) && v.length > 12) return `[${v.length} values]`;
      if (typeof v === 'number') return Math.round(v * 1000) / 1000;
      return v;
    });
    return s.length > maxLen ? `${s.slice(0, maxLen)}…` : s;
  } catch {
    return String(value);
  }
}

export const readSensors: AgentToolDefinition<typeof schema> = {
  name: 'read_sensors',
  category: 'status',
  description:
    'Read the robot\'s onboard inspection sensors: gas sensor, environmental sensor (temperature/humidity), battery, motor temperatures, IMU. Use during patrol/inspection missions ("check the air quality here", "any gas detected?") and to enrich inspection reports. Battery basics are already in [state] — only use this for the detailed sensors.',
  schema,
  readOnly: true,
  handler: async (context, { sensors }) => {
    const wanted = new Set(sensors ?? SENSOR_KEYS);
    const lines: string[] = [];
    const raw: Record<string, unknown> = {};

    if (wanted.has('battery')) {
      const b = context.getBatteryState();
      if (b) {
        lines.push(
          `battery: ${Math.round(b.percentage)}%${b.power_supply_status === 1 ? ' (charging)' : ''}, ${b.voltage?.toFixed?.(1) ?? '?'}V`
        );
        raw.battery = { percentage: b.percentage, voltage: b.voltage };
      } else {
        lines.push('battery: no data');
      }
    }

    const ros = context.ros;
    const topicFor: Record<string, string | undefined> = {
      gas: context.perceptionTopics?.gasSensor,
      environment: context.perceptionTopics?.envSensor,
      motor_temp: context.perceptionTopics?.motorTemp,
      imu: 'imu',
    };

    if (!ros) {
      if (lines.length === 0) {
        return encodeResult({
          ok: false,
          code: 'offline',
          detail: 'Robot is not connected — no sensors readable.',
        });
      }
    } else {
      const reads = (['gas', 'environment', 'motor_temp', 'imu'] as const)
        .filter((k) => wanted.has(k))
        .map(async (k) => {
          const topic = topicFor[k];
          if (!topic) {
            lines.push(`${k}: not available on this robot`);
            return;
          }
          const msg = await readTopicOnce(ros, topic, { timeoutMs: 3000 });
          if (msg === null) {
            lines.push(`${k}: no data (topic ${topic} silent)`);
          } else {
            lines.push(`${k}: ${compact(msg)}`);
            raw[k] = msg;
          }
        });
      await Promise.all(reads);
    }

    return encodeResult({
      ok: true,
      message: `Sensor readings:\n${lines.join('\n')}`,
      post_state: { readings: raw },
    });
  },
};
