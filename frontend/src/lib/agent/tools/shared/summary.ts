/**
 * Human-readable one-line summaries of tool calls for the chat UI, so a chip
 * reads "run subtask · go to place "kitchen"" instead of just the tool name.
 * Mirrors the flow nodes' getConfigSummary idiom: short, truncated, and it
 * never throws (args come from the model and may be malformed).
 */

const MAX_LEN = 60;

export function truncateSummary(s: string, max = MAX_LEN): string {
  const t = s.trim();
  return t.length > max ? `${t.slice(0, max - 1)}…` : t;
}

function quote(v: unknown, max = 40): string {
  return `"${truncateSummary(String(v), max)}"`;
}

/** Args whose value is the human-meaningful target, in priority order. */
const PRIORITY_KEYS = [
  'description',
  'question',
  'query',
  'text',
  'place_name',
  'route_name',
  'name',
  'criteria',
  'success_criteria',
  'condition',
  'goal',
  'target',
  'gesture',
  'state',
  'section',
  'keyword',
];

function genericSummary(args: Record<string, unknown> | undefined): string | null {
  if (!args || typeof args !== 'object') return null;
  for (const key of PRIORITY_KEYS) {
    const v = (args as Record<string, unknown>)[key];
    if (typeof v === 'string' && v.trim()) return quote(v);
  }
  return null;
}

/** Per-tool formatting where the generic key pick reads poorly. */
const SPECIAL: Record<
  string,
  (args: Record<string, any>) => string | null
> = {
  run_subtask: (a) => {
    if (typeof a?.tool !== 'string' || !a.tool) return null;
    const inner = a.tool.replace(/_/g, ' ');
    const innerSummary =
      specialFor(a.tool)?.(a.args ?? {}) ?? genericSummary(a.args);
    return innerSummary ? `${inner} ${innerSummary}` : inner;
  },
  move_relative: (a) =>
    typeof a?.distance === 'number' && typeof a?.direction === 'string'
      ? `${a.distance}m ${a.direction}`
      : null,
  turn: (a) => (typeof a?.degrees === 'number' ? `${a.degrees}°` : null),
  wait: (a) =>
    typeof a?.battery_at_least_percent === 'number'
      ? `until battery ≥ ${a.battery_at_least_percent}%`
      : typeof a?.seconds === 'number'
        ? `${a.seconds}s`
        : null,
  go_to_coordinates: (a) =>
    typeof a?.x === 'number' && typeof a?.y === 'number'
      ? `(${a.x.toFixed(1)}, ${a.y.toFixed(1)})`
      : null,
  set_light: (a) => (typeof a?.on === 'boolean' ? (a.on ? 'on' : 'off') : null),
  set_anti_collision: (a) =>
    typeof a?.enabled === 'boolean' ? (a.enabled ? 'on' : 'off') : null,
  set_emergency_stop: (a) =>
    typeof a?.enabled === 'boolean' ? (a.enabled ? 'on' : 'off') : null,
  update_subtask: (a) =>
    typeof a?.index === 'number' && typeof a?.status === 'string'
      ? `#${a.index + 1} → ${a.status}`
      : null,
  arm_watch: (a) => {
    const what =
      typeof a?.condition === 'string' && a.condition
        ? a.condition
        : typeof a?.keyword === 'string' && a.keyword
          ? a.keyword
          : null;
    return what
      ? `${typeof a?.type === 'string' ? a.type : 'watch'}: ${truncateSummary(what, 40)}`
      : null;
  },
  see: (a) =>
    typeof a?.question === 'string' && a.question.trim()
      ? quote(a.question)
      : typeof a?.camera === 'string' && a.camera !== 'front'
        ? `${a.camera} camera`
        : null,
  run_script: (a) =>
    typeof a?.description === 'string' && a.description.trim()
      ? truncateSummary(a.description, 50)
      : null,
  read_sensors: (a) =>
    Array.isArray(a?.sensors) && a.sensors.length > 0
      ? a.sensors.join(', ')
      : null,
};

/** Own-property lookup — tool names are model-generated, so a bare index
 * would resolve Object.prototype members ("toString", "constructor"). */
function specialFor(
  name: string
): ((args: Record<string, any>) => string | null) | undefined {
  return Object.prototype.hasOwnProperty.call(SPECIAL, name)
    ? SPECIAL[name]
    : undefined;
}

/**
 * Best-effort summary of a tool call's arguments for display next to the tool
 * name. Returns null when there is nothing meaningful to show.
 */
export function summarizeToolCall(
  name: string,
  args: Record<string, unknown> | undefined | null
): string | null {
  try {
    const a = (args ?? {}) as Record<string, any>;
    const s = specialFor(name)?.(a) ?? genericSummary(a);
    return s ? truncateSummary(s) : null;
  } catch {
    return null;
  }
}
