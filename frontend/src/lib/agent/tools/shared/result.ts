export type StructuredToolResult =
  | { ok: true; message: string; post_state?: Record<string, unknown> }
  | { ok: false; code: string; detail: string; suggestion?: string };

export type StructuredToolError = Extract<StructuredToolResult, { ok: false }>;

export function encodeResult(r: StructuredToolResult): string {
  return JSON.stringify(r);
}

export function parseToolResult(s: string): StructuredToolResult | null {
  if (!s) return null;
  try {
    const v = JSON.parse(s);
    if (v && typeof v === 'object' && 'ok' in v) {
      if (v.ok === true && typeof v.message === 'string') return v as StructuredToolResult;
      if (v.ok === false && typeof v.code === 'string' && typeof v.detail === 'string') {
        return v as StructuredToolResult;
      }
    }
  } catch {
    // not JSON
  }
  return null;
}

export function isErrorResultString(s: string): boolean {
  if (!s) return false;
  if (s.startsWith('Error')) return true;
  const parsed = parseToolResult(s);
  return parsed?.ok === false;
}

export function formatLastError(parsed: StructuredToolError): string {
  return parsed.suggestion
    ? `${parsed.code}: ${parsed.detail} — suggestion: ${parsed.suggestion}`
    : `${parsed.code}: ${parsed.detail}`;
}
