import { NextRequest } from 'next/server';

const TARGET = 'https://generativelanguage.googleapis.com';

function extractApiKey(request: NextRequest): string | null {
  // LangChain ChatGoogleGenerativeAI sends the key as `?key=...` on the URL.
  // Direct fetch from our tools sends it via `Authorization: Bearer <key>` or `x-goog-api-key`.
  const url = new URL(request.url);
  const fromQuery = url.searchParams.get('key');
  if (fromQuery) return fromQuery;
  const fromHeader = request.headers.get('x-goog-api-key');
  if (fromHeader) return fromHeader;
  const auth = request.headers.get('authorization');
  if (auth?.toLowerCase().startsWith('bearer ')) return auth.slice(7);
  return null;
}

function buildTargetUrl(request: NextRequest): string {
  const url = new URL(request.url);
  const proxyPrefix = '/api/agent/gemini-proxy';
  const subPath = url.pathname.slice(proxyPrefix.length);
  // Strip our own ?key=... before forwarding (we re-add via header).
  const search = new URLSearchParams(url.search);
  search.delete('key');
  const qs = search.toString();
  return `${TARGET}${subPath}${qs ? `?${qs}` : ''}`;
}

async function forward(request: NextRequest, method: 'GET' | 'POST') {
  const apiKey = extractApiKey(request);
  if (!apiKey) {
    return new Response(JSON.stringify({ error: 'Missing Gemini API key' }), {
      status: 401,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  const targetUrl = buildTargetUrl(request);
  const headers: Record<string, string> = {
    'Content-Type': 'application/json',
    'x-goog-api-key': apiKey,
  };

  const init: RequestInit = { method, headers };
  if (method === 'POST') {
    // Pass the body through untouched. All in-app callers (the native ER
    // loop, callER/callERAgentic) set generationConfig.thinkingConfig
    // explicitly and manage thought signatures by round-tripping model
    // content verbatim — the old LangChain thinkingBudget=0 injection is gone
    // along with the LangChain gemini path.
    init.body = await request.text();
  }

  const upstream = await fetch(targetUrl, init);
  if (!upstream.body) {
    return new Response(JSON.stringify({ error: 'No response body from Gemini' }), {
      status: 502,
      headers: { 'Content-Type': 'application/json' },
    });
  }
  return new Response(upstream.body, {
    status: upstream.status,
    headers: {
      'Content-Type': upstream.headers.get('Content-Type') || 'application/json',
    },
  });
}

export async function POST(request: NextRequest) {
  return forward(request, 'POST');
}

export async function GET(request: NextRequest) {
  return forward(request, 'GET');
}
