import { NextRequest } from 'next/server';

export async function POST(request: NextRequest) {
  const apiKey = request.headers.get('x-api-key');

  if (!apiKey) {
    return new Response(JSON.stringify({ error: 'Missing API key' }), {
      status: 401,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  // Extract the Anthropic API path from the URL
  const url = new URL(request.url);
  const proxyPrefix = '/api/agent/proxy';
  const anthropicPath = url.pathname.slice(proxyPrefix.length);
  const targetUrl = `https://api.anthropic.com${anthropicPath}`;

  const body = await request.text();

  // Forward relevant Anthropic headers from the SDK
  const headers: Record<string, string> = {
    'Content-Type': 'application/json',
    'x-api-key': apiKey,
    'anthropic-version': request.headers.get('anthropic-version') || '2023-06-01',
  };
  const beta = request.headers.get('anthropic-beta');
  if (beta) headers['anthropic-beta'] = beta;

  const response = await fetch(targetUrl, {
    method: 'POST',
    headers,
    body,
  });

  if (!response.body) {
    return new Response(JSON.stringify({ error: 'No response body' }), {
      status: 502,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  return new Response(response.body, {
    status: response.status,
    headers: {
      'Content-Type': response.headers.get('Content-Type') || 'application/json',
    },
  });
}
