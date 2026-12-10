import { NextRequest } from 'next/server';

export async function POST(request: NextRequest) {
  const authHeader = request.headers.get('authorization');

  if (!authHeader) {
    return new Response(JSON.stringify({ error: 'Missing API key' }), {
      status: 401,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  // Extract the OpenAI API path from the URL
  const url = new URL(request.url);
  const proxyPrefix = '/api/agent/openai-proxy';
  const openaiPath = url.pathname.slice(proxyPrefix.length);
  const targetUrl = `https://api.openai.com${openaiPath}`;

  const body = await request.text();

  const response = await fetch(targetUrl, {
    method: 'POST',
    headers: {
      'Content-Type': 'application/json',
      'Authorization': authHeader,
    },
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
