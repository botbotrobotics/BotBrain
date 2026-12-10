import { NextRequest } from 'next/server';

const ENDPOINT =
  'https://generativelanguage.googleapis.com/v1beta/models/gemini-2.5-flash:generateContent';

interface WebSearchRequest {
  query: string;
}

interface Citation {
  uri: string;
  title?: string;
}

export async function POST(request: NextRequest) {
  const auth = request.headers.get('authorization') || '';
  const apiKey = auth.toLowerCase().startsWith('bearer ') ? auth.slice(7) : null;
  if (!apiKey) {
    return new Response(JSON.stringify({ error: 'Missing Gemini API key' }), {
      status: 401,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  let body: WebSearchRequest;
  try {
    body = (await request.json()) as WebSearchRequest;
  } catch {
    return new Response(JSON.stringify({ error: 'Invalid JSON body' }), {
      status: 400,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  if (!body.query || typeof body.query !== 'string') {
    return new Response(JSON.stringify({ error: 'Missing `query` string' }), {
      status: 400,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  const upstream = await fetch(ENDPOINT, {
    method: 'POST',
    headers: {
      'Content-Type': 'application/json',
      'x-goog-api-key': apiKey,
    },
    body: JSON.stringify({
      contents: [{ role: 'user', parts: [{ text: body.query }] }],
      tools: [{ google_search: {} }],
      generationConfig: { temperature: 0.2 },
    }),
  });

  if (!upstream.ok) {
    const detail = await upstream.text();
    return new Response(
      JSON.stringify({ error: 'Gemini search failed', status: upstream.status, detail }),
      { status: 502, headers: { 'Content-Type': 'application/json' } }
    );
  }

  const data: any = await upstream.json();
  const candidate = data?.candidates?.[0];
  const parts: any[] = candidate?.content?.parts || [];
  const answer = parts
    .map((p) => (typeof p?.text === 'string' ? p.text : ''))
    .filter(Boolean)
    .join('\n')
    .trim();

  const grounding = candidate?.groundingMetadata;
  const chunks: any[] = grounding?.groundingChunks || [];
  const citations: Citation[] = chunks
    .map((c) => c?.web)
    .filter((w) => w?.uri)
    .map((w) => ({ uri: w.uri as string, title: w.title as string | undefined }));

  return new Response(JSON.stringify({ answer, citations }), {
    status: 200,
    headers: { 'Content-Type': 'application/json' },
  });
}
