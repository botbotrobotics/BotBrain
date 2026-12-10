import { NextRequest } from 'next/server';

export async function POST(request: NextRequest) {
  const authHeader = request.headers.get('authorization');
  if (!authHeader) {
    return new Response(JSON.stringify({ error: 'Missing API key' }), {
      status: 401,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  const { text } = await request.json();
  if (!text || typeof text !== 'string') {
    return new Response(JSON.stringify({ error: 'Missing or invalid text field' }), {
      status: 400,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  const response = await fetch('https://api.openai.com/v1/embeddings', {
    method: 'POST',
    headers: {
      'Content-Type': 'application/json',
      Authorization: authHeader,
    },
    body: JSON.stringify({
      input: text,
      model: 'text-embedding-3-small',
    }),
  });

  if (!response.ok) {
    const detail = await response.text().catch(() => '');
    return new Response(
      JSON.stringify({ error: `OpenAI embedding failed (${response.status})`, detail }),
      { status: response.status, headers: { 'Content-Type': 'application/json' } }
    );
  }

  const data = await response.json();
  const embedding = data?.data?.[0]?.embedding;
  if (!embedding) {
    return new Response(JSON.stringify({ error: 'No embedding in response' }), {
      status: 502,
      headers: { 'Content-Type': 'application/json' },
    });
  }

  return new Response(JSON.stringify({ embedding }), {
    status: 200,
    headers: { 'Content-Type': 'application/json' },
  });
}
