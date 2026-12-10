import type { MetadataRoute } from 'next';

export default function manifest(): MetadataRoute.Manifest {
  return {
    name: 'BotBrain',
    short_name: 'BotBrain',
    description: 'BotBrain - Robotics Command and Control System',
    start_url: '/',
    display: 'standalone',
    background_color: '#0F0919',
    theme_color: '#821db7',
    icons: [
      { src: '/icon-192.png', sizes: '192x192', type: 'image/png', purpose: 'any' },
      { src: '/icon-512.png', sizes: '512x512', type: 'image/png', purpose: 'any' },
      { src: '/icon-512.png', sizes: '512x512', type: 'image/png', purpose: 'maskable' },
    ],
  };
}
