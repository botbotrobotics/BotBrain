const path = require('path');

// Determine build edition from environment variable
/** @type {import('next').NextConfig} */
const nextConfig = {
  experimental: {
    optimizePackageImports: [
      'lucide-react',
      '@radix-ui/react-dropdown-menu',
      'framer-motion',
      'date-fns',
      'recharts',
      'lodash',
    ],
  },
  webpack: (config, { isServer }) => {
    // Mock window for server-side builds
    if (isServer) {
      config.resolve.fallback = {
        ...config.resolve.fallback,
        window: false,
      };

      // Replace window references in problematic modules
      config.module.rules.push({
        test: /node_modules[/\\](apexcharts|react-apexcharts)/,
        use: [
          {
            loader: 'string-replace-loader',
            options: {
              search: 'window',
              replace: 'globalThis',
              flags: 'g'
            }
          }
        ]
      });
    }

    config.resolve.alias = {
      ...config.resolve.alias,
      uuid: require.resolve('uuid'),
    };

    // Split heavy client-only vendor libs into their own chunks so routes
    // that don't use them (e.g. auth, dashboard landing) avoid paying the bundle cost.
    if (!isServer) {
      config.optimization = config.optimization || {};
      const existingSplit = config.optimization.splitChunks || {};
      const existingGroups = (existingSplit && existingSplit.cacheGroups) || {};
      config.optimization.splitChunks = {
        ...existingSplit,
        cacheGroups: {
          ...existingGroups,
          three: {
            name: 'vendor-three',
            test: /[\\/]node_modules[\\/](three|urdf-loader)[\\/]/,
            chunks: 'async',
            priority: 30,
            reuseExistingChunk: true,
          },
          rosLibs: {
            name: 'vendor-ros',
            test: /[\\/]node_modules[\\/](roslib|ros2d|ros3d|cbor)[\\/]/,
            // 'all' because roslib is imported synchronously in many hooks;
            // consolidating into one cacheable chunk still beats having it
            // mixed into framework/main.
            chunks: 'all',
            priority: 25,
            reuseExistingChunk: true,
          },
          langchain: {
            name: 'vendor-langchain',
            test: /[\\/]node_modules[\\/](@langchain|langchain)[\\/]/,
            chunks: 'async',
            priority: 25,
            reuseExistingChunk: true,
          },
          leaflet: {
            name: 'vendor-leaflet',
            test: /[\\/]node_modules[\\/](leaflet|react-leaflet)[\\/]/,
            chunks: 'async',
            priority: 25,
            reuseExistingChunk: true,
          },
          apex: {
            name: 'vendor-apex',
            test: /[\\/]node_modules[\\/](apexcharts|react-apexcharts)[\\/]/,
            chunks: 'async',
            priority: 25,
            reuseExistingChunk: true,
          },
        },
      };
    }

    return config;
  },
  eslint: {
    // Warning: This allows production builds to successfully complete even if
    // your project has ESLint errors.
    ignoreDuringBuilds: true,
  },

  // Routes that are not part of this edition. Kept so an old bookmark lands
  // on the dashboard rather than a 404.
  async redirects() {
    return [
        { source: '/admin', destination: '/dashboard', permanent: false },
        { source: '/admin/:path*', destination: '/dashboard', permanent: false },
        { source: '/help', destination: '/dashboard', permanent: false },
        { source: '/help/:path*', destination: '/dashboard', permanent: false },
        { source: '/weather', destination: '/dashboard', permanent: false },
        { source: '/weather/:path*', destination: '/dashboard', permanent: false },
        { source: '/soundboard', destination: '/dashboard', permanent: false },
        { source: '/soundboard/:path*', destination: '/dashboard', permanent: false },
        { source: '/multi-robot', destination: '/dashboard', permanent: false },
        { source: '/multi-robot/:path*', destination: '/dashboard', permanent: false },
        { source: '/flow', destination: '/dashboard', permanent: false },
        { source: '/flow/:path*', destination: '/dashboard', permanent: false },
        // Labs, and the two pages only ever reachable from its cards.
        { source: '/labs', destination: '/dashboard', permanent: false },
        { source: '/labs/:path*', destination: '/dashboard', permanent: false },
        { source: '/charts', destination: '/dashboard', permanent: false },
        { source: '/charts/:path*', destination: '/dashboard', permanent: false },
        { source: '/log', destination: '/dashboard', permanent: false },
        { source: '/log/:path*', destination: '/dashboard', permanent: false },
    ];
  },

  // Security headers
  async headers() {
    return [
      {
        source: '/:path*',
        headers: [
          { key: 'X-Frame-Options', value: 'DENY' },
          { key: 'X-Content-Type-Options', value: 'nosniff' },
          { key: 'Referrer-Policy', value: 'strict-origin-when-cross-origin' },
          { key: 'X-XSS-Protection', value: '1; mode=block' },
        ],
      },
    ];
  },
};

// Optional: run `npm run analyze` to generate a bundle treemap and confirm
// three / ros / langchain land in their own chunks.
let withBundleAnalyzer = (cfg) => cfg;
if (process.env.ANALYZE === 'true') {
  try {
    withBundleAnalyzer = require('@next/bundle-analyzer')({ enabled: true });
  } catch {
    console.warn('[next.config] ANALYZE=true but @next/bundle-analyzer is not installed. Run `npm install` first.');
  }
}

module.exports = withBundleAnalyzer(nextConfig);
