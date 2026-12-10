// Instant placeholder rendered by route loading.tsx files while a page's
// JS/data loads. Must stay dependency-free so it ships in the shared chunk.
export default function RouteSkeleton({ blocks = 3 }: { blocks?: number }) {
  return (
    <div className="w-full h-full p-4 animate-pulse" aria-busy="true">
      <div className="flex gap-3 h-full">
        {Array.from({ length: blocks }).map((_, i) => (
          <div
            key={i}
            className="flex-1 rounded-xl bg-gray-200/70 dark:bg-botbot-dark/60"
          />
        ))}
      </div>
    </div>
  );
}
