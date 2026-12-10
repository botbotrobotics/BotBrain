/**
 * Durable mission scratchpad for the agent. Lives in a plain ref-backed store
 * so tool handlers (which don't re-render) can read/write it and the agent
 * loop can snapshot it into the per-turn state block.
 *
 * Sections are arbitrary string keys ("plan", "progress", "notes"). The
 * rendered form is a short markdown-ish dump passed to the model each turn.
 */

export interface ScratchpadStore {
  read(): string;
  write(section: string, content: string): void;
  clear(): void;
  getSections(): Record<string, string>;
}

export function createScratchpadStore(): ScratchpadStore {
  const sections: Record<string, string> = {};

  return {
    read() {
      const keys = Object.keys(sections);
      if (keys.length === 0) return '';
      return keys
        .map((k) => `## ${k}\n${sections[k]}`)
        .join('\n\n');
    },
    write(section: string, content: string) {
      if (!section) return;
      if (!content || !content.trim()) {
        delete sections[section];
        return;
      }
      sections[section] = content.trim();
    },
    clear() {
      for (const k of Object.keys(sections)) delete sections[k];
    },
    getSections() {
      return { ...sections };
    },
  };
}
