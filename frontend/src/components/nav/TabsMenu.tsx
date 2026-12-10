'use client';

import React, { RefObject, useEffect, useLayoutEffect, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import Image from 'next/image';
import { motion, Transition } from 'framer-motion';
import { Check, ChevronRight, GripVertical, Menu, Pencil, Pin, PinOff, RotateCcw, Star } from 'lucide-react';
import {
  DropdownMenu,
  DropdownMenuContent,
  DropdownMenuItem,
  DropdownMenuTrigger,
} from '@/components/ui/dropdown-menu';
import useNavEntries, { NavEntry } from '@/hooks/useNavEntries';
import { useNavPreferences } from '@/contexts/NavPreferencesContext';
import { ExtrasAnchor } from '@/contexts/HeaderContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { cn } from '@/utils/cn';

// Where the side bar starts when the header can't be measured
const FALLBACK_HEADER_BOTTOM = 65;

// Pointer travel that turns a press on a row into a drag
const DRAG_THRESHOLD_PX = 4;

/** How menu rows and header tabs glide to their new place while editing */
export const TAB_LAYOUT_TRANSITION: Transition = { duration: 0.22, ease: [0.32, 0.72, 0, 1] };

/**
 * The ☰ button at the left of the header. It opens every tab as a list
 * (favourites first, in header order), and can be pinned open as a side bar.
 * Its Edit mode is where favourites are chosen and ordered, by dragging.
 * Desktop only: below xl the mobile control center takes over.
 */
export default function TabsMenu() {
  const { pinned, sidebarCollapsed, setSidebarCollapsed, setEditingTabs, draggingTab } = useNavPreferences();
  const { t } = useLanguage();
  const [open, setOpen] = useState(false);
  const buttonRef = useRef<HTMLButtonElement>(null);
  const [sidebarTop, setSidebarTop] = useState(FALLBACK_HEADER_BOTTOM);

  const sidebarVisible = pinned && !sidebarCollapsed;

  // Closing the menu (or hiding the side bar) ends editing
  useEffect(() => {
    if (!open && !sidebarVisible) setEditingTabs(false);
  }, [open, sidebarVisible, setEditingTabs]);

  // The side bar starts right under the header (and its separator line)
  useLayoutEffect(() => {
    if (!sidebarVisible) return;
    const measure = () => {
      const header = buttonRef.current?.closest('header');
      if (header) setSidebarTop(Math.round(header.getBoundingClientRect().bottom) + 1);
    };
    measure();
    window.addEventListener('resize', measure);
    return () => window.removeEventListener('resize', measure);
  }, [sidebarVisible]);

  const pressed = open || sidebarVisible;
  const buttonClasses = cn(
    'flex items-center justify-center w-9 h-9 rounded-lg transition-colors focus:outline-none focus-visible:ring-2 focus-visible:ring-purple-500',
    pressed
      ? 'bg-purple-100 text-purple-700 dark:bg-purple-700/40 dark:text-purple-200'
      : 'text-gray-700 dark:text-gray-200 hover:bg-gray-100 dark:hover:bg-botbot-dark/50'
  );

  if (pinned) {
    return (
      <>
        <button
          ref={buttonRef}
          type="button"
          onClick={() => setSidebarCollapsed(!sidebarCollapsed)}
          className={buttonClasses}
          aria-label={t('nav', 'toggleTabsBar')}
          aria-expanded={sidebarVisible}
          // The Extras panel opens under this button when opened from the menu
          data-extras-trigger="menu"
        >
          <Menu size={20} />
        </button>
        {sidebarVisible && (
          <aside
            style={{ top: sidebarTop }}
            className="fixed left-0 bottom-0 z-30 w-60 overflow-y-auto pb-2 bg-white dark:bg-botbot-darker border-r border-gray-200 dark:border-gray-800"
            aria-label={t('nav', 'tabs')}
          >
            <TabsMenuList mode="side" />
          </aside>
        )}
      </>
    );
  }

  return (
    <DropdownMenu open={open} onOpenChange={setOpen}>
      <DropdownMenuTrigger asChild>
        <button
          ref={buttonRef}
          type="button"
          className={buttonClasses}
          aria-label={t('nav', 'openTabsMenu')}
          data-extras-trigger="menu"
        >
          <Menu size={20} />
        </button>
      </DropdownMenuTrigger>
      <DropdownMenuContent
        align="start"
        sideOffset={8}
        // Escape while dragging cancels the drag only (handled by the drag)
        onEscapeKeyDown={(event) => {
          if (draggingTab) event.preventDefault();
        }}
        className="w-72 p-0 pb-1.5 max-h-[calc(100vh-90px)] overflow-y-auto bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-700 shadow-xl"
      >
        <TabsMenuList mode="dropdown" onDone={() => setOpen(false)} />
      </DropdownMenuContent>
    </DropdownMenu>
  );
}

interface TabsMenuListProps {
  /** dropdown: inside the ☰ menu; side: the pinned side bar */
  mode: 'dropdown' | 'side';
  /** Closes the dropdown */
  onDone?: () => void;
}

const headerButtonClasses =
  'flex items-center gap-1.5 text-xs px-2 py-1 rounded-md transition-colors focus:outline-none focus-visible:ring-2 focus-visible:ring-purple-500';

function TabsMenuList({ mode, onDone }: TabsMenuListProps) {
  const { entries, isActive, activate } = useNavEntries();
  const { favorites, isFavorite, pinned, setPinned, editingTabs, setEditingTabs } = useNavPreferences();
  const { t } = useLanguage();

  // Favourites the build and robot offer (e.g. Manipulation only on a G1),
  // in header order
  const favoriteEntries = favorites
    .map((key) => entries.find((entry) => entry.key === key))
    .filter((entry): entry is NavEntry => Boolean(entry));
  const otherEntries = entries.filter((entry) => !isFavorite(entry.key));
  const from: ExtrasAnchor = mode === 'side' ? 'side' : 'menu';

  if (editingTabs) {
    return <TabsEditList favoriteEntries={favoriteEntries} otherEntries={otherEntries} />;
  }

  const select = (entry: NavEntry) => {
    onDone?.();
    activate(entry, from);
  };

  const renderRow = (entry: NavEntry) => (
    <TabsMenuRow
      key={entry.key}
      entry={entry}
      mode={mode}
      active={isActive(entry)}
      onSelect={() => select(entry)}
    />
  );

  return (
    <>
      <div className="flex items-center justify-between pl-3 pr-2 pt-2.5 pb-1.5">
        <span className="text-xs text-gray-500 dark:text-gray-400 uppercase tracking-wide">
          {t('nav', 'tabs')}
        </span>
        <div className="flex items-center gap-0.5">
          <button
            type="button"
            onClick={() => setEditingTabs(true)}
            className={cn(
              headerButtonClasses,
              'text-gray-500 dark:text-gray-400 hover:text-purple-700 dark:hover:text-purple-300 hover:bg-gray-100 dark:hover:bg-white/10'
            )}
          >
            <Pencil size={14} />
            {t('nav', 'editTabs')}
          </button>
          <button
            type="button"
            onClick={() => {
              onDone?.();
              setPinned(!pinned);
            }}
            className={cn(
              headerButtonClasses,
              pinned
                ? 'text-purple-700 bg-purple-50 dark:text-purple-300 dark:bg-purple-900/30'
                : 'text-gray-500 dark:text-gray-400 hover:text-purple-700 dark:hover:text-purple-300 hover:bg-gray-100 dark:hover:bg-white/10'
            )}
          >
            {pinned ? <PinOff size={14} /> : <Pin size={14} />}
            {pinned ? t('nav', 'unpinMenu') : t('nav', 'pinMenu')}
          </button>
        </div>
      </div>

      <SectionLabel star>{t('nav', 'favorites')}</SectionLabel>
      {favoriteEntries.length > 0 ? (
        favoriteEntries.map(renderRow)
      ) : (
        <div className="mx-3 my-1 px-3 py-2.5 text-xs text-gray-400 dark:text-gray-500 border border-dashed border-gray-200 dark:border-gray-700 rounded-md">
          {t('nav', 'favoritesEmpty')}
        </div>
      )}

      <div className="my-1.5 mx-3 h-px bg-gray-200 dark:bg-gray-700" />

      <SectionLabel>{t('nav', 'allTabs')}</SectionLabel>
      {otherEntries.map(renderRow)}
    </>
  );
}

function SectionLabel({
  star = false,
  tone = 'gray',
  children,
}: {
  star?: boolean;
  tone?: 'gray' | 'purple' | 'rose';
  children: React.ReactNode;
}) {
  return (
    <div
      className={cn(
        'px-3 pt-1 pb-1 flex items-center gap-1 text-[11px] font-semibold uppercase tracking-wide transition-colors',
        tone === 'purple' && 'text-purple-600 dark:text-purple-300',
        tone === 'rose' && 'text-rose-500 dark:text-rose-400',
        tone === 'gray' && 'text-gray-400 dark:text-gray-500'
      )}
    >
      {star && <Star size={11} className="text-amber-400 fill-current" />}
      {children}
    </div>
  );
}

interface TabsMenuRowProps {
  entry: NavEntry;
  mode: 'dropdown' | 'side';
  active: boolean;
  onSelect: () => void;
}

function TabsMenuRow({ entry, mode, active, onSelect }: TabsMenuRowProps) {
  const rowClasses = cn(
    'group mx-1.5 flex items-center rounded-md text-sm transition-colors',
    active
      ? 'bg-purple-50 text-purple-700 font-medium dark:bg-purple-900/30 dark:text-purple-300'
      : 'text-gray-700 dark:text-gray-200 hover:bg-gray-50 dark:hover:bg-botbot-dark/60'
  );

  const label = (
    <>
      <span className="w-5 flex justify-center flex-shrink-0">
        <EntryIcon entry={entry} />
      </span>
      <span className="truncate">{entry.action.label}</span>
      {entry.kind === 'panel' && <ChevronRight size={15} className="ml-auto text-gray-400" />}
    </>
  );

  if (mode === 'dropdown') {
    return (
      <DropdownMenuItem
        onSelect={onSelect}
        className={cn(
          rowClasses,
          'p-0 cursor-pointer focus:bg-gray-50 dark:focus:bg-botbot-dark/60',
          active && 'focus:bg-purple-50 dark:focus:bg-purple-900/30 focus:text-purple-700 dark:focus:text-purple-300'
        )}
      >
        <span className="flex-1 min-w-0 flex items-center gap-2.5 px-2 py-1.5">{label}</span>
      </DropdownMenuItem>
    );
  }

  return (
    <div
      className={rowClasses}
      // The Extras panel opens beside the side bar when opened from it
      data-extras-trigger={entry.kind === 'panel' ? 'side' : undefined}
    >
      <button
        type="button"
        onClick={onSelect}
        aria-current={active && entry.kind === 'page' ? 'page' : undefined}
        className="flex-1 min-w-0 flex items-center gap-2.5 px-2 py-1.5 text-left focus:outline-none focus-visible:ring-2 focus-visible:ring-purple-500 rounded-md"
      >
        {label}
      </button>
    </div>
  );
}

/**
 * Edit mode: favourites and the other tabs as two lists of rows that can be
 * dragged within and between them. The header tabs follow live.
 */
function TabsEditList({
  favoriteEntries,
  otherEntries,
}: {
  favoriteEntries: NavEntry[];
  otherEntries: NavEntry[];
}) {
  const { favorites, setEditingTabs, resetFavorites } = useNavPreferences();
  const { t } = useLanguage();
  const favoritesZoneRef = useRef<HTMLDivElement>(null);
  const dividerRef = useRef<HTMLDivElement>(null);
  const { drag, startDrag } = useTabDrag(favoritesZoneRef, dividerRef);

  const draggedInFavorites = drag !== null && favorites.includes(drag.entry.key);
  // A favourite dragged out of the favourites, about to be removed
  const removing = drag !== null && drag.wasFavorite && !draggedInFavorites;

  const renderRow = (entry: NavEntry) => (
    <TabsEditRow
      key={entry.key}
      entry={entry}
      placeholder={drag?.entry.key === entry.key}
      onPointerDown={(event) => startDrag(event, entry)}
    />
  );

  return (
    <>
      <div className="flex items-center justify-between pl-3 pr-2 pt-2.5 pb-1">
        <span className="text-xs font-semibold text-purple-700 dark:text-purple-300 uppercase tracking-wide">
          {t('nav', 'editingTabs')}
        </span>
        <button
          type="button"
          onClick={() => setEditingTabs(false)}
          className={cn(headerButtonClasses, 'font-medium px-2.5 bg-purple-600 text-white hover:bg-purple-700')}
        >
          <Check size={14} />
          {t('nav', 'doneEditing')}
        </button>
      </div>
      <p className="px-3 pb-2 text-[11px] leading-snug text-gray-400 dark:text-gray-500">
        {t('nav', 'editTabsHint')}
      </p>

      <SectionLabel star tone={draggedInFavorites ? 'purple' : 'gray'}>
        {t('nav', 'favoritesTopBar')}
      </SectionLabel>
      <div
        ref={favoritesZoneRef}
        className={cn(
          'relative mx-1.5 p-1 space-y-1 min-h-[46px] rounded-lg border-2 border-dashed transition-colors',
          draggedInFavorites
            ? 'border-purple-400 bg-purple-50 dark:border-purple-400/70 dark:bg-purple-900/30'
            : 'border-purple-200 bg-purple-50/40 dark:border-purple-500/40 dark:bg-purple-900/10'
        )}
      >
        {favoriteEntries.length > 0 ? (
          favoriteEntries.map(renderRow)
        ) : (
          <div className="h-9 flex items-center justify-center text-xs text-purple-400 dark:text-purple-300/70">
            {t('nav', 'dragTabsHere')}
          </div>
        )}
      </div>

      <div ref={dividerRef} className="my-2 mx-3 h-px bg-gray-200 dark:bg-gray-700" />

      <SectionLabel tone={removing ? 'rose' : 'gray'}>
        {removing ? t('nav', 'dropToRemove') : t('nav', 'allTabs')}
      </SectionLabel>
      <div
        className={cn(
          'relative mx-1.5 p-1 space-y-1 rounded-lg border-2 border-dashed transition-colors',
          removing ? 'border-rose-300 bg-rose-50/60 dark:border-rose-400/50 dark:bg-rose-900/10' : 'border-transparent'
        )}
      >
        {otherEntries.map(renderRow)}
      </div>

      <div className="px-3 pt-2 pb-0.5">
        <button
          type="button"
          onClick={resetFavorites}
          className="flex items-center gap-1.5 text-[11px] text-gray-400 dark:text-gray-500 hover:text-purple-700 dark:hover:text-purple-300 rounded focus:outline-none focus-visible:ring-2 focus-visible:ring-purple-500"
        >
          <RotateCcw size={12} />
          {t('nav', 'resetTabs')}
        </button>
      </div>

      {drag && <TabDragGhost drag={drag} />}
    </>
  );
}

interface TabsEditRowProps {
  entry: NavEntry;
  /** The row being dragged: drawn as the gap where it would land */
  placeholder: boolean;
  onPointerDown: (event: React.PointerEvent<HTMLElement>) => void;
}

function TabsEditRow({ entry, placeholder, onPointerDown }: TabsEditRowProps) {
  return (
    <motion.div
      // Same id in both lists, so a row moving between them glides too
      layoutId={`tabs-menu-row-${entry.key}`}
      layout="position"
      transition={TAB_LAYOUT_TRANSITION}
      data-tab-row
      data-key={entry.key}
      onPointerDown={onPointerDown}
      className={cn(
        'group h-9 flex items-center gap-2 pl-1 pr-2 rounded-md text-sm select-none touch-none',
        placeholder
          ? 'border-2 border-dashed border-purple-300 bg-purple-100/70 dark:border-purple-500/60 dark:bg-purple-900/30'
          : cn(
              'cursor-grab text-gray-700 dark:text-gray-200 bg-white dark:bg-botbot-dark',
              'border border-gray-200/80 dark:border-gray-700 hover:border-purple-300 dark:hover:border-purple-500',
              'shadow-[0_1px_1px_rgb(0_0_0/0.03)]'
            )
      )}
    >
      {!placeholder && <TabsEditRowContent entry={entry} />}
    </motion.div>
  );
}

function TabsEditRowContent({ entry }: { entry: NavEntry }) {
  return (
    <>
      <GripVertical
        size={16}
        className="flex-shrink-0 text-gray-300 dark:text-gray-600 group-hover:text-purple-400"
      />
      <span className="w-5 flex justify-center flex-shrink-0">
        <EntryIcon entry={entry} />
      </span>
      <span className="truncate">{entry.action.label}</span>
    </>
  );
}

interface TabDrag {
  entry: NavEntry;
  /** Whether it was a favourite when the drag started */
  wasFavorite: boolean;
  /** Pointer position when the press became a drag */
  origin: { x: number; y: number };
  /** Pointer position inside the row, so the copy stays where it was grabbed */
  grab: { x: number; y: number };
  width: number;
}

const sameOrder = (a: string[], b: string[]) => a.length === b.length && a.every((key, i) => key === b[i]);

/**
 * Dragging rows in edit mode. The favourites change live as the pointer
 * moves, so the menu and the header tabs show where the row would land.
 * Releasing keeps that order; Escape, a cancelled pointer or leaving the
 * window puts the order back.
 *
 * Tracked on window, not with pointer capture: the row moves to the other
 * list mid-drag, which remounts it and would drop the capture. A move with no
 * button down means the release was missed (e.g. a trackpad gesture), and
 * ends the drag where it is.
 */
function useTabDrag(
  favoritesZoneRef: RefObject<HTMLDivElement | null>,
  dividerRef: RefObject<HTMLDivElement | null>
) {
  const { favorites, setFavorites, setDraggingTab } = useNavPreferences();
  const [drag, setDrag] = useState<TabDrag | null>(null);
  const favoritesRef = useRef(favorites);
  favoritesRef.current = favorites;
  const cleanupRef = useRef<(() => void) | null>(null);

  // Leaving edit mode mid-drag (menu closed) stops listening; the order stays
  useEffect(
    () => () => {
      cleanupRef.current?.();
      setDraggingTab(null);
    },
    [setDraggingTab]
  );

  /** The favourites with `key` moved to where the pointer is */
  const favoritesAt = (key: string, original: string[], y: number): string[] => {
    const without = original.filter((k) => k !== key);
    const zone = favoritesZoneRef.current;
    const divider = dividerRef.current;
    if (!zone || !divider) return favoritesRef.current;
    if (y >= divider.getBoundingClientRect().top) return without;

    // Layout positions (offsetTop), so rows mid-animation don't make it jitter
    const zoneTop = zone.getBoundingClientRect().top;
    const rows = Array.from(zone.querySelectorAll<HTMLElement>('[data-tab-row]')).filter(
      (row) => row.dataset.key !== key
    );
    const index = rows.findIndex((row) => y < zoneTop + row.offsetTop + row.offsetHeight / 2);
    // Rows only show the favourites this build and robot offer; insert next
    // to the visible one, keeping hidden ones (e.g. Manipulation) in place
    const before = index === -1 ? undefined : rows[index].dataset.key;
    const at = before ? without.indexOf(before) : without.length;
    return [...without.slice(0, at), key, ...without.slice(at)];
  };

  const startDrag = (event: React.PointerEvent<HTMLElement>, entry: NavEntry) => {
    if (event.button !== 0 || cleanupRef.current) return;
    // No text selection while dragging
    event.preventDefault();
    const pointerId = event.pointerId;
    const start = { x: event.clientX, y: event.clientY };
    const rect = event.currentTarget.getBoundingClientRect();
    const original = favoritesRef.current;
    let started = false;

    const finish = (keep: boolean) => {
      cleanup();
      if (!started) return;
      if (!keep) setFavorites(original);
      setDrag(null);
      setDraggingTab(null);
    };

    const onMove = (e: PointerEvent) => {
      if (e.pointerId !== pointerId) return;
      if (e.buttons === 0) {
        finish(true);
        return;
      }
      if (!started) {
        if (Math.hypot(e.clientX - start.x, e.clientY - start.y) < DRAG_THRESHOLD_PX) return;
        started = true;
        setDrag({
          entry,
          wasFavorite: original.includes(entry.key),
          origin: { x: e.clientX, y: e.clientY },
          grab: { x: start.x - rect.left, y: start.y - rect.top },
          width: rect.width,
        });
        setDraggingTab(entry.key);
      }
      const next = favoritesAt(entry.key, original, e.clientY);
      if (!sameOrder(next, favoritesRef.current)) setFavorites(next);
    };
    const onUp = (e: PointerEvent) => {
      if (e.pointerId === pointerId) finish(true);
    };
    const onCancel = (e: PointerEvent) => {
      if (e.pointerId === pointerId) finish(false);
    };
    // Captured on window, ahead of the menu's own Escape (which would close it)
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key !== 'Escape') return;
      if (started) e.stopPropagation();
      finish(false);
    };
    const onBlur = () => finish(false);

    const cleanup = () => {
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onUp);
      window.removeEventListener('pointercancel', onCancel);
      window.removeEventListener('keydown', onKeyDown, true);
      window.removeEventListener('blur', onBlur);
      cleanupRef.current = null;
    };

    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onUp);
    window.addEventListener('pointercancel', onCancel);
    window.addEventListener('keydown', onKeyDown, true);
    window.addEventListener('blur', onBlur);
    cleanupRef.current = cleanup;
  };

  return { drag, startDrag };
}

/** The dragged row, following the pointer above everything */
function TabDragGhost({ drag }: { drag: TabDrag }) {
  const ref = useRef<HTMLDivElement>(null);
  const { origin, grab } = drag;

  // Moved directly, not through state, so the menu doesn't re-render per move
  useEffect(() => {
    const follow = (e: PointerEvent) => {
      if (ref.current) {
        ref.current.style.transform = `translate(${e.clientX - grab.x}px, ${e.clientY - grab.y}px) rotate(1.5deg)`;
      }
    };
    window.addEventListener('pointermove', follow);
    const previousCursor = document.body.style.cursor;
    document.body.style.cursor = 'grabbing';
    return () => {
      window.removeEventListener('pointermove', follow);
      document.body.style.cursor = previousCursor;
    };
  }, [grab]);

  return createPortal(
    <div
      ref={ref}
      aria-hidden
      style={{
        width: drag.width,
        transform: `translate(${origin.x - grab.x}px, ${origin.y - grab.y}px) rotate(1.5deg)`,
      }}
      className={cn(
        'fixed left-0 top-0 z-[100] pointer-events-none h-9 flex items-center gap-2 pl-1 pr-2 rounded-md text-sm',
        'text-gray-800 dark:text-gray-100 bg-white dark:bg-botbot-dark shadow-xl ring-1 ring-purple-400/60'
      )}
    >
      <TabsEditRowContent entry={drag.entry} />
    </div>,
    document.body
  );
}

function EntryIcon({ entry }: { entry: NavEntry }) {
  if (entry.icon) {
    const Icon = entry.icon;
    return <Icon size={18} />;
  }
  // Legacy SVG (the Cockpit robot head), already pointing at the dark-mode
  // variant when needed
  const icon = entry.action.icon;
  if (typeof icon === 'string') {
    return (
      <Image src={`/icons/${icon}.svg`} alt="" width={18} height={18} style={{ width: 18, height: 18 }} />
    );
  }
  const Icon = icon;
  return <Icon size={18} />;
}
