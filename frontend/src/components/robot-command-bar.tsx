'use client';

import { CSSProperties, PointerEvent as ReactPointerEvent, useEffect, useMemo, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import { usePathname } from 'next/navigation';
import { Bot, Pin, PinOff, Square } from 'lucide-react';
import RobotActionButton from '@/ui/robot-action-button';
import { ROBOT_ACTION_ICONS } from '@/ui/robot-action-icons';
import { useLanguage } from '@/contexts/LanguageContext';
import { useHeader } from '@/contexts/HeaderContext';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useRobotCustomModeContext } from '@/contexts/RobotCustomModesContext';
import { useRobotProfile } from '@/contexts/RobotProfileContext';
import useRobotStatus from '@/hooks/ros/useRobotStatus';
import useRobotActionsTransitions from '@/hooks/ros/useRobotActionsTransitions';
import useEmergencyMode from '@/hooks/useEmergencyMode';
import useNavCancelShortcut from '@/hooks/useNavCancelShortcut';
import useWindowWidth from '@/hooks/useWindowWidth';
import { RobotActionTypeName } from '@/types/RobotActionTypes';
import { RobotStatus } from '@/types/RobotStatus';
import { CommandBarDock } from '@/utils/config';
import { cn } from '@/utils/cn';

// From this width (Tailwind `xl`) the commands sit in a lane along the edge of
// the page the user docks them to (right, bottom or left), and the robot's
// mode shows when hovering the header's connection dot. Below it they float
// at the bottom center instead, except on the cockpit, which then renders
// MobileCockpit with its own actions grid.
const DESKTOP_BREAKPOINT = 1280;

// Room each lane takes from the page, through the variables
// COMMAND_RAIL_GUTTER_CLASS reads: the 48px bar plus 12px on each side. On the
// right the bar sits 16px from the window's edge instead, leaving room for the
// page's scrollbar, which PAGE_SCROLL_CLASS puts there. Most layouts already
// leave 24px free under the page, so the bottom lane takes 60px rather than
// 72px (on the cockpit, which doesn't, the page ends right at the bar).
const DOCK_LANES: Record<CommandBarDock, { variable: string; size: string }> = {
  right: { variable: '--command-rail-gutter', size: '76px' },
  bottom: { variable: '--command-rail-gutter-bottom', size: '60px' },
  left: { variable: '--command-rail-gutter-left', size: '72px' },
};

const DOCKS = Object.keys(DOCK_LANES) as CommandBarDock[];

const DOCK_LABEL_KEYS = { right: 'dockRight', bottom: 'dockBottom', left: 'dockLeft' } as const;

/**
 * Layouts add this to their page content, so it leaves free the lane the
 * command bar is docked in, and the tabs side bar on the left while that is
 * pinned (--nav-sidebar-gutter, set by NavPreferencesContext).
 */
export const COMMAND_RAIL_GUTTER_CLASS =
  'xl:pr-[var(--command-rail-gutter,0px)] xl:pl-[calc(var(--nav-sidebar-gutter,0px)_+_var(--command-rail-gutter-left,0px))] xl:pb-[var(--command-rail-gutter-bottom,0px)] transition-[padding] duration-300';

/**
 * Pages add this to the element that scrolls the whole page, so while the
 * command bar is docked right its scrollbar sits at the window's edge, outside
 * the bar, instead of between the page and the bar: the element reaches into
 * the lane and pads its content back out of it. Docked left or at the bottom,
 * the scrollbar already stays on the right, clear of the bar. The rules live
 * in globals.css, keyed on the `data-command-dock` attribute the bar sets on
 * <html>.
 *
 * The element's parents up to the layout's <main> must not clip it
 * horizontally (use `overflow-y-clip` rather than `overflow-hidden`). It
 * declares its own right padding in `--page-scroll-padding` and, when its
 * parents' padding keeps it off the lane, that distance in
 * `--page-scroll-inset`, e.g. `p-4 [--page-scroll-padding:1rem]
 * [--page-scroll-inset:0.5rem]` inside two `px-1` wrappers.
 */
export const PAGE_SCROLL_CLASS = 'page-scroll';

// Grace period before collapsing, so brushing past the edge doesn't snap it shut
const COLLAPSE_DELAY_MS = 250;

// Buttons pop in outward from the circle, this far apart
const STAGGER_MS = 30;

// Pointer travel that turns a press on the circle into a drag
const DRAG_THRESHOLD_PX = 6;

const translucent = (color: string, percent: number) =>
  `color-mix(in srgb, ${color} ${percent}%, transparent)`;

const PRIMARY = 'var(--theme-primary, #821db7)';
const PRIMARY_DARK = 'var(--theme-primary-dark, #2D1A45)';
const PRIMARY_LIGHT = 'var(--theme-primary-light, #a64fd6)';

const barStyle: CSSProperties = {
  background: `linear-gradient(120deg, ${translucent(PRIMARY_LIGHT, 60)}, ${translucent(PRIMARY, 70)} 45%, ${translucent(PRIMARY_DARK, 75)})`,
  boxShadow: `inset 0 0 0 1px rgb(255 255 255 / 0.18), inset 0 1px 0 rgb(255 255 255 / 0.2), 0 10px 30px -8px ${translucent(PRIMARY, 70)}`,
};

// Also used for the mode hint under the header's connection dot
const tooltipStyle: CSSProperties = {
  background: `linear-gradient(120deg, ${translucent(PRIMARY, 85)}, ${translucent(PRIMARY_DARK, 90)})`,
};

// Lanes drawn while dragging: the one the bar would drop into, and the others
const targetLaneStyle: CSSProperties = {
  border: `2px dashed ${translucent(PRIMARY, 85)}`,
  background: `repeating-linear-gradient(135deg, ${translucent(PRIMARY, 16)} 0 8px, ${translucent(PRIMARY, 5)} 8px 16px)`,
};
const otherLaneStyle: CSSProperties = {
  border: `2px dashed ${translucent(PRIMARY, 35)}`,
  background: translucent(PRIMARY, 4),
};

// Where each lane is drawn while dragging, inset 6px from the window's edges
const LANE_GEOMETRY: Record<CommandBarDock, CSSProperties> = {
  right: { top: 72, bottom: 6, right: 6, width: 60 },
  bottom: { left: 'calc(var(--nav-sidebar-gutter, 0px) + 6px)', right: 6, bottom: 6, height: 60 },
  left: { top: 72, bottom: 6, left: 'calc(var(--nav-sidebar-gutter, 0px) + 6px)', width: 60 },
};

// Apple-style ease-out: quick start, long soft landing
const EASE = 'ease-[cubic-bezier(0.32,0.72,0,1)]';

const actionBtnClasses = 'bg-white/10 hover:bg-white/25';

const emergencyOnBtnClasses =
  'bg-gradient-to-br from-red-500 to-rose-600 hover:from-red-400 hover:to-rose-500 shadow-[0_0_12px_rgb(239_68_68/0.55)]';

const emergencyOffBtnClasses =
  'bg-gradient-to-br from-emerald-500 to-green-600 hover:from-emerald-400 hover:to-green-500 shadow-[0_0_12px_rgb(16_185_129/0.5)]';

// Orange, not red, so it never reads as the emergency stop next to it
const navCancelBtnClasses =
  'bg-gradient-to-br from-amber-400 to-orange-500 hover:from-amber-300 hover:to-orange-400 shadow-[0_0_14px_rgb(249_115_22/0.6)]';

// Hidden but still scrollable, for screens where the actions overflow
const hiddenScrollbarClasses = '![scrollbar-width:none] [&::-webkit-scrollbar]:hidden';

const ACTIVE_STATUSES: RobotStatus[] = ['balanceStand', 'locomotion', 'pose', 'obstacleAvoidance'];

type CommandBar = ReturnType<typeof useCommandBar>;

/**
 * Robot command bar: the emergency stop plus the actions available in the
 * robot's current mode. Collapsed it shows a circle; hovering the circle (or
 * tapping, on touch) opens the actions on both sides of it, and clicking it
 * pins them open across pages.
 *
 * On desktop it is docked in a lane along the right (default), bottom or left
 * edge of the page, which pages leave free, and dragging the circle moves it
 * to another edge. On narrower screens it floats at the bottom center and
 * opens sideways.
 */
export default function RobotCommandBar() {
  const pathname = usePathname();
  const width = useWindowWidth();

  if (width === 0) return null;
  if (width >= DESKTOP_BREAKPOINT) return <DockedCommandBar />;
  if (pathname === '/cockpit') return null;
  return <FloatingCommandBar />;
}

/**
 * The robot's current mode for display: its name ("Disconnected" when no robot
 * is connected) and a status dot color.
 */
function useRobotMode(robotStatus: RobotStatus) {
  const { t } = useLanguage();
  const { connection } = useRobotConnection();
  const isOnline = connection.online;

  const label = isOnline ? t('robotModes', robotStatus) : t('robotControls', 'disconnected');
  const dotClass = !isOnline
    ? 'bg-gray-400'
    : robotStatus === 'emergency'
      ? 'bg-red-500 animate-pulse'
      : ACTIVE_STATUSES.includes(robotStatus)
        ? 'bg-emerald-400'
        : 'bg-amber-300';

  return { label, dotClass, isOnline };
}

/**
 * The robot's current mode, as a tooltip under the header's connection dot.
 * It shows while the dot's `group/dot` wrapper is hovered.
 */
export function RobotModeHint() {
  const { t } = useLanguage();
  const { robotStatus } = useRobotStatus();
  const mode = useRobotMode(robotStatus);
  return (
    <span
      role="tooltip"
      style={tooltipStyle}
      className={cn(
        'absolute -left-1 top-full mt-1.5 z-50 flex items-center gap-1.5 h-7 px-2.5 rounded-full',
        'text-xs font-medium text-white shadow-lg whitespace-nowrap pointer-events-none',
        'opacity-0 translate-y-1 group-hover/dot:opacity-100 group-hover/dot:translate-y-0',
        'transition-[opacity,transform] duration-200'
      )}
    >
      <span className={cn('w-2 h-2 flex-shrink-0 rounded-full ring-2 ring-white/30', mode.dotClass)} />
      {mode.label}
      {mode.isOnline && (
        <span className="text-white/60">· {t('robotHeader', 'connected').toLowerCase()}</span>
      )}
    </span>
  );
}

/**
 * State and handlers shared by all layouts. `axis` is the direction the
 * commands run in, which the shared tooltip slides along. `dragging` closes a
 * bar opened by hover while its circle is being dragged.
 */
function useCommandBar(axis: 'x' | 'y', dragging = false) {
  const { t } = useLanguage();
  const { commandBarPinned, setCommandBarPinned } = useHeader();
  const { light, statusBeforeEmergency, antiCollision } =
    useRobotCustomModeContext();
  const { robotStatus } = useRobotStatus();
  const mode = useRobotMode(robotStatus);
  const robotActions = useRobotActionsTransitions(robotStatus);
  const robotActionsBeforeEmergency = useRobotActionsTransitions(
    statusBeforeEmergency ?? robotStatus
  );
  const { isInEmergencyMode } = useEmergencyMode();
  const { currentProfile } = useRobotProfile();
  const [isHovered, setIsHovered] = useState(false);
  // `glide` is off for the first button hovered, so the tooltip appears in
  // place instead of sliding in from wherever it was last shown
  const [hint, setHint] = useState({ text: '', pos: 0, visible: false, glide: false });
  const barRef = useRef<HTMLDivElement>(null);
  const collapseTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  useEffect(() => {
    return () => {
      if (collapseTimerRef.current) clearTimeout(collapseTimerRef.current);
    };
  }, []);

  // The pointer is captured by the circle while dragging, so the bar never
  // sees it leave
  useEffect(() => {
    if (!dragging) return;
    setIsHovered(false);
    setHint((prev) => ({ ...prev, visible: false }));
  }, [dragging]);

  const getToggleActionButtons = (
    action: RobotActionTypeName
  ): RobotActionTypeName => {
    if (action.includes('light')) return light ? 'lightOff' : 'lightOn';
    else if (action.includes('Collision'))
      return antiCollision ? 'antiCollisionOff' : 'antiCollisionOn';
    return action;
  };

  // Filter out hidden actions based on robot profile
  const filteredActions = useMemo(() => {
    const actions = !isInEmergencyMode ? robotActions : robotActionsBeforeEmergency;
    if (!currentProfile?.hiddenActions || currentProfile.hiddenActions.length === 0) {
      return actions;
    }
    return actions.filter(action => !currentProfile.hiddenActions?.includes(action));
  }, [robotActions, robotActionsBeforeEmergency, isInEmergencyMode, currentProfile]);

  const isExpanded = isHovered || commandBarPinned;

  // Touch has no hover; a tap goes through the circle's pin toggle instead
  const cancelCollapse = (e: React.PointerEvent) => {
    if (e.pointerType === 'touch') return;
    if (collapseTimerRef.current) clearTimeout(collapseTimerRef.current);
  };

  const openOnHover = (e: React.PointerEvent) => {
    if (e.pointerType === 'touch') return;
    cancelCollapse(e);
    setIsHovered(true);
  };

  const collapseSoon = (e: React.PointerEvent) => {
    if (e.pointerType === 'touch') return;
    collapseTimerRef.current = setTimeout(() => setIsHovered(false), COLLAPSE_DELAY_MS);
  };

  // One tooltip for the whole bar, sliding between buttons. It lives outside
  // the scrolling parts so their overflow clipping can't cut it off.
  const handleHoverChange = (text: string | null, el: HTMLElement) => {
    const bar = barRef.current;
    if (!text || !bar || dragging) {
      setHint((prev) => ({ ...prev, visible: false }));
      return;
    }
    const btnRect = el.getBoundingClientRect();
    const barRect = bar.getBoundingClientRect();
    const pos =
      axis === 'x'
        ? btnRect.left + btnRect.width / 2 - barRect.left
        : btnRect.top + btnRect.height / 2 - barRect.top;
    setHint((prev) => ({ text, pos, visible: true, glide: prev.visible }));
  };

  const pinLabel = commandBarPinned
    ? t('robotControls', 'unpinCommandBar')
    : isExpanded
      ? t('robotControls', 'pinCommandBar')
      : t('robotControls', 'commandBar');

  return {
    barRef,
    hint,
    isExpanded,
    commandBarPinned,
    togglePinned: () => setCommandBarPinned(!commandBarPinned),
    pinLabel,
    isInEmergencyMode,
    filteredActions,
    getToggleActionButtons,
    modeLabel: mode.label,
    modeDotClass: mode.dotClass,
    cancelCollapse,
    openOnHover,
    collapseSoon,
    handleHoverChange,
  };
}

/** The side of the window nearest to a point */
function nearestDock(x: number, y: number): CommandBarDock {
  const distances: [CommandBarDock, number][] = [
    ['right', window.innerWidth - x],
    ['bottom', window.innerHeight - y],
    ['left', x],
  ];
  return distances.reduce((nearest, d) => (d[1] < nearest[1] ? d : nearest))[0];
}

type DockDrag = ReturnType<typeof useDockDrag>;

/**
 * Dragging the circle to another edge of the window. A press that moves past
 * DRAG_THRESHOLD_PX becomes a drag; `target` is then the edge nearest the
 * pointer, and releasing docks the bar there. A press that doesn't move stays
 * a click, which pins or unpins the bar.
 *
 * The release can fail to reach the circle (a trackpad gesture or an app
 * switch mid-drag). Without it the drag would hang, lanes up and the copy
 * following the pointer, until the next click on the circle ended it. So the
 * drag also ends, as a drop, when the circle loses the pointer capture or the
 * pointer moves with no button down.
 */
function useDockDrag(onDrop: (dock: CommandBarDock) => void) {
  const startRef = useRef<{ x: number; y: number } | null>(null);
  // Mirrors `target`, for the release that can arrive before a re-render
  const targetRef = useRef<CommandBarDock | null>(null);
  const swallowClickRef = useRef(false);
  // Only changes when the pointer crosses to another edge's side, so the bar
  // doesn't re-render on every move; DockDragOverlay follows the pointer
  const [drag, setDrag] = useState<{ target: CommandBarDock; origin: { x: number; y: number } } | null>(null);

  const end = (e: ReactPointerEvent<HTMLElement>, drop: boolean) => {
    if (!startRef.current) return;
    startRef.current = null;
    if (e.currentTarget.hasPointerCapture(e.pointerId)) {
      e.currentTarget.releasePointerCapture(e.pointerId);
    }
    const target = targetRef.current;
    targetRef.current = null;
    if (!target) return;
    setDrag(null);
    if (!drop) return;
    // The release also fires a click on the circle, which must not toggle the
    // pin. Cleared right after, in case the circle remounted on another edge
    // and the click never comes.
    swallowClickRef.current = true;
    setTimeout(() => {
      swallowClickRef.current = false;
    }, 0);
    onDrop(target);
  };

  return {
    target: drag?.target ?? null,
    /** Where the drag started, for DockDragOverlay's first frame */
    origin: drag?.origin ?? null,
    /** Spread on the circle, which is the drag handle */
    handleProps: {
      onPointerDown: (e: ReactPointerEvent<HTMLElement>) => {
        if (e.button !== 0) return;
        startRef.current = { x: e.clientX, y: e.clientY };
        e.currentTarget.setPointerCapture(e.pointerId);
      },
      onPointerMove: (e: ReactPointerEvent<HTMLElement>) => {
        const start = startRef.current;
        if (!start) return;
        if (e.buttons === 0) {
          end(e, true);
          return;
        }
        const moved = Math.hypot(e.clientX - start.x, e.clientY - start.y);
        if (!targetRef.current && moved < DRAG_THRESHOLD_PX) return;
        const target = nearestDock(e.clientX, e.clientY);
        if (target === targetRef.current) return;
        targetRef.current = target;
        setDrag((prev) => ({ target, origin: prev?.origin ?? { x: e.clientX, y: e.clientY } }));
      },
      onPointerUp: (e: ReactPointerEvent<HTMLElement>) => end(e, true),
      onPointerCancel: (e: ReactPointerEvent<HTMLElement>) => end(e, false),
      // Also fires after every normal release, when the drag has already ended
      onLostPointerCapture: (e: ReactPointerEvent<HTMLElement>) => end(e, true),
    },
    /** True for the click that ends a drag, which shouldn't toggle the pin */
    consumeClick: () => {
      const swallow = swallowClickRef.current;
      swallowClickRef.current = false;
      return swallow;
    },
  };
}

/**
 * Sets the lane variables so pages leave room on `dock`'s side only, and
 * marks the side on <html> for PAGE_SCROLL_CLASS
 */
function useDockLane(dock: CommandBarDock) {
  useEffect(() => {
    const root = document.documentElement;
    for (const side of DOCKS) {
      root.style.setProperty(DOCK_LANES[side].variable, side === dock ? DOCK_LANES[side].size : '0px');
    }
    root.dataset.commandDock = dock;
  }, [dock]);

  useEffect(() => {
    return () => {
      const root = document.documentElement;
      for (const side of DOCKS) {
        root.style.removeProperty(DOCK_LANES[side].variable);
      }
      delete root.dataset.commandDock;
    };
  }, []);
}

function CircleIcon({ dotClass }: { dotClass: string }) {
  return (
    <span className="relative w-10 h-10 flex-shrink-0 flex items-center justify-center">
      <Bot className="w-5 h-5" />
      <span
        className={cn(
          'absolute top-1.5 right-1.5 w-2 h-2 rounded-full ring-2 ring-white/30',
          dotClass
        )}
      />
    </span>
  );
}

const circleBtnClasses = (bar: CommandBar) =>
  cn(
    'rounded-full flex items-center text-white',
    'transition-[background-color,box-shadow] duration-300',
    'focus:outline-none focus-visible:ring-2 focus-visible:ring-white/70',
    bar.isInEmergencyMode
      ? 'bg-gradient-to-br from-red-500/90 to-rose-600/90'
      : 'hover:bg-white/25 shadow-[inset_0_0_0_1px_rgb(255_255_255/0.2)]',
    !bar.isInEmergencyMode && (bar.commandBarPinned ? 'bg-white/25' : 'bg-white/15')
  );

/**
 * Pin badge, so it's clear the circle pins the bar open: a tilted, hollow
 * purple pin on white when loose; colors flip and the pin stands up, filled,
 * when pinned.
 */
function PinBadge({ pinned }: { pinned: boolean }) {
  return (
    <span
      aria-hidden
      style={pinned ? { backgroundColor: PRIMARY } : { color: PRIMARY }}
      className={cn(
        'absolute bottom-0 right-0 w-4 h-4 rounded-full shadow flex items-center justify-center',
        'transition-colors duration-300',
        pinned ? 'text-white ring-[1.5px] ring-white' : 'bg-white'
      )}
    >
      <Pin
        className={cn('w-2.5 h-2.5 transition-transform duration-300', !pinned && 'rotate-45')}
        strokeWidth={2.5}
        fill={pinned ? 'currentColor' : 'none'}
      />
    </span>
  );
}

/**
 * The circle of a docked bar: hovering it opens the actions, clicking pins
 * them open, and dragging it moves the bar to another edge.
 */
function DockHandle({ bar, drag }: { bar: CommandBar; drag: DockDrag }) {
  const { t } = useLanguage();
  const dragLabel = t('robotControls', 'dragCommandBar');
  return (
    <button
      type="button"
      {...drag.handleProps}
      onClick={() => {
        if (!drag.consumeClick()) bar.togglePinned();
      }}
      onPointerEnter={bar.openOnHover}
      aria-expanded={bar.isExpanded}
      aria-label={`${bar.pinLabel} · ${dragLabel} · ${bar.modeLabel}`}
      title={`${bar.pinLabel} · ${dragLabel}`}
      className={cn('relative touch-none cursor-grab active:cursor-grabbing', circleBtnClasses(bar))}
    >
      <CircleIcon dotClass={bar.modeDotClass} />
      <PinBadge pinned={bar.commandBarPinned} />
    </button>
  );
}

type TooltipPlacement = 'above' | 'left' | 'right';

const TOOLTIP_PLACEMENT_CLASSES: Record<TooltipPlacement, string> = {
  above: 'left-0 bottom-full mb-2',
  left: 'top-0 right-full mr-2',
  right: 'top-0 left-full ml-2',
};

/** Command name tooltip, sliding along the bar beside the hovered button */
function CommandTooltip({ bar, placement }: { bar: CommandBar; placement: TooltipPlacement }) {
  const { hint } = bar;
  return (
    <div
      aria-hidden
      style={{
        ...tooltipStyle,
        transform:
          placement === 'above'
            ? `translateX(calc(${hint.pos}px - 50%))`
            : `translateY(calc(${hint.pos}px - 50%))`,
      }}
      className={cn(
        'absolute px-2.5 py-1 rounded-full whitespace-nowrap pointer-events-none',
        TOOLTIP_PLACEMENT_CLASSES[placement],
        'text-[11px] font-medium text-white shadow-lg',
        hint.glide ? 'transition-[opacity,transform]' : 'transition-opacity',
        `duration-200 ${EASE}`,
        hint.visible ? 'opacity-100' : 'opacity-0'
      )}
    >
      {hint.text}
    </div>
  );
}

function EmergencyButton({ bar }: { bar: CommandBar }) {
  return (
    <RobotActionButton
      iconOnly
      className={bar.isInEmergencyMode ? emergencyOffBtnClasses : emergencyOnBtnClasses}
      action={bar.isInEmergencyMode ? 'emergencyOff' : 'emergencyOn'}
      onHoverChange={bar.handleHoverChange}
    />
  );
}

/**
 * Cancels the movement the robot is running while the screen that sent it is
 * closed. Always showing next to the circle, and pulsing while the robot moves.
 */
function NavCancelButton({ bar }: { bar: CommandBar }) {
  const navCancel = useNavCancelShortcut();
  if (!navCancel.visible) return null;

  return (
    <button
      type="button"
      onClick={navCancel.onCancel}
      disabled={!navCancel.canControl}
      aria-label={navCancel.label}
      onPointerEnter={(e) => bar.handleHoverChange(navCancel.label, e.currentTarget)}
      onPointerLeave={(e) => bar.handleHoverChange(null, e.currentTarget)}
      className={cn(
        'relative w-9 h-9 flex-shrink-0 rounded-full flex items-center justify-center text-white',
        'disabled:opacity-50 disabled:cursor-not-allowed',
        navCancelBtnClasses
      )}
    >
      <span aria-hidden className="absolute inset-0 rounded-full border-2 border-orange-400/70 animate-ring-pulse" />
      <Square className="relative w-4 h-4" fill="currentColor" />
    </button>
  );
}

function ActionButton({ bar, action }: { bar: CommandBar; action: RobotActionTypeName }) {
  return (
    <RobotActionButton
      iconOnly
      className={actionBtnClasses}
      action={bar.getToggleActionButtons(action)}
      onHoverChange={bar.handleHoverChange}
    />
  );
}

/**
 * Renders the items of a bar that opens sideways, popping in from the circle.
 * `distance` counts outward from the circle, for the stagger.
 */
const horizontalPopIn =
  (isExpanded: boolean) =>
  (key: string, distance: number, side: 'left' | 'right', child: React.ReactNode) => (
    <span
      key={key}
      className={cn(
        'block transition-[opacity,transform]',
        isExpanded
          ? `opacity-100 scale-100 translate-x-0 duration-500 ${EASE}`
          : cn('opacity-0 scale-50 duration-150 ease-in', side === 'left' ? 'translate-x-3' : '-translate-x-3')
      )}
      style={{ transitionDelay: isExpanded ? `${60 + distance * STAGGER_MS}ms` : '0ms' }}
    >
      {child}
    </span>
  );

/**
 * Desktop: the commands docked in a lane along the right (default), bottom or
 * left edge of the page. Pages leave that lane free, so the bar never covers
 * them. Dragging the circle moves the bar to another edge.
 */
function DockedCommandBar() {
  const { commandBarDock, setCommandBarDock } = useHeader();
  const drag = useDockDrag(setCommandBarDock);

  // While dragging, pages already make room on the side being aimed at
  useDockLane(drag.target ?? commandBarDock);

  return (
    <>
      {commandBarDock === 'bottom' ? (
        <BottomCommandBar drag={drag} />
      ) : (
        <SideCommandBar side={commandBarDock} drag={drag} />
      )}
      {drag.target && drag.origin && <DockDragOverlay target={drag.target} origin={drag.origin} />}
    </>
  );
}

/**
 * While the circle is dragged: the three lanes the bar can dock to, the one it
 * would drop into highlighted, and a small copy of the bar under the pointer.
 */
function DockDragOverlay({ target, origin }: { target: CommandBarDock; origin: { x: number; y: number } }) {
  const { t } = useLanguage();
  const [point, setPoint] = useState(origin);

  // The circle holds the pointer capture; its moves still bubble up to window.
  // The grabbing cursor goes on the body, since the pointer leaves the circle.
  useEffect(() => {
    const follow = (e: PointerEvent) => setPoint({ x: e.clientX, y: e.clientY });
    window.addEventListener('pointermove', follow);
    const previousCursor = document.body.style.cursor;
    document.body.style.cursor = 'grabbing';
    return () => {
      window.removeEventListener('pointermove', follow);
      document.body.style.cursor = previousCursor;
    };
  }, []);

  const dropLabel = `${t('robotControls', 'dockDropHere')} · ${t('robotControls', DOCK_LABEL_KEYS[target])}`;
  const EmergencyIcon = ROBOT_ACTION_ICONS.emergencyOn;

  return createPortal(
    <div className="fixed inset-0 z-50 pointer-events-none">
      {DOCKS.map((side) => (
        <div
          key={side}
          style={{ ...LANE_GEOMETRY[side], ...(side === target ? targetLaneStyle : otherLaneStyle) }}
          className="absolute rounded-2xl flex items-center justify-center"
        >
          {side === target && (
            <span
              style={{ color: PRIMARY }}
              className={cn(
                'text-[11px] font-semibold uppercase tracking-wider whitespace-nowrap',
                side !== 'bottom' && '[writing-mode:vertical-rl]',
                side === 'left' && 'rotate-180'
              )}
            >
              {dropLabel}
            </span>
          )}
        </div>
      ))}

      {/* The copy's bar is centered on the pointer, its label under it */}
      <div
        className="absolute flex flex-col items-center gap-2"
        style={{ left: point.x, top: point.y, transform: 'translate(-50%, -24px)' }}
      >
        <div style={barStyle} className="flex items-center gap-1 p-1 rounded-full shadow-2xl backdrop-blur-md">
          <span className={cn('w-9 h-9 rounded-full flex items-center justify-center text-white', emergencyOnBtnClasses)}>
            <EmergencyIcon className="w-[18px] h-[18px]" strokeWidth={2.25} />
          </span>
          <span className="w-10 h-10 rounded-full flex items-center justify-center text-white bg-white/25">
            <Bot className="w-5 h-5" />
          </span>
        </div>
        <span
          style={tooltipStyle}
          className="px-2.5 py-1 rounded-full text-[11px] font-semibold text-white shadow-lg whitespace-nowrap"
        >
          {dropLabel}
        </span>
      </div>
    </div>,
    document.body
  );
}

/**
 * Docked right or left: a column in the middle of that edge. Collapsed it
 * shows the emergency stop over the circle; the actions open above and below
 * them.
 */
function SideCommandBar({ side, drag }: { side: 'right' | 'left'; drag: DockDrag }) {
  const dragging = drag.target !== null;
  const bar = useCommandBar('y', dragging);
  const { isExpanded, filteredActions } = bar;

  // Both halves get the same height (padded with an empty slot when the count
  // is odd), so the emergency stop and circle stay still while the column opens
  const topCount = Math.ceil(filteredActions.length / 2);
  const topActions = filteredActions.slice(0, topCount);
  const bottomActions = filteredActions.slice(topCount);
  const needsSpacer = bottomActions.length < topActions.length;

  // `distance` counts outward from the circle, for the pop-in stagger
  const renderItem = (key: string, distance: number, half: 'top' | 'bottom', child: React.ReactNode) => (
    <span
      key={key}
      className={cn(
        'block transition-[opacity,transform]',
        isExpanded
          ? `opacity-100 scale-100 translate-y-0 duration-500 ${EASE}`
          : cn('opacity-0 scale-50 duration-150 ease-in', half === 'top' ? 'translate-y-3' : '-translate-y-3')
      )}
      style={{ transitionDelay: isExpanded ? `${60 + distance * STAGGER_MS}ms` : '0ms' }}
    >
      {child}
    </span>
  );

  const divider = <span className="block h-px w-6 my-0.5 bg-white/25" />;
  const halfClasses = cn('w-full min-h-0 overflow-y-auto overflow-x-hidden', hiddenScrollbarClasses);

  return (
    <div
      className={cn(
        'fixed top-20 bottom-4 z-40 flex items-center pointer-events-none transition-[bottom,opacity] duration-300',
        side === 'right' && 'right-4',
        // Faded where it was while it is being dragged somewhere else
        dragging && 'opacity-[0.35]'
      )}
      style={{
        // Right of the tabs side bar when that is pinned
        ...(side === 'left' ? { left: 'calc(var(--nav-sidebar-gutter, 0px) + 12px)' } : {}),
      }}
    >
      <div
        ref={bar.barRef}
        // Only the circle opens the column, so pointing at the emergency stop
        // doesn't; once open, anywhere on it keeps it open
        onPointerEnter={bar.cancelCollapse}
        onPointerLeave={bar.collapseSoon}
        style={barStyle}
        className={cn(
          'relative pointer-events-auto grid justify-items-center max-h-full p-1 rounded-full backdrop-blur-md',
          'transition-[grid-template-rows]',
          isExpanded
            ? `grid-rows-[1fr_auto_1fr] duration-500 ${EASE}`
            : 'grid-rows-[0fr_auto_0fr] duration-300 ease-in-out'
        )}
      >
        {/* Toward the page: left of the column on the right edge, right of
            it on the left edge */}
        <CommandTooltip bar={bar} placement={side === 'right' ? 'left' : 'right'} />

        {/* Reversed so that, when it has to scroll, it starts next to the
            circle rather than at the far end */}
        <div className={cn(halfClasses, 'flex flex-col-reverse')} inert={!isExpanded}>
          <div className="flex flex-col items-center gap-1 pt-0.5 pb-1">
            {topActions.map((action, index) =>
              renderItem(`top-${index}`, topActions.length - index, 'top', <ActionButton bar={bar} action={action} />)
            )}
            {renderItem('top-divider', 0, 'top', divider)}
          </div>
        </div>

        <div className="flex flex-col items-center gap-1">
          <EmergencyButton bar={bar} />
          <DockHandle bar={bar} drag={drag} />
          <NavCancelButton bar={bar} />
        </div>

        <div className={halfClasses} inert={!isExpanded}>
          <div className="flex flex-col items-center gap-1 pt-1 pb-0.5">
            {renderItem('bottom-divider', 0, 'bottom', divider)}
            {bottomActions.map((action, index) =>
              renderItem(`bottom-${index}`, index + 1, 'bottom', <ActionButton bar={bar} action={action} />)
            )}
            {needsSpacer && <span aria-hidden className="block w-9 h-9" />}
          </div>
        </div>
      </div>
    </div>
  );
}

/**
 * Docked at the bottom: centered in the bottom lane, with the actions opening
 * on both sides of the emergency stop and the circle.
 */
function BottomCommandBar({ drag }: { drag: DockDrag }) {
  const dragging = drag.target !== null;
  const bar = useCommandBar('x', dragging);
  const { isExpanded, filteredActions } = bar;

  const leftCount = Math.floor(filteredActions.length / 2);
  const leftActions = filteredActions.slice(0, leftCount);
  const rightActions = filteredActions.slice(leftCount);

  const renderItem = horizontalPopIn(isExpanded);
  const divider = <span className="block w-px h-6 mx-0.5 bg-white/25" />;
  const sideScrollClasses = cn('min-w-0 overflow-x-auto overflow-y-hidden', hiddenScrollbarClasses);

  return (
    <div
      className={cn(
        'fixed right-0 bottom-3 z-40 flex justify-center px-2 pointer-events-none transition-[bottom,opacity] duration-300',
        dragging && 'opacity-[0.35]'
      )}
      style={{
        // Centered in the page, right of the tabs side bar when that is pinned
        left: 'var(--nav-sidebar-gutter, 0px)',
      }}
    >
      <div
        ref={bar.barRef}
        // Only the circle opens the bar, as on the side edges
        onPointerEnter={bar.cancelCollapse}
        onPointerLeave={bar.collapseSoon}
        style={barStyle}
        className={cn(
          'relative pointer-events-auto grid items-center max-w-full p-1 rounded-full backdrop-blur-md',
          'transition-[grid-template-columns]',
          isExpanded
            ? `grid-cols-[1fr_auto_1fr] duration-500 ${EASE}`
            : 'grid-cols-[0fr_auto_0fr] duration-300 ease-in-out'
        )}
      >
        <CommandTooltip bar={bar} placement="above" />

        <div className={sideScrollClasses} inert={!isExpanded}>
          <div className="flex items-center gap-1 w-max ml-auto py-0.5 pl-1 pr-1.5">
            {leftActions.map((action, index) =>
              renderItem(`left-${index}`, leftActions.length - index, 'left', <ActionButton bar={bar} action={action} />)
            )}
            {renderItem('left-divider', 0, 'left', divider)}
          </div>
        </div>

        <div className="flex items-center gap-1">
          <EmergencyButton bar={bar} />
          <DockHandle bar={bar} drag={drag} />
          <NavCancelButton bar={bar} />
        </div>

        <div className={sideScrollClasses} inert={!isExpanded}>
          <div className="flex items-center gap-1 w-max py-0.5 pl-1.5 pr-1">
            {renderItem('right-divider', 0, 'right', divider)}
            {rightActions.map((action, index) =>
              renderItem(`right-${index}`, index + 1, 'right', <ActionButton bar={bar} action={action} />)
            )}
          </div>
        </div>
      </div>
    </div>
  );
}

/**
 * Narrow screens: a circle floating at the bottom center that opens sideways.
 */
function FloatingCommandBar() {
  const bar = useCommandBar('x');
  const { isExpanded, commandBarPinned, filteredActions } = bar;

  // Actions are split around the circle so it stays under the cursor while the
  // bar opens - otherwise a click meant for the circle could land on an action.
  // The emergency stop counts toward the left half.
  const leftCount = Math.ceil((filteredActions.length + 1) / 2) - 1;
  const leftActions = filteredActions.slice(0, leftCount);
  const rightActions = filteredActions.slice(leftCount);

  const sideScrollClasses = cn('min-w-0 overflow-x-auto overflow-y-hidden', hiddenScrollbarClasses);

  const renderItem = horizontalPopIn(isExpanded);

  const renderAction = (action: RobotActionTypeName, index: number, distance: number, side: 'left' | 'right') =>
    renderItem(`${side}-${index}`, distance, side, <ActionButton bar={bar} action={action} />);

  return (
    <div className="fixed inset-x-0 bottom-4 z-40 flex justify-center px-2 pointer-events-none">
      <div
        ref={bar.barRef}
        onPointerEnter={bar.openOnHover}
        onPointerLeave={bar.collapseSoon}
        style={barStyle}
        className={cn(
          'relative pointer-events-auto grid items-center max-w-full p-1 rounded-full backdrop-blur-md',
          'transition-[grid-template-columns]',
          isExpanded
            ? `grid-cols-[1fr_auto_1fr] duration-500 ${EASE}`
            : 'grid-cols-[0fr_auto_0fr] duration-300 ease-in-out'
        )}
      >
        <CommandTooltip bar={bar} placement="above" />

        <div className={sideScrollClasses} inert={!isExpanded}>
          <div className="flex items-center gap-1 w-max ml-auto py-0.5 pl-1 pr-1.5">
            {renderItem('emergency', leftActions.length + 1, 'left', <EmergencyButton bar={bar} />)}
            {renderItem(
              'divider',
              leftActions.length,
              'left',
              <span className="block w-px h-6 mx-0.5 bg-white/25" />
            )}
            {leftActions.map((action, index) =>
              renderAction(action, index, leftActions.length - 1 - index, 'left')
            )}
          </div>
        </div>

        <div className="flex items-center gap-1">
          <button
            type="button"
            onClick={bar.togglePinned}
            aria-expanded={isExpanded}
            aria-label={`${bar.pinLabel} · ${bar.modeLabel}`}
            title={bar.pinLabel}
            className={cn('h-10', circleBtnClasses(bar))}
          >
            <CircleIcon dotClass={bar.modeDotClass} />

            {/* Current mode, revealed as the bar opens */}
            <span
              className={cn(
                'grid transition-[grid-template-columns]',
                isExpanded
                  ? `grid-cols-[1fr] duration-500 ${EASE}`
                  : 'grid-cols-[0fr] duration-300 ease-in-out'
              )}
            >
              <span className="min-w-0 overflow-hidden">
                <span className="flex items-center gap-1.5 pr-3 whitespace-nowrap text-xs font-medium">
                  {bar.modeLabel}
                  {commandBarPinned ? (
                    <PinOff className="w-3.5 h-3.5 opacity-70" />
                  ) : (
                    <Pin className="w-3.5 h-3.5 opacity-70" />
                  )}
                </span>
              </span>
            </span>
          </button>
          {/* Next to the circle so it shows while the bar is closed */}
          <NavCancelButton bar={bar} />
        </div>

        <div className={sideScrollClasses} inert={!isExpanded}>
          <div className="flex items-center gap-1 w-max py-0.5 pl-1.5 pr-1">
            {rightActions.map((action, index) => renderAction(action, index, index, 'right'))}
          </div>
        </div>
      </div>
    </div>
  );
}
