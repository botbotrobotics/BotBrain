import { z } from 'zod';
import type { AgentToolDefinition } from '../types';

const schema = z.object({
  code: z
    .string()
    .describe(
      'Async JavaScript function body. Has access to `env`. Must `return` a string.'
    ),
  description: z
    .string()
    .describe('One-line summary of what the script will do (shown in the UI).'),
});

export const runScript: AgentToolDefinition<typeof schema> = {
  name: 'run_script',
  category: 'planning',
  description:
    'Execute a short async JavaScript snippet to orchestrate timed, repeated, CONCURRENT, or conditional robot actions. ALWAYS use this (not separate tool calls) when the user wants things to happen AT THE SAME TIME — e.g. "go to X WHILE flashing lights AND announcing every 2s". The code receives an `env` object with helpers and must `return` a string.\n\n' +
    'SEQUENTIAL helpers — signatures (all async unless marked `sync`):\n' +
    '  await sleep(ms): void\n' +
    '  log(msg): void                                          // sync, fire-and-forget\n' +
    '  await moveRelative(distance, "forward"|"backward"|"left"|"right"): void\n' +
    '  await turn(degrees): void\n' +
    '  await goToPlace(name): void\n' +
    '  await runWaypointRoute(name): void\n' +
    '  getPose(): {x,y,theta} | null                           // sync\n' +
    '  await takePhoto(): {caption: string, ...}\n' +
    '  await askVision(q): string\n' +
    '  await detect(desc): {...}\n' +
    '  await setLight(on): void\n' +
    '  await gesture("wave"|"dance"|"stretch"): void\n' +
    '  await sit() / stand() / dampen(): void\n' +
    '  checkAborted(): void                                    // sync, call at top of each loop iteration\n\n' +
    'CONCURRENT helpers (the ONLY correct way to do simultaneous things):\n' +
    '  • env.during(mainTask, { flash?: periodMs }) — PREFERRED.\n' +
    '     Runs mainTask in foreground while the bg effects run. Auto-cleanup on finish/error.\n' +
    '  • env.flashLights(periodMs) — returns { stop(), done }. Strobes LED until stopped.\n' +
    '  • env.bg(fn) — fire-and-forget bg task, returns { stop(), done }.\n' +
    '  • env.parallel([() => a(), () => b()]) / env.race([...]) — run thunks together.\n\n' +
    'CRITICAL: sequential for-loops do NOT run concurrently with navigation. If the user says "flash WHILE moving" you MUST use env.during or env.bg — never a `for` loop before or after goToPlace.\n\n' +
    'No `fetch`, `window`, `document`, or `process`. Hard cap: 5 minutes wall-clock.',
  schema,
  handler: async (context, { code, description }) => {
    if (!context.isOnline) return 'Error: Robot is not connected.';
    const logs: string[] = [];
    context.onScriptEvent?.({ type: 'start', code, description });

    const signal = context.abortRef.current?.signal;
    const checkAborted = () => {
      if (signal?.aborted) throw new Error('Aborted by user');
    };
    const log = (line: string) => {
      logs.push(line);
      context.onScriptEvent?.({ type: 'log', line });
    };

    // ─── Background task tracking (for cleanup on script end/abort) ─────────
    type BgHandle = { stop: () => void; done: Promise<void> };
    const bgTasks = new Set<BgHandle>();

    // ─── Light toggle (direct ROS dispatch, bypass robotAction wrapper) ────
    // The robotActions.lightOn/Off wrappers gate on `response.success` which
    // some robots don't populate, so they reject even when the light did
    // toggle. Going straight to the `light` ROS service matches the flow
    // executor path and works reliably.
    const toggleLight = (on: boolean): Promise<void> =>
      new Promise<void>((resolve) => {
        if (signal?.aborted) {
          resolve();
          return;
        }
        let resolved = false;
        const done = () => {
          if (!resolved) {
            resolved = true;
            resolve();
          }
        };
        context.dispatchAction({
          typeKey: 'light',
          request: on ? { control: true, brightness: 10 } : { control: false },
          callback: () => done(),
          failedCallback: () => done(),
        });
        // Safety: never block a bg loop on a missing response.
        setTimeout(done, 400);
      });

    // ─── sleep with abort ───────────────────────────────────────────────────
    const sleepP = (ms: number) =>
      new Promise<void>((resolve, reject) => {
        if (signal?.aborted) {
          reject(new Error('Aborted by user'));
          return;
        }
        const t = setTimeout(() => {
          signal?.removeEventListener('abort', onAbort);
          resolve();
        }, ms);
        const onAbort = () => {
          clearTimeout(t);
          reject(new Error('Aborted by user'));
        };
        signal?.addEventListener('abort', onAbort, { once: true });
      });

    // ─── Navigation helpers with abort plumbing ─────────────────────────────
    const withNavAbort = async <T>(fn: () => Promise<T>): Promise<T> => {
      const onAbort = () => context.cancelNavigation();
      signal?.addEventListener('abort', onAbort, { once: true });
      try {
        return await fn();
      } finally {
        signal?.removeEventListener('abort', onAbort);
      }
    };

    // ─── Named robot actions (gesture, sit, etc.) ─────────────────────────
    const dispatchRobotAction = (actionName: string): Promise<void> =>
      new Promise<void>((resolve, reject) => {
        checkAborted();
        if (context.hiddenActions?.includes(actionName)) {
          reject(
            new Error(`Action "${actionName}" is disabled on this robot for safety`)
          );
          return;
        }
        const action = context.robotActions[actionName];
        if (!action) {
          reject(new Error(`Action "${actionName}" not available on this robot`));
          return;
        }
        action.action({
          callback: () => resolve(),
          failedCallback: (err?: string) =>
            reject(new Error(`${actionName} failed — ${err || 'unknown'}`)),
        });
      });

    // ─── Background task primitive ─────────────────────────────────────────
    const makeBg = (fn: () => Promise<void>): BgHandle => {
      let stopped = false;
      const handle = { stop: () => { stopped = true; } } as BgHandle;
      handle.done = (async () => {
        try {
          await fn();
        } catch (err: any) {
          if (!stopped && !signal?.aborted) {
            log(`[bg error] ${err?.message || 'unknown'}`);
          }
        } finally {
          bgTasks.delete(handle);
        }
      })();
      bgTasks.add(handle);
      // Expose stopped flag via closure so callers can read it through handle.
      (handle as any).__isStopped = () => stopped;
      return handle;
    };

    // ─── env surface ────────────────────────────────────────────────────────
    const env: any = {
      sleep: sleepP,
      log: (msg: unknown) =>
        log(typeof msg === 'string' ? msg : JSON.stringify(msg)),
      checkAborted,

      // Movement
      moveRelative: async (
        distance: number,
        direction: 'forward' | 'backward' | 'left' | 'right'
      ) => {
        checkAborted();
        const pose = context.getCurrentPose();
        if (!pose) throw new Error('Robot is not localized on the map');
        const offsets = {
          forward: 0,
          backward: Math.PI,
          left: Math.PI / 2,
          right: -Math.PI / 2,
        } as const;
        const a = pose.theta + offsets[direction];
        const res = await withNavAbort(() =>
          context.navigateToPoint(
            pose.x + distance * Math.cos(a),
            pose.y + distance * Math.sin(a),
            pose.theta
          )
        );
        if (!res.success) throw new Error(res.error?.message || 'move failed');
      },
      turn: async (degrees: number) => {
        checkAborted();
        const pose = context.getCurrentPose();
        if (!pose) throw new Error('Robot is not localized on the map');
        const res = await withNavAbort(() =>
          context.navigateToPoint(
            pose.x,
            pose.y,
            pose.theta + (degrees * Math.PI) / 180
          )
        );
        if (!res.success) throw new Error(res.error?.message || 'turn failed');
      },
      goToPlace: async (name: string) => {
        checkAborted();
        const place = context.places.find(
          (p) => p.name.toLowerCase() === name.toLowerCase()
        );
        if (!place) throw new Error(`Place "${name}" not found`);
        const res = await withNavAbort(() =>
          context.navigateToPoint(place.x, place.y, place.theta)
        );
        if (!res.success)
          throw new Error(res.error?.message || 'navigation failed');
      },
      runWaypointRoute: async (name: string) => {
        checkAborted();
        const routes = await context.getWaypointRoutes();
        const route = routes.find(
          (r) => r.name.toLowerCase() === name.toLowerCase()
        );
        if (!route) throw new Error(`Waypoint route "${name}" not found`);
        if (route.waypoints.length === 0)
          throw new Error(`Route "${route.name}" has no waypoints`);
        const waypoints = route.waypoints.map((wp) => ({
          x: wp.x,
          y: wp.y,
          theta: wp.theta ?? 0,
        }));
        const res = await withNavAbort(() =>
          context.navigateWaypoints(waypoints)
        );
        if (!res.success)
          throw new Error(res.error?.message || 'route failed');
      },

      // Gestures & postures
      gesture: (name: 'wave' | 'dance' | 'stretch') =>
        dispatchRobotAction(name === 'wave' ? 'hello' : name),
      sit: () => dispatchRobotAction('sit'),
      stand: () => dispatchRobotAction('getUp'),
      dampen: () => dispatchRobotAction('damping'),

      // Lights — direct ROS, reliable
      setLight: async (on: boolean) => {
        await toggleLight(on);
        context.markState?.({ light: on });
      },

      // Vision
      getPose: () => context.getCurrentPose(),
      takePhoto: () => context.callCaption(),
      askVision: (q: string) => context.callQuery(q, false),
      detect: (desc: string) => context.callDetect(desc),

      // ── Concurrency primitives ─────────────────────────────────────────
      parallel: <T>(tasks: Array<() => Promise<T>>): Promise<T[]> => {
        checkAborted();
        return Promise.all(tasks.map((t) => t()));
      },
      race: <T>(tasks: Array<() => Promise<T>>): Promise<T> => {
        checkAborted();
        return Promise.race(tasks.map((t) => t()));
      },
      bg: (fn: () => Promise<void>) => makeBg(fn),

      // ── High-level bg effects ──────────────────────────────────────────
      flashLights: (periodMs: number): BgHandle => {
        const halfPeriod = Math.max(50, Math.floor(periodMs / 2));
        const handle = makeBg(async () => {
          let on = false;
          let toggles = 0;
          while (!signal?.aborted && !(handle as any).__isStopped()) {
            on = !on;
            await toggleLight(on);
            context.markState?.({ light: on });
            toggles++;
            if ((handle as any).__isStopped() || signal?.aborted) break;
            try {
              await sleepP(halfPeriod);
            } catch {
              break;
            }
          }
          log(`[flashLights] completed ${toggles} toggles`);
          // Leave the light in a deterministic off state.
          if (!signal?.aborted) {
            await toggleLight(false);
            context.markState?.({ light: false });
          }
        });
        return handle;
      },

      // ── THE main concurrent helper ─────────────────────────────────────
      during: async (
        mainTask: () => Promise<any>,
        opts?: {
          flash?: number;
        }
      ): Promise<any> => {
        const handles: BgHandle[] = [];
        if (opts?.flash && opts.flash > 0)
          handles.push(env.flashLights(opts.flash));
        log(`[during] started with ${handles.length} bg effect(s)`);
        try {
          return await mainTask();
        } finally {
          for (const h of handles) {
            try {
              h.stop();
            } catch {
              /* noop */
            }
          }
          // Let bg ticks unwind — up to 1s.
          await Promise.race([
            Promise.allSettled(handles.map((h) => h.done)),
            new Promise((r) => setTimeout(r, 1000)),
          ]);
        }
      },
    };

    const WALL_CLOCK_MS = 5 * 60 * 1000;
    let wallClockTimer: ReturnType<typeof setTimeout> | null = null;
    const capPromise = new Promise<never>((_, reject) => {
      wallClockTimer = setTimeout(
        () => reject(new Error('Script exceeded 5 minute wall-clock cap')),
        WALL_CLOCK_MS
      );
    });

    void description;

    try {
      const AsyncFunction = Object.getPrototypeOf(
        async function () {}
      ).constructor as new (...args: string[]) => (
        ...args: any[]
      ) => Promise<any>;
      const fn = new AsyncFunction('env', code);
      const result = await Promise.race([fn(env), capPromise]);
      const out =
        typeof result === 'string'
          ? result
          : result === undefined
            ? 'Script completed.'
            : JSON.stringify(result);
      return logs.length > 0 ? `${out}\n\nLogs:\n${logs.join('\n')}` : out;
    } catch (err: any) {
      const msg = err?.message || 'unknown error';
      return `Error: Script failed — ${msg}.${
        logs.length > 0 ? `\n\nLogs:\n${logs.join('\n')}` : ''
      }`;
    } finally {
      for (const h of Array.from(bgTasks)) {
        try {
          h.stop();
        } catch {
          /* noop */
        }
      }
      await Promise.race([
        Promise.allSettled(Array.from(bgTasks).map((h) => h.done)),
        new Promise((r) => setTimeout(r, 1000)),
      ]);
      if (wallClockTimer) clearTimeout(wallClockTimer);
      context.onScriptEvent?.({ type: 'end' });
    }
  },
};
