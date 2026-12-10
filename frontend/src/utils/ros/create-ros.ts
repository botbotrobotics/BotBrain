/**
 * The single authority for deriving rosbridge URLs and opening ROSLIB
 * connections — replaces the three per-file createRos copies that used to
 * live in RobotConnectionContext, MultiRobotContext and useRobotAvailability.
 *
 * Robots are reached directly over the network: buildRosUrl + plain WebSocket.
 */
import * as ROSLIB from 'roslib';
/**
 * Minimal structural shape createRosConnection needs; a full robots Row
 * satisfies it.
 */
export interface ConnectableRobot {
    id: string;
    address: string;
    name?: string | null;
}
export const DEFAULT_ROS_PORT = process.env.NEXT_PUBLIC_ROS_PORT ?? '9090';
export const DEFAULT_CONNECT_TIMEOUT_MS = 20000;
/**
 * Normalizes a user-entered robot address into a websocket URL. Extracted
 * verbatim from the legacy createRos implementations. Known quirk kept as-is:
 * a ws:// URL without a port but with a path gets `:PORT` appended after the
 * path. Do NOT rewrite with the URL API — `new URL('wss://h:443/')` reports
 * an empty port (443 is the wss default), which would break wss:// URLs.
 */
export function buildRosUrl(address: string): string {
    let cleanAddress = address.startsWith('@') ? address.substring(1) : address;
    // utils/link_robot.sh stores the robot as `localhost`: rosbridge runs on the host
    // serving this dashboard, so in a browser take that host from the address bar
    // (same rule as resolveSupabaseUrl in utils/supabase-url.ts).
    if ((cleanAddress === 'localhost' || cleanAddress === '127.0.0.1') && typeof window !== 'undefined') {
        cleanAddress = window.location.hostname;
    }
    let url = cleanAddress;
    if (!url.startsWith('ws://') && !url.startsWith('wss://') &&
        !url.startsWith('http://') && !url.startsWith('https://')) {
        url = `ws://${url}:${DEFAULT_ROS_PORT}`;
    }
    else if (url.startsWith('http://')) {
        url = url.replace('http://', 'ws://');
        if (!url.includes(':')) {
            url = `${url}:${DEFAULT_ROS_PORT}`;
        }
    }
    else if (url.startsWith('https://')) {
        url = url.replace('https://', 'wss://');
        if (!url.includes(':')) {
            url = `${url}:${DEFAULT_ROS_PORT}`;
        }
    }
    else if ((url.startsWith('ws://') && !url.includes(':', 5)) ||
        (url.startsWith('wss://') && !url.includes(':', 6))) {
        url = `${url}:${DEFAULT_ROS_PORT}`;
    }
    return url;
}
export interface CreateRosOptions {
    timeoutMs?: number;
}
/**
 * Creates a Ros instance and resolves only once it is CONNECTED (the
 * 'connection' event fired). On any failure — WebSocket construction,
 * transport error, timeout — the underlying socket is closed before the
 * promise rejects, so failed attempts never leak sockets.
 */
export async function createRosConnection(target: ConnectableRobot | string, options: CreateRosOptions = {}): Promise<ROSLIB.Ros> {
    const timeoutMs = options.timeoutMs ?? DEFAULT_CONNECT_TIMEOUT_MS;
    const deadline = Date.now() + timeoutMs;
    const url = buildRosUrl(typeof target === 'string' ? target : target.address);
    // No `url` in the constructor: constructor auto-connect does
    // `.connect(url).catch(console.error)`, which would turn transport failures
    // into silent timeouts. Explicit connect() propagates them.
    const ros = new ROSLIB.Ros({});
    let failed = false;
    const connectPromise = ros.connect(url);
    // If the attempt below fails while the transport is still being created,
    // close it as soon as it exists so a late-arriving socket can't linger.
    connectPromise
        .then(() => {
        if (failed) {
            try {
                ros.close();
            }
            catch {
                /* ignore */
            }
        }
    })
        .catch(() => {
        /* surfaced through the race below */
    });
    try {
        await new Promise<void>((resolve, reject) => {
            let settled = false;
            const cleanup = () => {
                clearTimeout(timer);
                ros.removeListener('connection', onConnect);
                ros.removeListener('error', onError);
            };
            const settle = (fn: () => void) => {
                if (settled)
                    return;
                settled = true;
                cleanup();
                fn();
            };
            const onConnect = () => settle(resolve);
            const onError = (e: unknown) => settle(() => reject(e instanceof Error ? e : new Error(`Connection error: ${String(e)}`)));
            const timer = setTimeout(() => settle(() => reject(new Error(`Connection timeout after ${timeoutMs}ms`))), Math.max(0, deadline - Date.now()));
            ros.addListener('connection', onConnect);
            ros.addListener('error', onError);
            connectPromise.catch((e) => settle(() => reject(e instanceof Error ? e : new Error(`Failed to open transport: ${String(e)}`))));
        });
    }
    catch (error) {
        failed = true;
        try {
            ros.close();
        }
        catch {
            /* transport may not exist yet */
        }
        throw error;
    }
    return ros;
}
