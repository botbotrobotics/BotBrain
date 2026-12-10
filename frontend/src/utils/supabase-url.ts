/**
 * Resolve the Supabase base URL for the environment the code is running in.
 *
 * `NEXT_PUBLIC_SUPABASE_URL` is baked into the client bundle at build time, and
 * utils/install.sh writes it as `http://localhost:<kong port>`. That is correct on the
 * server, and useless in a browser: there `localhost` is whoever opened the dashboard,
 * not the robot.
 *
 * Kong is published on 0.0.0.0, on the same host that serves this dashboard. So the right
 * host is always the one already in the address bar -- only the port and scheme come from
 * configuration. Following window.location keeps the dashboard working over an IP, a
 * hostname or mDNS, and keeps working after the robot moves to another Wi-Fi network and
 * picks up a new address, with no rebuild and no IP written into any config file.
 */
export function resolveSupabaseUrl(): string | undefined {
    const configured = process.env.NEXT_PUBLIC_SUPABASE_URL;

    // Server-side (and during prerender) there is no window: use the value as configured.
    if (!configured || typeof window === 'undefined') {
        return configured;
    }

    try {
        const url = new URL(configured);
        url.protocol = window.location.protocol;
        url.hostname = window.location.hostname;
        return url.origin;
    } catch {
        // A malformed value is the caller's problem to report, not ours to mask.
        return configured;
    }
}
