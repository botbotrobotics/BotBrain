import { NextRequest, NextResponse } from 'next/server';
import { createSupabaseServerClient } from '@/utils/supabase-server';
export async function middleware(request: NextRequest) {
    const path = request.nextUrl.pathname;
    {
        return NextResponse.next();
    }
    // Create Supabase client
    const { supabase, getResponse } = createSupabaseServerClient(request);
    // Validate the user's JWT. With asymmetric signing keys getClaims() verifies
    // the signature locally against a cached JWKS (no Auth-server round trip per
    // navigation); on legacy symmetric keys it falls back to a server-side check.
    const { data: claimsData } = await supabase.auth.getClaims();
    const user = claimsData?.claims ?? null;
    // Define protected and public paths
    const isAuthRoute = path === '/';
    const isProtectedRoute = path !== '/';
    // Any redirect must carry cookies set during the auth call (token refresh),
    // or the browser keeps a rotated-out refresh token and the session desyncs.
    const withAuthCookies = (redirectResponse: NextResponse) => {
        getResponse().cookies.getAll().forEach((cookie) => {
            redirectResponse.cookies.set(cookie);
        });
        return redirectResponse;
    };
    // If on login page and authenticated, redirect to dashboard
    if (isAuthRoute && user) {
        const redirectResponse = NextResponse.redirect(new URL('/dashboard', request.url));
        // Set a header to indicate fresh login for client-side handling
        redirectResponse.headers.set('x-auth-redirect', 'true');
        return withAuthCookies(redirectResponse);
    }
    // If trying to access protected route without valid user, redirect to login
    if (isProtectedRoute && !user) {
        return withAuthCookies(NextResponse.redirect(new URL('/', request.url)));
    }
    return getResponse();
}
// Configure which routes should be processed by this middleware
export const config = {
    matcher: [
        /*
         * Match all request paths except for:
         * - api routes
         * - _next (Next.js internals)
         * - static files (images, etc.)
         */
        '/((?!api|_next/static|_next/image|.*\\.png$|.*\\.jpg$|favicon.ico|manifest.webmanifest).*)',
    ],
};
