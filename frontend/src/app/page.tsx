'use client';
import { useEffect } from 'react';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { redirect, useRouter } from 'next/navigation';
import type { ComponentType } from 'react';
// Force dynamic rendering to prevent static generation issues
export const dynamic = 'force-dynamic';
// Required lazily: export-oss.js deletes the login screen in builds without
// accounts, and tsc resolves a static specifier even inside a dead branch.
// Unreachable there anyway — the redirect below fires first.
const Login: ComponentType = () => null;
export default function Home() {
    {
        redirect('/dashboard');
    }
    const { user, loading } = useSupabase();
    const router = useRouter();
    useEffect(() => {
        // Set page title
        document.title = 'Home - BotBrain';
    }, []);
    useEffect(() => {
        // If user is already logged in, redirect to dashboard
        if (!loading && user) {
            router.push('/dashboard');
        }
    }, [user, loading, router]);
    // Show loading while checking auth
    if (loading) {
        return (<div className="w-full h-screen flex items-center justify-center">
        <div className="text-gray-600 dark:text-gray-400">
          <div className="flex items-center gap-2">
            <div className="w-4 h-4 border-2 border-primary dark:border-botbot-accent border-t-transparent rounded-full animate-spin"></div>
            Loading...
          </div>
        </div>
      </div>);
    }
    // Show login only if no user
    if (!user) {
        return (<div>
        <Login />
      </div>);
    }
    // Return null while redirecting
    return null;
}
