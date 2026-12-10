'use client';
import { createContext, useContext, useEffect, useState } from 'react';
import { User } from '@supabase/supabase-js';
import { createSupabaseClient } from '@/utils/supabase-client';
import { LOCAL_USER } from '@/utils/local-user';

type SupabaseClientType = ReturnType<typeof createSupabaseClient>;

type SupabaseContextType = {
    user: User | null;
    loading: boolean;
    signOut: () => Promise<void>;
    supabase: SupabaseClientType | null;
};

const SupabaseContext = createContext<SupabaseContextType | null>(null);

export function SupabaseProvider({ children }: {
    children: React.ReactNode;
}) {
    // This build has no accounts. Every consumer reads `user.id` to scope its
    // rows, so hand out one fixed synthetic user and never a null — there is
    // no session to fetch and nothing to wait for, so `loading` starts false.
    // See src/utils/local-user.ts for why the id must stay constant.
    const [user] = useState<User | null>(LOCAL_USER);
    const [loading, setLoading] = useState(false);
    const [supabase, setSupabase] = useState<SupabaseClientType | null>(null);

    // The client still exists — every query goes through it, unauthenticated.
    useEffect(() => {
        try {
            setSupabase(createSupabaseClient());
        }
        catch (error) {
            console.warn('Failed to create Supabase client:', error);
            setLoading(false);
        }
    }, []);

    // Kept so consumers that call it (the sidebar, the profile menu in other
    // editions) do not have to branch. There is no session to end.
    const signOut = async () => { };

    return (<SupabaseContext.Provider value={{ user, loading, signOut, supabase }}>
        {children}
      </SupabaseContext.Provider>);
}

export const useSupabase = () => {
    const context = useContext(SupabaseContext);
    if (!context) {
        throw new Error('useSupabase must be used within a SupabaseProvider');
    }
    return context;
};
