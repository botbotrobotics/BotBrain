'use client';

import { useState, useEffect } from 'react';
import { motion, AnimatePresence } from 'framer-motion';
import {
  Wifi,
  WifiOff,
  Loader2,
  ChevronDown,
  Check,
  Star,
  Plus,
  Bot,
} from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { useLanguage } from '@/contexts/LanguageContext';
import { useSafeNavigation } from '@/hooks/useSafeNavigation';
import { Database } from '@/types/database.types';

type Robot = Database['public']['Tables']['robots']['Row'];

interface ControlCenterConnectionProps {
  onNavigate: () => void;
}

export default function ControlCenterConnection({ onNavigate }: ControlCenterConnectionProps) {
  const { connection, connectionStatus, connectToRobotWithInfo, disconnectRobot } = useRobotConnection();
  const { user, supabase } = useSupabase();
  const { t } = useLanguage();
  const { navigate } = useSafeNavigation();

  const [expanded, setExpanded] = useState(false);
  const [robots, setRobots] = useState<Robot[]>([]);
  const [loading, setLoading] = useState(false);

  useEffect(() => {
    if (!expanded || !user || !supabase) return;

    let cancelled = false;
    setLoading(true);
    (async () => {
      try {
        const { data, error } = await supabase
          .from('robots')
          .select('*')
          .order('is_favorite', { ascending: false })
          .order('name', { ascending: true });
        if (error) throw error;
        if (!cancelled) setRobots(data || []);
      } catch (err) {
        console.error('Error fetching robots:', err);
      } finally {
        if (!cancelled) setLoading(false);
      }
    })();

    return () => {
      cancelled = true;
    };
  }, [expanded, user, supabase]);

  const dotClass =
    connectionStatus === 'connected' && connection.online
      ? 'bg-green-500'
      : connectionStatus === 'connecting'
        ? 'bg-purple-500 animate-pulse'
        : connectionStatus === 'error'
          ? 'bg-red-500'
          : 'bg-gray-400';

  const statusLabel =
    connection.connectedRobot && connection.online
      ? connection.connectedRobot.name
      : connectionStatus === 'connecting'
        ? t('robotHeader', 'connecting')
        : t('robotHeader', 'disconnected');

  const subLabel =
    connectionStatus === 'connected' && connection.online
      ? t('robotHeader', 'connected')
      : connectionStatus === 'connecting'
        ? t('robotHeader', 'connecting')
        : t('robotHeader', 'disconnected');

  const handleSelect = async (robot: Robot) => {
    const isCurrent = connection.connectedRobot?.id === robot.id && connection.online;
    try {
      if (isCurrent) disconnectRobot();
      else await connectToRobotWithInfo(robot);
    } catch (err) {
      console.error('Failed to connect to robot:', err);
    }
  };

  return (
    <div className="rounded-2xl bg-white/70 dark:bg-white/5 border border-gray-200 dark:border-white/10 overflow-hidden">
      <button
        onClick={() => setExpanded((v) => !v)}
        className="w-full flex items-center gap-3 px-4 py-3 text-left"
        aria-expanded={expanded}
      >
        <span className={`w-2.5 h-2.5 rounded-full flex-shrink-0 ${dotClass}`} />
        <div className="flex-1 min-w-0">
          <div className="text-sm font-semibold text-gray-900 dark:text-white truncate">
            {statusLabel}
          </div>
          <div className="text-xs text-gray-500 dark:text-white/60 truncate">
            {subLabel}
          </div>
        </div>
        {connectionStatus === 'connecting' ? (
          <Loader2 className="w-4 h-4 text-purple-500 dark:text-purple-300 animate-spin" />
        ) : connection.online ? (
          <Wifi className="w-4 h-4 text-green-600 dark:text-green-400" />
        ) : (
          <WifiOff className="w-4 h-4 text-gray-400 dark:text-white/60" />
        )}
        <ChevronDown
          className={`w-4 h-4 text-gray-400 dark:text-white/60 transition-transform ${
            expanded ? 'rotate-180' : ''
          }`}
        />
      </button>

      <AnimatePresence initial={false}>
        {expanded && (
          <motion.div
            key="list"
            initial={{ height: 0, opacity: 0 }}
            animate={{ height: 'auto', opacity: 1 }}
            exit={{ height: 0, opacity: 0 }}
            transition={{ duration: 0.22, ease: 'easeOut' }}
            className="overflow-hidden border-t border-gray-200 dark:border-white/10"
          >
            <div className="max-h-64 overflow-y-auto overscroll-contain">
              {loading ? (
                <div className="flex items-center justify-center py-5">
                  <Loader2 className="w-5 h-5 animate-spin text-purple-600 dark:text-purple-300" />
                </div>
              ) : robots.length === 0 ? (
                <div className="px-4 py-4 text-center">
                  <p className="text-sm text-gray-500 dark:text-white/60 mb-3">
                    {t('robotHeader', 'noRobotsConfigured')}
                  </p>
                  <button
                    onClick={() => {
                      navigate('/fleet');
                      onNavigate();
                    }}
                    className="inline-flex items-center justify-center px-3 py-1.5 text-xs font-medium bg-purple-600 text-white rounded-md hover:bg-purple-700 transition-colors"
                  >
                    <Plus className="w-3 h-3 mr-1" />
                    {t('robotHeader', 'addRobot')}
                  </button>
                </div>
              ) : (
                <div className="divide-y divide-gray-100 dark:divide-white/5">
                  {robots.map((robot) => {
                    const isConnected =
                      connection.connectedRobot?.id === robot.id && connection.online;
                    const isConnecting =
                      connection.connectedRobot?.id === robot.id &&
                      connectionStatus === 'connecting';
                    return (
                      <button
                        key={robot.id}
                        onClick={() => handleSelect(robot)}
                        className={`w-full flex items-center gap-3 px-4 py-2.5 text-left transition-colors ${
                          isConnected
                            ? 'bg-green-50 dark:bg-green-500/10'
                            : 'hover:bg-gray-50 dark:hover:bg-white/5'
                        }`}
                      >
                        <div
                          className={`w-8 h-8 rounded-full flex items-center justify-center flex-shrink-0 ${
                            isConnected
                              ? 'bg-green-600'
                              : 'bg-purple-100 dark:bg-purple-500/20'
                          }`}
                        >
                          {isConnected ? (
                            <Wifi className="w-4 h-4 text-white" />
                          ) : (
                            <span className="text-xs font-semibold text-purple-600 dark:text-purple-300">
                              {robot.name.slice(0, 2).toUpperCase()}
                            </span>
                          )}
                        </div>
                        <div className="flex-1 min-w-0">
                          <div className="flex items-center gap-1.5">
                            <span
                              className={`text-sm font-medium truncate ${
                                isConnected
                                  ? 'text-green-900 dark:text-green-200'
                                  : 'text-gray-900 dark:text-white'
                              }`}
                            >
                              {robot.name}
                            </span>
                            {robot.is_favorite && (
                              <Star className="w-3 h-3 text-yellow-500 fill-yellow-500 flex-shrink-0" />
                            )}
                          </div>
                          <div className="text-xs text-gray-500 dark:text-white/50 truncate">
                            {robot.type}
                          </div>
                        </div>
                        {isConnected ? (
                          <Check className="w-4 h-4 text-green-600 dark:text-green-400 flex-shrink-0" />
                        ) : isConnecting ? (
                          <Loader2 className="w-4 h-4 animate-spin text-purple-600 dark:text-purple-300 flex-shrink-0" />
                        ) : null}
                      </button>
                    );
                  })}
                </div>
              )}
            </div>

            <button
              onClick={() => {
                navigate('/fleet');
                onNavigate();
              }}
              className="w-full flex items-center justify-center gap-2 px-4 py-2.5 text-sm font-medium text-purple-600 dark:text-purple-300 border-t border-gray-200 dark:border-white/10 hover:bg-gray-50 dark:hover:bg-white/5 transition-colors"
            >
              <Bot className="w-4 h-4" />
              {t('robotHeader', 'manageFleet')}
            </button>
          </motion.div>
        )}
      </AnimatePresence>
    </div>
  );
}
