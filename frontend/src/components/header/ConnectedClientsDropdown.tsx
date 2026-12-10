'use client';

import React, { useEffect, useState } from 'react';
import { formatDistanceToNow } from 'date-fns';
import { AlertTriangle, ChevronDown, Computer, Users } from 'lucide-react';
import {
  DropdownMenu,
  DropdownMenuContent,
  DropdownMenuTrigger,
} from '@/components/ui/dropdown-menu';
import useConnectedClients, {
  ConnectedClientInfo,
} from '@/hooks/ros/useConnectedClients';
import { useLanguage } from '@/contexts/LanguageContext';

/**
 * Topbar dropdown that surfaces the list of operators currently connected to
 * the robot's rosbridge. Sibling to the network-metrics dropdown in
 * robot-header; shares its visual grammar (w-64, same header/body classes).
 *
 * Data source: rosbridge's built-in /connected_clients + /client_count topics
 * (no robot-side changes needed; works on every robot running rosbridge).
 */
export default function ConnectedClientsDropdown() {
  const { clients, count } = useConnectedClients();
  const { t } = useLanguage();

  // Re-render every 15s so relative-time labels ("12 min ago") stay fresh
  // without subscribing to an external timer service.
  const [, setTick] = useState(0);
  useEffect(() => {
    const id = setInterval(() => setTick((n) => n + 1), 15_000);
    return () => clearInterval(id);
  }, []);

  const displayCount = count || clients.length;
  const isMulti = displayCount > 1;

  const badgeClasses = !displayCount
    ? 'text-gray-400 dark:text-gray-500'
    : displayCount === 1
      ? 'text-gray-600 dark:text-gray-300'
      : displayCount === 2
        ? 'text-amber-600 dark:text-amber-400'
        : 'text-red-600 dark:text-red-400';

  const iconClasses = !displayCount
    ? 'text-gray-400 dark:text-gray-500'
    : displayCount === 1
      ? 'text-purple-600 dark:text-purple-400'
      : displayCount === 2
        ? 'text-amber-600 dark:text-amber-400'
        : 'text-red-600 dark:text-red-400';

  return (
    <DropdownMenu>
      <DropdownMenuTrigger className="flex items-center gap-1.5 focus:outline-none group cursor-pointer px-2 py-1 rounded-md hover:bg-gray-100 dark:hover:bg-botbot-dark/50 transition-colors">
        <Users className={`h-3.5 w-3.5 ${iconClasses}`} />
        <span className={`text-xs font-semibold tabular-nums ${badgeClasses}`}>
          {displayCount}
        </span>
        <ChevronDown className="w-3 h-3 text-gray-400 dark:text-gray-500 transition-transform duration-200 group-data-[state=open]:rotate-180" />
      </DropdownMenuTrigger>

      <DropdownMenuContent
        className="w-64 bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-700 shadow-xl"
        align="center"
        sideOffset={8}
      >
        {/* Header */}
        <div className="px-3 py-2 border-b border-gray-200 dark:border-gray-700">
          <div className="flex items-center justify-between">
            <div className="flex items-center gap-1.5">
              <Users className="h-4 w-4 text-purple-600 dark:text-purple-400" />
              <span className="text-xs font-semibold text-gray-900 dark:text-white">
                {t('robotHeader', 'connectedOperators')}
              </span>
            </div>
            <span
              className={`text-xs font-semibold tabular-nums px-1.5 py-0.5 rounded-full ${
                isMulti
                  ? 'bg-amber-100 dark:bg-amber-900/30 text-amber-700 dark:text-amber-300'
                  : 'bg-gray-100 dark:bg-gray-800 text-gray-600 dark:text-gray-300'
              }`}
            >
              {displayCount}
            </span>
          </div>
        </div>

        {/* Client list */}
        <div className="px-3 py-2.5 space-y-2 max-h-64 overflow-y-auto">
          {clients.length === 0 ? (
            <div className="text-xs text-gray-500 dark:text-gray-400 text-center py-2">
              {t('robotHeader', 'noOperatorsConnected')}
            </div>
          ) : (
            (() => {
              const allLoopback = clients.every((c) => isLoopback(c.ip_address));
              const ordered = allLoopback
                ? [...clients].sort(
                    (a, b) =>
                      a.connection_time.sec - b.connection_time.sec ||
                      a.connection_time.nanosec - b.connection_time.nanosec
                  )
                : clients;
              const operatorLabel = t('robotHeader', 'operator');
              return ordered.map((c, i) => (
                <ClientRow
                  key={`${c.ip_address}-${c.connection_time.sec}-${c.connection_time.nanosec}-${i}`}
                  client={c}
                  displayName={allLoopback ? `${operatorLabel} ${i + 1}` : c.ip_address || '—'}
                />
              ));
            })()
          )}
        </div>

        {/* Multi-operator warning */}
        {isMulti && (
          <div className="px-3 py-2 bg-amber-50 dark:bg-amber-900/20 border-t border-amber-200 dark:border-amber-800">
            <div className="flex items-start gap-1.5">
              <AlertTriangle className="h-3.5 w-3.5 text-amber-600 dark:text-amber-400 flex-shrink-0 mt-0.5" />
              <span className="text-xs text-amber-700 dark:text-amber-300 leading-snug">
                {t('robotHeader', 'multiOperatorWarning')}
              </span>
            </div>
          </div>
        )}
      </DropdownMenuContent>
    </DropdownMenu>
  );
}

function isLoopback(ip: string): boolean {
  if (!ip) return true;
  return (
    ip === '127.0.0.1' ||
    ip === '::1' ||
    ip === 'localhost' ||
    ip.startsWith('127.') ||
    ip === '::ffff:127.0.0.1'
  );
}

function ClientRow({
  client,
  displayName,
}: {
  client: ConnectedClientInfo;
  displayName: string;
}) {
  const connectedMs =
    client.connection_time.sec * 1000 +
    Math.floor(client.connection_time.nanosec / 1_000_000);

  const hasTime = connectedMs > 0;
  const relative = hasTime
    ? formatDistanceToNow(new Date(connectedMs), { addSuffix: true })
    : null;

  return (
    <div className="flex items-center gap-2">
      <div className="w-7 h-7 rounded-full bg-purple-100 dark:bg-purple-900/30 flex items-center justify-center flex-shrink-0">
        <Computer className="h-3.5 w-3.5 text-purple-600 dark:text-purple-400" />
      </div>
      <div className="min-w-0 flex-1">
        <div className="text-xs font-medium text-gray-900 dark:text-white truncate tabular-nums">
          {displayName}
        </div>
        {relative && (
          <div className="text-[10px] text-gray-500 dark:text-gray-400 truncate">
            {relative}
          </div>
        )}
      </div>
    </div>
  );
}
