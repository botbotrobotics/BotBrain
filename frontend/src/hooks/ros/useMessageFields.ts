'use client';

import { useState, useEffect, useRef } from 'react';
import * as ROSLIB from 'roslib';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

export interface MessageField {
  name: string;
  type: string;
  isNumeric: boolean;
  isArray: boolean;
}

interface UseMessageFieldsResult {
  fields: MessageField[];
  loading: boolean;
}

const NUMERIC_TYPES = new Set([
  'float32', 'float64', 'int8', 'int16', 'int32', 'int64',
  'uint8', 'uint16', 'uint32', 'uint64', 'bool',
]);

// Cache across hook instances — message types don't change during a session
const fieldCache = new Map<string, MessageField[]>();

function isNumericType(type: string): boolean {
  // Strip array brackets
  const base = type.replace('[]', '');
  return NUMERIC_TYPES.has(base);
}

function isArrayType(type: string): boolean {
  return type.endsWith('[]');
}

export default function useMessageFields(messageType: string | null): UseMessageFieldsResult {
  const [fields, setFields] = useState<MessageField[]>([]);
  const [loading, setLoading] = useState(false);
  const { connection } = useRobotConnection();
  const requestedRef = useRef<string | null>(null);

  useEffect(() => {
    if (!messageType || !connection.ros || !connection.online) {
      setFields([]);
      return;
    }

    // Return cached result
    if (fieldCache.has(messageType)) {
      setFields(fieldCache.get(messageType)!);
      return;
    }

    // Avoid duplicate requests
    if (requestedRef.current === messageType) return;
    requestedRef.current = messageType;

    setLoading(true);

    const service = new ROSLIB.Service({
      ros: connection.ros,
      name: '/rosapi/message_details',
      serviceType: 'rosapi/MessageDetails',
    });

    service.callService(
      { type: messageType },
      (result: any) => {
        const parsed: MessageField[] = [];

        if (result.typedefs && result.typedefs.length > 0) {
          const rootDef = result.typedefs[0];
          const fieldNames: string[] = rootDef.fieldnames || [];
          const fieldTypes: string[] = rootDef.fieldtypes || [];

          for (let i = 0; i < fieldNames.length; i++) {
            const name = fieldNames[i];
            const type = fieldTypes[i];
            // Skip header/stamp fields that aren't useful for charting
            if (name === 'header' || name === 'stamp') continue;

            parsed.push({
              name,
              type,
              isNumeric: isNumericType(type),
              isArray: isArrayType(type),
            });
          }
        }

        fieldCache.set(messageType, parsed);
        setFields(parsed);
        setLoading(false);
      },
      (error: string) => {
        console.warn('[useMessageFields] Failed to get message details for', messageType, error);
        setFields([]);
        setLoading(false);
      }
    );
  }, [messageType, connection.ros, connection.online]);

  return { fields, loading };
}
