'use client';

import { useMemo, useRef, useState } from 'react';
import Image from 'next/image';
import { Loader2, Lock, OctagonAlert, ShieldCheck } from 'lucide-react';
import { ROBOT_ACTION_ICONS } from '@/components/ui/robot-action-icons';
import { useGestureGate } from '@/hooks/ros/useG1Gestures';
import useRobotActions from '@/hooks/ros/useRobotActions';
import useRobotStatus from '@/hooks/ros/useRobotStatus';
import useRobotActionsTransitions from '@/hooks/ros/useRobotActionsTransitions';
import { useRobotCustomModeContext } from '@/contexts/RobotCustomModesContext';
import { useRobotProfile } from '@/contexts/RobotProfileContext';
import { useConfirmationDialog } from '@/contexts/ConfirmationDialogContext';
import { useControlPermission } from '@/hooks/useControlPermission';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { auditLogger } from '@/utils/audit-logger';
import useEmergencyMode from '@/hooks/useEmergencyMode';
import { RobotActionType, RobotActionTypeName } from '@/types/RobotActionTypes';
import { cn } from '@/utils/cn';

function useActionRunner(action: RobotActionTypeName, btn?: RobotActionType) {
  const { requestConfirmation, requiresConfirmation } = useConfirmationDialog();
  const { connection } = useRobotConnection();
  const { robotStatus } = useRobotStatus();

  const [pressed, setPressed] = useState(false);
  const [success, setSuccess] = useState(false);
  const [errored, setErrored] = useState(false);
  const feedbackMs = 600;

  const execute = () => {
    if (!btn) return;
    setPressed(true);
    setTimeout(() => setPressed(false), 300);

    const robotId = connection.connectedRobot?.id;
    const robotName = connection.connectedRobot?.name;
    if (action === 'emergencyOn') {
      auditLogger.logEmergencyStop(robotId, robotName);
    } else {
      auditLogger.logButtonPress(action, robotId, robotName, {
        button_label: btn.label || action,
        robot_status: robotStatus,
      });
    }

    btn.action({
      callback: () => {
        setSuccess(true);
        setTimeout(() => setSuccess(false), feedbackMs);
      },
      failedCallback: () => {
        setErrored(true);
        setTimeout(() => setErrored(false), feedbackMs);
      },
    });
  };

  const onClick = () => {
    if (requiresConfirmation(action)) {
      requestConfirmation({
        actionName: action,
        actionLabel: btn?.label || action,
        onConfirm: execute,
      });
      return;
    }
    execute();
  };

  return { onClick, pressed, success, errored };
}

function EmergencyTile() {
  const { isInEmergencyMode, action } = useEmergencyMode();
  const actionsMap = useRobotActions();
  const btn = actionsMap[action];
  const { canControl } = useControlPermission();
  const { onClick, pressed, success, errored } = useActionRunner(action, btn);

  const on = !isInEmergencyMode;
  const disabled = !canControl;

  return (
    <button
      type="button"
      disabled={disabled}
      onClick={onClick}
      className={cn(
        'group relative w-full h-14 rounded-2xl overflow-hidden isolate',
        'flex items-center justify-center gap-2',
        'text-white font-bold tracking-[0.12em] uppercase text-[13px]',
        'border transition-transform duration-150 active:scale-[0.98]',
        on
          ? 'border-red-300/40 shadow-[0_6px_26px_rgba(239,68,68,0.55),inset_0_1px_0_rgba(255,255,255,0.28)]'
          : 'border-emerald-300/40 shadow-[0_6px_22px_rgba(34,197,94,0.45),inset_0_1px_0_rgba(255,255,255,0.28)]',
        disabled && 'opacity-50 cursor-not-allowed active:scale-100',
        pressed && 'animate-shrinkBounce'
      )}
    >
      <div
        aria-hidden
        className={cn(
          'absolute inset-0 -z-10',
          on
            ? 'bg-[linear-gradient(135deg,rgba(239,68,68,0.95)_0%,rgba(153,27,27,1)_100%)]'
            : 'bg-[linear-gradient(135deg,rgba(34,197,94,0.92)_0%,rgba(21,128,61,1)_100%)]'
        )}
      />
      <div
        aria-hidden
        className="pointer-events-none absolute inset-x-0 top-0 h-px bg-gradient-to-r from-transparent via-white/50 to-transparent"
      />
      {on ? (
        <OctagonAlert className="w-5 h-5 drop-shadow-[0_1px_2px_rgba(0,0,0,0.45)]" />
      ) : (
        <ShieldCheck className="w-5 h-5 drop-shadow-[0_1px_2px_rgba(0,0,0,0.45)]" />
      )}
      <span className="drop-shadow-[0_1px_2px_rgba(0,0,0,0.45)]">
        {on ? 'Emergency Stop' : 'Release E-Stop'}
      </span>
      {success && (
        <div className="absolute inset-0 rounded-2xl bg-emerald-500/30 animate-successActionFeedback pointer-events-none" />
      )}
      {errored && (
        <div className="absolute inset-0 rounded-2xl bg-red-500/40 animate-failActionFeedback pointer-events-none" />
      )}
    </button>
  );
}

function ActionTile({
  action,
  btn,
  disabled,
}: {
  action: RobotActionTypeName;
  btn?: RobotActionType;
  disabled: boolean;
}) {
  const { onClick, pressed, success, errored } = useActionRunner(action, btn);
  // G1 gestures: spinner while this one runs, disabled while another does
  const gestureGate = useGestureGate(action);
  const label = btn?.label ?? action;
  const icon = btn?.icon;
  // Gestures without an illustration use the line icon
  const LineIcon = gestureGate.isGesture && !icon ? ROBOT_ACTION_ICONS[action] : undefined;

  return (
    <button
      type="button"
      disabled={disabled || gestureGate.disabled || !btn}
      onClick={onClick}
      aria-busy={gestureGate.loading || undefined}
      title={disabled ? 'Control permission required' : gestureGate.reason}
      className={cn(
        'group relative h-[78px] rounded-2xl overflow-hidden isolate',
        'flex flex-col items-center justify-center gap-1 px-1.5',
        'text-white/95 transition-transform duration-150 active:scale-[0.96]',
        (disabled || (gestureGate.disabled && !gestureGate.loading)) &&
          'opacity-45 cursor-not-allowed active:scale-100',
        gestureGate.loading && 'cursor-wait active:scale-100',
        pressed && 'animate-shrinkBounce'
      )}
    >
      {/* glass background */}
      <div
        aria-hidden
        className="absolute inset-0 -z-10 rounded-2xl
          bg-[linear-gradient(135deg,rgba(138,43,226,0.28)_0%,rgba(26,15,41,0.62)_100%)]
          backdrop-blur-md
          border border-white/15
          shadow-[inset_0_1px_0_rgba(255,255,255,0.15),0_4px_14px_rgba(0,0,0,0.25)]
          group-hover:border-white/25 group-active:border-white/30 transition-colors"
      />
      {/* top edge highlight */}
      <div
        aria-hidden
        className="pointer-events-none absolute inset-x-1 top-0 h-px bg-gradient-to-r from-transparent via-white/30 to-transparent"
      />

      {disabled ? (
        <Lock className="w-5 h-5 text-white/70" />
      ) : gestureGate.loading ? (
        <Loader2 className="w-7 h-7 animate-spin text-white/90 drop-shadow-[0_1px_2px_rgba(0,0,0,0.5)]" />
      ) : LineIcon ? (
        <LineIcon className="w-7 h-7 text-white/90 drop-shadow-[0_1px_2px_rgba(0,0,0,0.5)]" />
      ) : typeof icon === 'string' && icon ? (
        <div className="relative w-7 h-7 flex-shrink-0 brightness-0 invert opacity-90">
          <Image
            src={`/robot-controls/${icon}`}
            alt={label}
            fill
            className="object-contain drop-shadow-[0_1px_2px_rgba(0,0,0,0.5)]"
          />
        </div>
      ) : null}

      <span className="text-[10.5px] font-semibold leading-tight text-center line-clamp-2 drop-shadow-[0_1px_2px_rgba(0,0,0,0.5)]">
        {label}
      </span>

      {success && (
        <div className="absolute inset-0 rounded-2xl bg-emerald-500/30 animate-successActionFeedback pointer-events-none" />
      )}
      {errored && (
        <div className="absolute inset-0 rounded-2xl bg-red-500/40 animate-failActionFeedback pointer-events-none" />
      )}
    </button>
  );
}

export default function MobileActionsGrid() {
  const { light, statusBeforeEmergency, antiCollision } =
    useRobotCustomModeContext();
  const { robotStatus } = useRobotStatus();
  const robotActions = useRobotActionsTransitions(robotStatus);
  const robotActionsBeforeEmergency = useRobotActionsTransitions(
    statusBeforeEmergency ?? robotStatus
  );
  const { isInEmergencyMode } = useEmergencyMode();
  const { currentProfile } = useRobotProfile();
  const actionsMap = useRobotActions();
  const { canControl } = useControlPermission();

  const getToggleActionName = (
    action: RobotActionTypeName
  ): RobotActionTypeName => {
    if (action.includes('light')) return light ? 'lightOff' : 'lightOn';
    if (action.includes('Collision'))
      return antiCollision ? 'antiCollisionOff' : 'antiCollisionOn';
    return action;
  };

  const filteredActions = useMemo(() => {
    const actions = !isInEmergencyMode
      ? robotActions
      : robotActionsBeforeEmergency;
    if (!currentProfile?.hiddenActions?.length) return actions;
    return actions.filter(
      (a) => !currentProfile.hiddenActions?.includes(a)
    );
  }, [robotActions, robotActionsBeforeEmergency, isInEmergencyMode, currentProfile]);

  const tileDisabled =
    !canControl || (isInEmergencyMode && false /* non-emergency acts disabled via status */);

  return (
    <div className="flex flex-col gap-3 pb-4">
      <EmergencyTile />

      <div className="flex items-center gap-2 px-1 mt-1">
        <span className="text-white/50 text-[10px] font-semibold tracking-[0.18em] uppercase">
          Actions
        </span>
        <div className="flex-1 h-px bg-gradient-to-r from-white/15 to-transparent" />
      </div>

      <div className="grid grid-cols-3 gap-2.5">
        {filteredActions.map((raw, index) => {
          const actionName = getToggleActionName(raw);
          const btn = actionsMap[actionName];
          const disabled =
            tileDisabled ||
            (!actionName.includes('emergency') && robotStatus === 'emergency');
          return (
            <ActionTile
              key={`${actionName}-${index}`}
              action={actionName}
              btn={btn}
              disabled={disabled}
            />
          );
        })}
      </div>
    </div>
  );
}
