'use client';

import { cn } from '@/utils/cn';
import useRobotActions from '@/hooks/ros/useRobotActions';
import Image from 'next/image';
import React, { useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import { RobotActionType, RobotActionTypeName } from '@/types/RobotActionTypes';
import useRobotStatus from '@/hooks/ros/useRobotStatus';
import { auditLogger } from '@/utils/audit-logger';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useConfirmationDialog } from '@/contexts/ConfirmationDialogContext';
import { useControlPermission } from '@/hooks/useControlPermission';
import { useRobotProfile } from '@/contexts/RobotProfileContext';
import { isActionHidden } from '@/config/robot-profiles';
import { ROBOT_ACTION_ICONS } from '@/components/ui/robot-action-icons';
import { useGestureGate } from '@/hooks/ros/useG1Gestures';
import { Loader2 } from 'lucide-react';

export default function RobotActionButton({
  action,
  className = '',
  iconOnly = false,
  onHoverChange,
}: {
  action: RobotActionTypeName;
  className?: string;
  // Small round button with just the icon, for dense toolbars. The label is
  // handed to `onHoverChange` so the toolbar can show it as a tooltip.
  iconOnly?: boolean;
  onHoverChange?: (hint: string | null, el: HTMLElement) => void;
}) {
  const [isClicked, setIsClicked] = useState(false);
  const [showFlash, setShowFlash] = useState(false);
  const [showSuccessFeedback, setShowSuccessFeedback] = useState(false);
  const [showErrorFeedback, setShowErrorFeedback] = useState(false);
  const robotActions = useRobotActions();
  const btnRef = useRef<HTMLButtonElement>(null);
  const { robotStatus } = useRobotStatus();
  const { connection } = useRobotConnection();
  const { requestConfirmation, requiresConfirmation } = useConfirmationDialog();
  const { canControl } = useControlPermission();
  const { currentProfile } = useRobotProfile();
  // G1 gestures: spinner while this one runs, disabled while another does
  const gestureGate = useGestureGate(action);

  const isEmergencyAction = action.includes('emergency');
  const feedbackAnimationDuration = 750;

  // All actions require control permission (including emergency stop)
  const isDisabledByPermission = !canControl;
  // Saved dashboards may reference actions the active profile hides for
  // safety — render them disabled instead of leaving an empty widget frame.
  const isHiddenAction = isActionHidden(currentProfile, action);

  const playPressedAnimation = () => {
    setIsClicked(true);
    setTimeout(() => setIsClicked(false), 400);

    // Show flash animation when stop button is clicked
    if (action === 'emergencyOn') {
      setShowFlash(true);
      setTimeout(() => setShowFlash(false), 1500);
    }
  };

  const playSuccessAnimation = () => {
    setShowSuccessFeedback(true);
    setTimeout(() => {
      setShowSuccessFeedback(false);
    }, feedbackAnimationDuration);
  };

  const playErrorAnimation = () => {
    setShowErrorFeedback(true);

    if (action === 'emergencyOn') {
      setShowFlash(false);
    }

    setTimeout(() => {
      setShowErrorFeedback(false);
    }, feedbackAnimationDuration);
  };

  // Execute the action (extracted from handleClick for reuse with confirmation)
  const executeAction = (btn: RobotActionType) => {
    playPressedAnimation();

    // Log button press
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

    btn.action &&
      btn.action({
        callback: () => {
          console.log(`Ação ${action} executada com sucesso.`);
          playSuccessAnimation();
        },
        failedCallback: (error?: string) => {
          console.error(error);
          playErrorAnimation();
        },
      });
  };

  const handleClick = (btn: RobotActionType) => {
    // Check if action requires confirmation
    if (requiresConfirmation(action)) {
      requestConfirmation({
        actionName: action,
        actionLabel: btn.label || action,
        onConfirm: () => {
          executeAction(btn);
        },
      });
      return;
    }

    executeAction(btn);
  };

  // Persisted configs (saved dashboards, gamepad mappings) can still name an
  // action that no longer exists — docking was removed. Render nothing rather
  // than dereferencing an undefined entry on click.
  const btn = robotActions[action];
  if (!btn) return null;

  const isDisabled =
    isDisabledByPermission ||
    isHiddenAction ||
    gestureGate.disabled ||
    (isEmergencyAction ? false : robotStatus === 'emergency');
  const disabledReason = isHiddenAction
    ? 'Disabled on this robot'
    : isDisabledByPermission
      ? 'Control permission required'
      : gestureGate.reason;
  // Full-size buttons use the illustrated SVG; gestures without one fall back
  // to the line icon
  const ActionIcon =
    iconOnly || (gestureGate.isGesture && !btn?.icon) ? ROBOT_ACTION_ICONS[action] : undefined;
  const defaultHoverClass = isEmergencyAction ? '' : 'hover:bg-secondary';
  const defaultRingHoverClass = isEmergencyAction
    ? 'ring-0'
    : 'hover:ring-1 hover:ring-primary focus:ring-1 focus:ring-primary dark:ring-black disabled:ring-0';

  return (
    <>
      {/* Portaled so a transformed or blurred ancestor (e.g. the command bar)
          can't shrink the full-screen flash down to its own box */}
      {showFlash &&
        createPortal(
          <div className="fixed inset-0 pointer-events-none z-50 bg-red-600 animate-redFlash" />,
          document.body
        )}

      <div
        className="relative"
        onPointerEnter={
          onHoverChange
            ? (e) =>
                onHoverChange(
                  disabledReason ? `${btn?.label} · ${disabledReason}` : btn?.label ?? action,
                  e.currentTarget
                )
            : undefined
        }
        onPointerLeave={onHoverChange ? (e) => onHoverChange(null, e.currentTarget) : undefined}
      >
        {/* {showSuccessFeedback && (
          <CircleCheck
            color="#108a00"
            className="absolute w-10 h-10 right-[90%] mt-8 z-50 animate-slide-up-fade-out"
          />
        )}

        {showErrorFeedback && (
          <CircleX
            color="#cd0404"
            className="absolute w-10 h-10 right-[90%] mt-8 z-50 animate-slide-up-fade-out"
          />
        )} */}

        <button
          ref={btnRef}
          disabled={isDisabled}
          // Icon-only buttons explain themselves through the toolbar tooltip
          title={iconOnly ? undefined : disabledReason}
          aria-label={iconOnly ? btn?.label : undefined}
          aria-busy={gestureGate.loading || undefined}
          className={cn(
            iconOnly
              ? // Disabled buttons swallow pointer events in some browsers, so
                // let them fall through to the wrapper that reports hover
                `w-9 h-9 rounded-full flex items-center justify-center text-white
                  transition-[transform,background-color,box-shadow] duration-200 ease-out
                  hover:scale-110 active:scale-95 focus:outline-none focus-visible:ring-2 focus-visible:ring-white/70
                  disabled:opacity-40 disabled:pointer-events-none
                  ${isClicked ? 'animate-shrinkBounce' : ''}`
              : `w-full aspect-square bg-pink-lighter text-black rounded-default-border p-2 xl:p-3 2xl:p-4 flex flex-col items-center justify-center
              hover:scale-105 transition-transform focus:bg-action-btn-focus text-xs xl:text-sm
              ${
                isClicked ? ' animate-shrinkBounce' : ''
              } focus:outline-none disabled:opacity-50 disabled:cursor-not-allowed disabled:hover:scale-100`,
            className,
            !iconOnly && defaultRingHoverClass,
            !iconOnly && defaultHoverClass,
            // The running gesture is disabled too, but stays fully visible
            gestureGate.loading && 'disabled:opacity-100'
          )}
          onClick={() => {
            handleClick(btn);
          }}
        >
          {showSuccessFeedback && (
            <div className="absolute rounded-default-border inset-0 pointer-events-none z-50 bg-green-500 animate-successActionFeedback" />
          )}

          {showErrorFeedback && (
            <div className="absolute rounded-default-border inset-0 pointer-events-none z-50 bg-red-500 animate-failActionFeedback" />
          )}
          {gestureGate.loading ? (
            <Loader2
              className={cn(
                'relative animate-spin',
                iconOnly ? 'w-[18px] h-[18px]' : 'w-6 h-6 xl:w-8 xl:h-8 2xl:w-9 2xl:h-9'
              )}
              strokeWidth={2.25}
            />
          ) : ActionIcon ? (
            <ActionIcon
              className={cn(
                'relative',
                iconOnly ? 'w-[18px] h-[18px]' : 'w-6 h-6 xl:w-8 xl:h-8 2xl:w-9 2xl:h-9'
              )}
              strokeWidth={2.25}
            />
          ) : (
            <div className="relative w-6 h-6 xl:w-8 xl:h-8 2xl:w-9 2xl:h-9 flex-shrink-0">
              {btn?.icon && (
                <Image
                  src={`/robot-controls/${btn.icon}`}
                  alt={btn.name}
                  fill
                  className="object-contain"
                />
              )}
            </div>
          )}
          {!iconOnly && (
            <label className="mt-1 text-center leading-tight line-clamp-2">
              {btn?.label}
            </label>
          )}
        </button>
      </div>
    </>
  );
}
