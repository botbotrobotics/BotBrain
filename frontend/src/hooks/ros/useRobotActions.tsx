'use client';
import useRobotActionDispatcher from '@/hooks/ros/useRobotActionDispatcher';
import { RobotActionCallbackOptions, RobotActionType, RobotActionTypeName, } from '@/types/RobotActionTypes';
import { useLanguage } from '@/contexts/LanguageContext';
import { Mode } from '@/interfaces/ros/Mode';
import { useRobotCustomModeContext } from '@/contexts/RobotCustomModesContext';
import useRobotStatus from './useRobotStatus';
import { useRobotProfile } from '@/contexts/RobotProfileContext';
import { G1_GESTURE_MODES, G1GestureName, reportGestureError, startGesture } from './useG1Gestures';
export default function useRobotActions(): Record<RobotActionTypeName, RobotActionType> {
    const dispatchAction = useRobotActionDispatcher();
    const { t } = useLanguage();
    const { setLight, setAntiCollision, setStatusBeforeEmergency } = useRobotCustomModeContext();
    const { robotStatus } = useRobotStatus();
    const { currentProfile } = useRobotProfile();
    // Check if G1 robot is connected
    const isG1Robot = currentProfile?.id === 'g1-r1';
    // Check if Booster Robotics K1 robot is connected — K1 uses integer mode codes via `change_mode`
    const isK1Robot = currentProfile?.id === 'k1';
    const successCallback = (response: any, options?: RobotActionCallbackOptions) => {
        if (response.success)
            options?.callback(response);
        else
            options?.failedCallback?.(response.message);
    };
    // G1 arm gesture through the `mode` service. Only one runs at a time: the
    // service answers when the gesture ends, and until then any other gesture
    // is refused. Failures are also reported to the gesture store, which shows
    // them in a toast.
    const g1Gesture = (name: G1GestureName, icon: string): RobotActionType => ({
        name,
        label: t('actionButtons', name),
        icon,
        action: (options?: RobotActionCallbackOptions) => {
            const fail = (message: string) => {
                reportGestureError(name, message);
                options?.failedCallback?.(message);
            };
            const finish = startGesture(name, () => fail(t('actionButtons', 'gestureNoResponse')));
            if (!finish) {
                options?.failedCallback?.(t('actionButtons', 'gestureBusy'));
                return;
            }
            dispatchAction({
                typeKey: 'mode',
                request: {
                    mode: G1_GESTURE_MODES[name],
                },
                callback: (response: Mode) => {
                    // A response after the timeout was already reported as a failure
                    if (!finish()) return;
                    if (response.success) options?.callback(response);
                    else fail(response.message || t('actionButtons', 'gestureFailed'));
                },
                failedCallback: (error?: string) => {
                    if (!finish()) return;
                    fail(error || t('actionButtons', 'gestureFailed'));
                },
            });
        },
    });
    // O callback e o failedCallback podem mudar a depender do serviço
    // que estiver sendo chamado, por isso alguns serviços, tai como prompt
    // ou os de emergency variam as suas formas de lidar com os callbacks.
    const actions: Record<RobotActionTypeName, RobotActionType> = {
        getUp: {
            name: 'getUp',
            label: t('actionButtons', 'getUp'),
            icon: 'up.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: isK1Robot ? 'prepare' : isG1Robot ? 'squat' : 'stand_up',
                    },
                    callback: (response: Mode) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        getDown: {
            name: 'getDown',
            label: t('actionButtons', 'getDown'),
            icon: 'down.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: isG1Robot ? 'squat' : 'stand_down',
                    },
                    callback: (response: Mode) => successCallback(response, options),
                    failedCallback: (error?: string) => {
                        options?.failedCallback?.(error);
                    },
                });
            },
        },
        lightOn: {
            name: 'lightOn',
            label: t('actionButtons', 'lightOn'),
            icon: 'bulb_on.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'light',
                    request: {
                        control: true,
                        brightness: 10,
                    },
                    callback: (response: {
                        success: boolean;
                    }) => {
                        successCallback(response, options);
                        setLight(response.success);
                    },
                    failedCallback: (error?: string) => {
                        options?.failedCallback?.(error);
                        setLight(false);
                    },
                });
            },
        },
        lightOff: {
            name: 'lightOff',
            label: t('actionButtons', 'lightOff'),
            icon: 'bulb_off.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'light',
                    request: {
                        control: false,
                    },
                    callback: (response: {
                        success: boolean;
                    }) => {
                        setLight(!response.success);
                        successCallback(response, options);
                    },
                    failedCallback: (error?: string) => {
                        options?.failedCallback?.(error);
                        setLight(true);
                    },
                });
            },
        },
        balanceStand: {
            name: 'balanceStand',
            label: t('actionButtons', 'unlock'),
            icon: 'unlock.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: isK1Robot ? 'walking' : isG1Robot ? 'run' : 'balance_stand',
                    },
                    callback: (response: Mode) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        // K1-only: soccer gait (kSoccer, mode 4)
        soccer: {
            name: 'soccer',
            label: 'Soccer',
            icon: 'soccer.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'old_gait',
                    },
                    callback: (response: Mode) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        hello: {
            name: 'hello',
            label: t('actionButtons', 'hello'),
            icon: 'wave_hand.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'hello',
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        stopMove: {
            name: 'stopMove',
            label: t('actionButtons', 'stop'),
            icon: 'stop.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'stop_move',
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        jointLock: {
            name: 'jointLock',
            label: t('actionButtons', 'lock'),
            icon: 'lock.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: isK1Robot ? 'prepare' : isG1Robot ? 'preparation' : 'stand_up',
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        sit: {
            name: 'sit',
            label: t('actionButtons', 'sit'),
            icon: 'sit.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'sit',
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        riseSit: {
            name: 'riseSit',
            label: t('actionButtons', 'riseSit'),
            icon: 'rise_sit.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'rise_sit',
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        stretch: {
            name: 'stretch',
            label: t('actionButtons', 'stretch'),
            icon: 'stretch.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'stretch',
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        dance: {
            name: 'dance',
            label: t('actionButtons', 'dance'),
            icon: 'dance.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'dance1',
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        poseOn: {
            name: 'poseOn',
            label: t('actionButtons', 'poseOn'),
            icon: 'look_around.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'pose',
                    request: {
                        flag: true,
                    },
                    callback: (response: {
                        success: boolean;
                    }) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        poseOff: {
            name: 'poseOff',
            label: t('actionButtons', 'poseOff'),
            icon: 'look_around_off.svg',
            action: (options?: RobotActionCallbackOptions) => {
                // Leaving look mode: pose{flag:false} alone does not return the robot
                // to a walkable state, so follow it with the same mode call Unlock
                // uses. The mode call runs either way — it is what actually restores
                // walking, and clearing the pose flag may legitimately report failure
                // if the robot has already left pose mode.
                const restoreWalkMode = () => {
                    dispatchAction({
                        typeKey: 'mode',
                        request: {
                            mode: isK1Robot ? 'prepare' : isG1Robot ? 'preparation' : 'stand_up',
                        },
                        callback: (modeResponse: {
                            success: boolean;
                        }) => successCallback(modeResponse, options),
                        failedCallback: (error?: string) => options?.failedCallback?.(error),
                    });
                };
                dispatchAction({
                    typeKey: 'pose',
                    request: {
                        flag: false,
                    },
                    callback: restoreWalkMode,
                    failedCallback: restoreWalkMode,
                });
            },
        },
        antiCollisionOn: {
            name: 'antiCollisionOn',
            label: t('actionButtons', 'antiCollisionOn'),
            icon: 'shield.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'antiCollision',
                    request: {
                        control: true,
                    },
                    callback: (response: {
                        success: boolean;
                    }) => {
                        successCallback(response, options);
                        setAntiCollision(response.success);
                    },
                    failedCallback: (error?: string) => {
                        options?.failedCallback?.(error);
                        setAntiCollision(false);
                    },
                });
            },
        },
        antiCollisionOff: {
            name: 'antiCollisionOff',
            label: t('actionButtons', 'antiCollisionOff'),
            icon: 'shield_off.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'antiCollision',
                    request: {
                        control: false,
                    },
                    callback: (response: {
                        success: boolean;
                    }) => {
                        successCallback(response, options);
                        setAntiCollision(!response.success);
                    },
                    failedCallback: (error?: string) => {
                        options?.failedCallback?.(error);
                        setAntiCollision(true);
                    },
                });
            },
        },
        prompt: {
            name: 'prompt',
            label: t('actionButtons', 'chat'),
            icon: '',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'prompt',
                    request: {
                        input: options?.input,
                    },
                    callback: options?.callback,
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        emergencyOn: {
            name: 'emergencyOn',
            label: t('actionButtons', 'emergencyOn'),
            icon: '',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'stop',
                    request: {
                        data: true,
                    },
                    callback: (response: {
                        success: boolean;
                    }) => {
                        if (response.success) {
                            console.log('setRobotStatusBeforeEmergency: ', robotStatus);
                            setStatusBeforeEmergency(robotStatus);
                        }
                        successCallback(response, options);
                    },
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        emergencyOff: {
            name: 'emergencyOff',
            label: t('actionButtons', 'emergencyOff'),
            icon: '',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'stop',
                    request: {
                        data: false,
                    },
                    callback: (response: {
                        success: boolean;
                    }) => {
                        if (response.success) {
                            console.log('reseting status before emergency to undefined');
                            setStatusBeforeEmergency(undefined);
                        }
                        successCallback(response, options);
                    },
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        // G1-specific actions (K1 reuses the same button with an integer mode code)
        damping: {
            name: 'damping',
            label: 'Damping',
            icon: 'waves.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: isK1Robot ? 'damping' : 'damp',
                    },
                    callback: (response: Mode) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        zeroTorque: {
            name: 'zeroTorque',
            label: 'Zero Torque',
            icon: 'circle_x.svg',
            action: (options?: RobotActionCallbackOptions) => {
                dispatchAction({
                    typeKey: 'mode',
                    request: {
                        mode: 'zero_torque',
                    },
                    callback: (response: Mode) => successCallback(response, options),
                    failedCallback: (error?: string) => options?.failedCallback?.(error),
                });
            },
        },
        // G1 arm gestures (only work while the G1 is walking, in `run`). Kiss and
        // clap have no illustration, so full-size buttons fall back to the line icon.
        faceWave: g1Gesture('faceWave', 'wave_hand.svg'),
        highWave: g1Gesture('highWave', 'hello.svg'),
        rightKiss: g1Gesture('rightKiss', ''),
        clap: g1Gesture('clap', ''),
    };
    // Execution-layer safety guard: profiles can hide actions (hiddenActions),
    // and persisted configs (gamepad mappings, saved dashboards, saved flows)
    // may still reference them. Keep every key — consumers index the full
    // record — but neuter the action so hidden actions can never reach ROS.
    const hidden = currentProfile?.hiddenActions;
    if (hidden?.length) {
        for (const key of Object.keys(actions) as RobotActionTypeName[]) {
            if (!hidden.includes(key))
                continue;
            const original = actions[key];
            actions[key] = {
                ...original,
                action: (options?: RobotActionCallbackOptions) => {
                    console.warn(`[safety] Blocked hidden action "${key}" on profile ${currentProfile?.id}`);
                    options?.failedCallback?.(`Action "${original.label}" is disabled on this robot for safety`);
                },
            };
        }
    }
    return actions;
}
