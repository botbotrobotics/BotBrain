'use client';

import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { ServiceOptions } from '@/interfaces/ros/ServiceOptions';
import { ROSServiceFactory, servicesMessages } from '@/utils/ros/topics-and-services';
import { auditLogger } from '@/utils/audit-logger';
import { useRobotProfile } from '@/contexts/RobotProfileContext';

export default function useRobotActionDispatcher() {
  const { connection } = useRobotConnection();
  const { currentProfile } = useRobotProfile();
  function dispatchAction(options: ServiceOptions) {
    if (!connection.ros || !connection.ros.isConnected) {
      options.failedCallback?.(
        'Não foi possível executar ação por não haver conexão com o ROS.'
      );
      return;
    }

    // Log the command being dispatched
    const robotId = connection.connectedRobot?.id;
    const robotName = connection.connectedRobot?.name;
    auditLogger.logCommand(options.typeKey, robotId, robotName, {
      request: options.request
    });

    // If the active robot profile overrides the ROS service name for this typeKey,
    // route the call through that name (e.g. K1's `change_mode` instead of `mode`).
    const profileServiceName = currentProfile?.services?.[options.typeKey];
    const defaultServiceName = servicesMessages[options.typeKey];
    const resolvedOptions: ServiceOptions =
      profileServiceName && profileServiceName !== defaultServiceName
        ? { ...options, serviceNameOverride: profileServiceName }
        : options;

    const serviceFactory = new ROSServiceFactory(connection.ros);

    serviceFactory.callServiceWithCallback(resolvedOptions);
  }
  return dispatchAction;
}
