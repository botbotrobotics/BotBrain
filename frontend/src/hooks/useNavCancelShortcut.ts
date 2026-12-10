'use client';

import { useActiveCommand } from '@/contexts/ActiveCommandContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import { useControlPermission } from '@/hooks/useControlPermission';

/**
 * The command bar's cancel button for a movement the robot is running while
 * the screen that sent it is closed: whether it shows, its tooltip, and the
 * cancel itself. On the sending screen its own Stop takes over.
 */
export default function useNavCancelShortcut() {
  const { ros, command, isOriginVisible, cancel } = useActiveCommand();
  const { t } = useLanguage();
  const { dispatch } = useNotifications();
  const { canControl } = useControlPermission();

  const visible = !!ros && !!command && !isOriginVisible;

  let label = t('robotControls', 'cancelNavGeneric');
  if (command?.label) {
    const key =
      command.kind === 'route' ? 'cancelNavRoute' : command.kind === 'path' ? 'cancelNavPath' : 'cancelNavPlace';
    label = t('robotControls', key).replace('{name}', command.label);
  } else if (command?.kind === 'goal') {
    label = t('robotControls', 'cancelNavGoal');
  }

  const onCancel = () => {
    const name = command?.label ?? '';
    if (!cancel()) return;
    dispatch({
      type: 'ADD_NOTIFICATION',
      payload: { type: 'info', title: t('robotControls', 'navigationCancelled'), message: name },
    });
  };

  return { visible, label, canControl, onCancel };
}
