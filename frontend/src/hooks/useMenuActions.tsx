'use client';

import toggleFullscreen from '@/utils/toggle-fullscreen';
import { useHeader } from '../contexts/HeaderContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { MenuActionType, MenuActionTypeName } from '../types/RobotActionTypes';
import { useSafeNavigation } from './useSafeNavigation';
import { useEffect, useState } from 'react';

export default function useMenuActions(): Record<
  MenuActionTypeName,
  MenuActionType
> {
  const header = useHeader();
  const { navigate } = useSafeNavigation();
  const { t } = useLanguage();
  const [isDarkMode, setIsDarkMode] = useState(false);

  // Check for dark mode from DOM
  useEffect(() => {
    const checkDarkMode = () => {
      setIsDarkMode(document.documentElement.classList.contains('dark'));
    };

    // Initial check
    checkDarkMode();

    // Observe changes to the dark class
    const observer = new MutationObserver(checkDarkMode);
    observer.observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['class'],
    });

    return () => observer.disconnect();
  }, []);

  const getDarkModeFolder = () => {
    return `${isDarkMode ? 'white/' : ''}`;
  };

  return {
    expandContainer: {
      label: t('nav', 'expandContainer'),
      icon: `${getDarkModeFolder()}expand`,
      action: () => alert(t('nav', 'expandContainer')),
    },
    dashboard: {
      label: t('nav', 'dashboard'),
      icon: `${getDarkModeFolder()}home`,
      action: () => navigate('/dashboard'),
    },
    fleet: {
      label: t('nav', 'fleet'),
      icon: `${getDarkModeFolder()}network`,
      action: () => navigate('/fleet'),
    },
    home: {
      label: t('nav', 'cockpit'),
      icon: `${getDarkModeFolder()}bot-home`,
      action: () => navigate('/cockpit'),
    },
    chart: {
      label: t('nav', 'chart'),
      icon: `${getDarkModeFolder()}chart`,
      action: () => navigate('/charts'),
    },
    chatMenu: {
      label: t('nav', 'chat'),
      icon: `${getDarkModeFolder()}chat`,
      action: () => header.setChatPopupOpen(!header.chatPopupOpen),
    },
    chatNew: {
      label: t('nav', 'newChat'),
      icon: `${getDarkModeFolder()}new-chat`,
      action: () => alert(t('nav', 'newChat')),
    },
    user: {
      label: t('nav', 'user'),
      icon: `${getDarkModeFolder()}user`,
      action: () => navigate('/profile'),
    },
    settings: {
      label: t('nav', 'settings'),
      icon: `${getDarkModeFolder()}settings`,
      action: () => navigate('/settings'),
    },
    help: {
      label: t('nav', 'help'),
      icon: `${getDarkModeFolder()}circle-help`,
      action: () => navigate('/help'),
    },
    mapEdit: {
      label: t('nav', 'mapEdit'),
      icon: `${getDarkModeFolder()}map`,
      action: () => navigate('/map-edit'),
    },
    labs: {
      label: t('nav', 'labs'),
      icon: `${getDarkModeFolder()}flask`,
      action: () => navigate('/labs'),
    },
    extras: {
      label: t('nav', 'extras'),
      icon: header.extrasBarVisible ? `${getDarkModeFolder()}chevron-down` : `${getDarkModeFolder()}chevron-up`,
      action: () => header.setExtrasBarVisible(!header.extrasBarVisible),
    },
    dPad: {
      label: t('nav', 'dPad'),
      icon: `${getDarkModeFolder()}dpad`,
      action: () => alert(t('nav', 'dPad')),
    },
    fullScreen: {
      label: t('nav', 'fullScreen'),
      icon: `${getDarkModeFolder()}expand`,
      action: () => {
        toggleFullscreen();
      },
    },
    menu: {
      label: t('nav', 'menu'),
      icon: `${getDarkModeFolder()}meatballs-menu`,
      iconDefaultSize: 15,
      action: () => alert(t('nav', 'menu')),
    },
    myUi: {
      label: t('nav', 'myUI'),
      icon: `${getDarkModeFolder()}layout`,
      action: () => navigate('/my-ui'),
    },
    botbrain: {
      label: t('nav', 'botbrain'),
      icon: `${getDarkModeFolder()}heart`,
      action: () => navigate('/botbrain'),
    },
    ai: {
      label: t('nav', 'ai'),
      icon: `${getDarkModeFolder()}brain`,
      action: () => navigate('/ai'),
    },
    maps: {
      label: t('nav', 'maps'),
      icon: `${getDarkModeFolder()}map`,
      action: () => navigate('/maps'),
    },
    waypoints: {
      label: t('nav', 'waypoints'),
      icon: `${getDarkModeFolder()}navigation`,
      action: () => navigate('/waypoints'),
    },
    flows: {
      label: t('nav', 'flows'),
      icon: `${getDarkModeFolder()}workflow`,
      action: () => navigate('/flow'),
    },
    admin: {
      label: t('nav', 'admin'),
      icon: `${getDarkModeFolder()}shield`,
      action: () => navigate('/admin'),
    },
  };
}
