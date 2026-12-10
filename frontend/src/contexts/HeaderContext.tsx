'use client';

import React, {
  createContext,
  useState,
  useContext,
  useEffect,
  ReactNode,
} from 'react';
import { CommandBarDock, getConfig, setConfig } from '@/utils/config';

/**
 * Where the Extras panel was opened from, so it can open next to that spot:
 * a header tab, the ☰ tabs menu button, or the pinned tabs side bar.
 */
export type ExtrasAnchor = 'header' | 'menu' | 'side';

interface HeaderTypeContextData {
  navMenuCollapsed: boolean;
  chatPopupOpen: boolean;
  joystickEnabled: boolean;
  joystickXZOnly: boolean;
  extrasBarVisible: boolean;
  extrasAnchor: ExtrasAnchor;
  commandBarPinned: boolean;
  commandBarDock: CommandBarDock;
  updateNavMenuCollapsed: (newValue: boolean) => void;
  setChatPopupOpen: (newValue: boolean) => void;
  setJoystickEnabled: (newValue: boolean) => void;
  setJoystickXZOnly: (newValue: boolean) => void;
  setExtrasBarVisible: (newValue: boolean) => void;
  setExtrasAnchor: (newValue: ExtrasAnchor) => void;
  setCommandBarPinned: (newValue: boolean) => void;
  setCommandBarDock: (newValue: CommandBarDock) => void;
}

const HeaderContext = createContext<HeaderTypeContextData | undefined>(
  undefined
);

export const HeaderProvider: React.FC<{ children: ReactNode }> = ({
  children,
}) => {
  const [navMenuCollapsed, setNavMenuCollapsed] = useState<boolean>(false);
  const [chatPopupOpen, setChatPopupOpen] = useState<boolean>(false);
  const [joystickEnabled, setJoystickEnabled] = useState<boolean>(false);
  const [joystickXZOnly, setJoystickXZOnlyState] = useState<boolean>(false);
  const [extrasBarVisible, setExtrasBarVisible] = useState<boolean>(false);
  const [extrasAnchor, setExtrasAnchor] = useState<ExtrasAnchor>('header');
  // Live here rather than in the bar so they survive page changes (each
  // section layout remounts the bar). Saved, so they also survive reloads.
  // Initial values match the config defaults.
  const [commandBarPinned, setCommandBarPinnedState] = useState<boolean>(false);
  const [commandBarDock, setCommandBarDockState] = useState<CommandBarDock>('right');

  // Loaded after mount so SSR and first client render agree
  useEffect(() => {
    setJoystickXZOnlyState(getConfig('joystickXZOnly'));
    setCommandBarPinnedState(getConfig('commandBarPinned'));
    setCommandBarDockState(getConfig('commandBarDock'));
  }, []);

  const updateNavMenuCollapsed = (newValue: boolean) => {
    setNavMenuCollapsed(newValue);
  };

  const setJoystickXZOnly = (newValue: boolean) => {
    setJoystickXZOnlyState(newValue);
    setConfig('joystickXZOnly', newValue);
  };

  const setCommandBarPinned = (newValue: boolean) => {
    setCommandBarPinnedState(newValue);
    setConfig('commandBarPinned', newValue);
  };

  const setCommandBarDock = (newValue: CommandBarDock) => {
    setCommandBarDockState(newValue);
    setConfig('commandBarDock', newValue);
  };

  return (
    <HeaderContext.Provider
      value={{
        navMenuCollapsed,
        chatPopupOpen,
        joystickEnabled,
        joystickXZOnly,
        extrasBarVisible,
        extrasAnchor,
        commandBarPinned,
        commandBarDock,
        updateNavMenuCollapsed,
        setChatPopupOpen,
        setJoystickEnabled,
        setJoystickXZOnly,
        setExtrasBarVisible,
        setExtrasAnchor,
        setCommandBarPinned,
        setCommandBarDock,
      }}
    >
      {children}
    </HeaderContext.Provider>
  );
};

export const useHeader = (): HeaderTypeContextData => {
  const context = useContext(HeaderContext);
  if (!context) {
    throw new Error('useHeader must be used within a HeaderProvider');
  }
  return context;
};
