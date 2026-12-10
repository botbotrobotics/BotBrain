import type { TranslationStructure } from '../types';
import { sidebar } from './sidebar';
import { notifications } from './notifications';
import { robotControls } from './robotControls';
import { robotModes } from './robotModes';
import { chat } from './chat';
import { login } from './login';
import { robotOffline } from './robotOffline';
import { robotData } from './robotData';
import { robotCams } from './robotCams';
import { chatHeader } from './chatHeader';
import { connectionPopup } from './connectionPopup';
import { robotHeader } from './robotHeader';
import { actionButtons } from './actionButtons';
import { myUI } from './myUI';
import { settings } from './settings';
import { profile } from './profile';
import { common } from './common';
import { botbrain } from './botbrain';
import { confirmationDialog } from './confirmationDialog';
import { fleet } from './fleet';
import { localizationGate } from './localizationGate';
import { mapsPage } from './mapsPage';
import { nav } from './nav';
import { pageTitles } from './pageTitles';
import { aiPage } from './aiPage';
import { health } from './health';
import { auditPage } from './auditPage';
import { dashboardPage } from './dashboardPage';
import { waypointsPage } from './waypointsPage';

export const zhTranslations = {
  sidebar,
  notifications,
  robotControls,
  robotModes,
  chat,
  login,
  robotOffline,
  robotData,
  robotCams,
  chatHeader,
  connectionPopup,
  robotHeader,
  actionButtons,
  myUI,
  settings,
  profile,
  common,
  botbrain,
  confirmationDialog,
  fleet,
  localizationGate,
  mapsPage,
  nav,
  pageTitles,
  aiPage,
  health,
  auditPage,
  dashboardPage,
  waypointsPage,
} as const satisfies TranslationStructure;
