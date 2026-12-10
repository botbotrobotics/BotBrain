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
import { health } from './health';
import { pageTitles } from './pageTitles';
import { mapsPage } from './mapsPage';
import { auditPage } from './auditPage';
import { nav } from './nav';
import { dashboardPage } from './dashboardPage';
import { aiPage } from './aiPage';
import { waypointsPage } from './waypointsPage';
import { localizationGate } from './localizationGate';

export const ptTranslations = {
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
  health,
  pageTitles,
  mapsPage,
  auditPage,
  nav,
  dashboardPage,
  aiPage,
  waypointsPage,
  localizationGate,
} as const satisfies TranslationStructure;
