import type { Metadata, Viewport } from 'next';
import { Work_Sans } from 'next/font/google';
import './globals.css';
import { RobotConnectionProvider } from '../contexts/RobotConnectionContext';
// import { ROS2SimulatorProvider } from '@/utils/ros/ros2-simulator-provider';
import { NotificationsProvider } from '../contexts/NotificationsContext';
import { SupabaseProvider } from '@/contexts/SupabaseProvider';
import { RoleProvider } from '@/contexts/RoleContext';
import { LanguageProvider } from '@/contexts/LanguageContext';
import { ThemeProvider } from '@/contexts/ThemeContext';
import { SpeedModeProvider } from '@/contexts/SpeedModeContext';
import PopupsContainer from '@/components/popups-container';
import { HeaderProvider } from '@/contexts/HeaderContext';
import { NavPreferencesProvider } from '@/contexts/NavPreferencesContext';
import { RobotCustomModeProvider } from '@/contexts/RobotCustomModesContext';
import { RobotProfileProvider } from '@/contexts/RobotProfileContext';
import { ConfirmationDialogProvider } from '@/contexts/ConfirmationDialogContext';
import { ActiveWaypointProvider } from '@/contexts/ActiveWaypointContext';
import { ActiveCommandProvider } from '@/contexts/ActiveCommandContext';
import { NavigationTargetsProvider } from '@/contexts/NavigationTargetsContext';
import { G1GestureErrorToast } from '@/components/ui/bottom-toast';
import { LocalizationConfidenceProvider } from '@/contexts/LocalizationConfidenceContext';
import { LocalizationGateProvider } from '@/contexts/LocalizationGateContext';
import { LocalizationGateDialog } from '@/components/ui/localization-gate-dialog';
import ChunkErrorReloader from '@/components/chunk-error-reloader';
// Import ROSLIB extensions for CBOR support
import '@/interfaces/RosLibExtensions';
const workSans = Work_Sans({
    subsets: ['latin'],
    weight: ['400', '500', '600', '700'],
    variable: '--font-work-sans',
    display: 'swap',
});
export const metadata: Metadata = {
    title: 'BotBrain',
    description: 'BotBrain - Robotics Command and Control System',
    icons: {
        icon: '/favicon.ico',
        apple: '/apple-touch-icon.png',
    },
    openGraph: {
        title: 'BotBrain',
        description: 'BotBrain - Robotics Command and Control System',
        type: 'website',
    },
    twitter: {
        card: 'summary',
        title: 'BotBrain',
        description: 'BotBrain - Robotics Command and Control System',
    },
};
export const viewport: Viewport = {
    width: 'device-width',
    initialScale: 1,
    maximumScale: 5,
    userScalable: true,
    // Required for env(safe-area-inset-*) to resolve on iOS notch devices
    viewportFit: 'cover',
};
export default function RootLayout({ children, }: Readonly<{
    children: React.ReactNode;
}>) {
    return (<html lang="en" className="h-full">
      <body className={`${workSans.variable} ${workSans.className} antialiased h-full m-0 p-0`}>
        <SupabaseProvider>
          <RoleProvider>
          <ThemeProvider>
            <SpeedModeProvider>
              <NotificationsProvider>
                <LanguageProvider>
                  <RobotConnectionProvider>
                  <LocalizationConfidenceProvider>
                  <RobotProfileProvider>
                    <RobotCustomModeProvider>
                      <ActiveWaypointProvider>
                      <ActiveCommandProvider>
                        <NavigationTargetsProvider>
                          <ConfirmationDialogProvider>
                          <LocalizationGateProvider>
                            <NavPreferencesProvider>
                            <HeaderProvider>
                              {children}
                              <PopupsContainer />
                              <G1GestureErrorToast />
                              <LocalizationGateDialog />
                            </HeaderProvider>
                            </NavPreferencesProvider>
                          </LocalizationGateProvider>
                          </ConfirmationDialogProvider>
                        </NavigationTargetsProvider>
                      </ActiveCommandProvider>
                      </ActiveWaypointProvider>
                    </RobotCustomModeProvider>
                  </RobotProfileProvider>
                  </LocalizationConfidenceProvider>
                  </RobotConnectionProvider>
                </LanguageProvider>
              </NotificationsProvider>
            </SpeedModeProvider>
          </ThemeProvider>
          </RoleProvider>
        </SupabaseProvider>
        <ChunkErrorReloader />
      </body>
    </html>);
}
