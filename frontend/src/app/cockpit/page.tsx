import MapsAndCams from '@/components/robot-cams';
import CockpitLeftColumn from '@/components/cockpit/cockpit-left-column';
import MobileCockpit from '@/components/cockpit/mobile/MobileCockpit';
import BreakpointSwitch from '@/components/cockpit/BreakpointSwitch';
import CockpitClient from './cockpit-client';

// Force dynamic rendering to prevent static generation issues
export const dynamic = 'force-dynamic';

export default async function RobotHome() {
  return (
    <CockpitClient>
      <BreakpointSwitch
        // Desktop layout (xl and up - 1280px+)
        desktop={
          <>
            {/* Left column (30%) - data + flows + places + chat */}
            <CockpitLeftColumn />

            {/* Right column (70%) - 3D viz + cams; robot commands live in the
                floating RobotCommandBar */}
            <div className="flex-1 min-w-0 pt-4 flex flex-col justify-center h-full overflow-auto pb-1 pl-1 pr-4">
              <div className="w-full h-full overflow-auto">
                <MapsAndCams />
              </div>
            </div>
          </>
        }
        // Tablet layout (md to xl - 768px to 1280px) - FPV, scaled up
        tablet={<MobileCockpit variant="tablet" />}
        // Mobile layout (below md - below 768px) - FPV immersive
        phone={<MobileCockpit />}
      />
    </CockpitClient>
  );
}
