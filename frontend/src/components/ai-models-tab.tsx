'use client';
import { Pause } from 'lucide-react';
import RosCameraImg from '@/components/ros-camera-img';
import YoloSettingsPanel from '@/components/yolo-settings-panel';
import YoloDetectionsList from '@/components/yolo-detections-list';
import { useYoloControl } from '@/hooks/ros/useYoloControl';
export default function AIModelsTab() {
    const { state: yoloState } = useYoloControl();
    return (<div className="h-full flex flex-col">
      <div className="flex items-center justify-between mb-4 flex-shrink-0">
        <h2 className="text-lg font-semibold text-gray-800 dark:text-white">
          YOLO Detection Settings
        </h2>
      </div>

      {/* Two-Column Layout - 50/50 split */}
      <div className="flex-1 min-h-0 grid grid-cols-1 lg:grid-cols-2 gap-4">
        {/* Left Panel - Settings */}
        <div className="min-h-0 bg-gray-50 dark:bg-botbot-darkest/50 rounded-lg overflow-hidden overflow-y-auto">
          <YoloSettingsPanel />
        </div>

        {/* Right Panel - Live Stream */}
        <div className="min-h-0 flex flex-col">
          <h3 className="text-base font-medium text-gray-700 dark:text-gray-300 mb-2 flex-shrink-0">
            Live Stream
          </h3>
          <div className="relative flex-1 min-h-0 rounded-lg overflow-hidden">
            <RosCameraImg cameraType="yolo" topicName="/yolo/image_compressed" offlineMsg="YOLO stream offline"/>
            {!yoloState.inferenceOn && (<div className="absolute top-2 left-2 z-10 flex items-center gap-1.5 px-2.5 py-1 rounded-md bg-black/70 text-white text-xs">
                <Pause className="w-3.5 h-3.5"/>
                Inference paused — stream frozen
              </div>)}
          </div>
          <YoloDetectionsList className="mt-2 h-40 flex-shrink-0"/>
        </div>
      </div>
    </div>);
}
