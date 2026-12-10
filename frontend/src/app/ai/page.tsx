'use client';

import { useState, useEffect } from 'react';
import { useLanguage } from '@/contexts/LanguageContext';
import RecentDetectionsTab from '@/components/recent-detections-tab';
import AIModelsTab from '@/components/ai-models-tab';
import { History, Cpu } from 'lucide-react';
import { cn } from '@/utils/cn';

type AITab = 'detections' | 'models';

export default function AIPage() {
  const { t } = useLanguage();
  const [activeTab, setActiveTab] = useState<AITab>('models');

  useEffect(() => {
    document.title = t('pageTitles', 'ai');
  }, [t]);

  return (
    <div className="w-full h-[calc(100vh-56px-24px)] flex flex-col">
      {/* Header */}
      <div className="px-4 pt-4 pb-2 flex-shrink-0">
        <div className="flex items-center justify-between">
          <div>
            <h1 className="text-2xl font-bold text-gray-800 dark:text-white">
              {t('aiPage', 'pageTitle')}
            </h1>
            <p className="text-sm text-gray-600 dark:text-gray-400">
              {t('aiPage', 'pageDescription')}
            </p>
          </div>

          {/* Tab Navigation */}
          <div className="flex bg-gray-100 dark:bg-botbot-darker rounded-lg p-1">
            <button
              onClick={() => setActiveTab('models')}
              className={cn(
                "flex items-center gap-2 px-4 py-2 text-sm font-medium rounded-md transition-all duration-200",
                activeTab === 'models'
                  ? "bg-white dark:bg-botbot-dark text-purple-600 dark:text-purple-400 shadow-sm"
                  : "text-gray-600 dark:text-gray-400 hover:text-gray-800 dark:hover:text-gray-200"
              )}
            >
              <Cpu className="w-4 h-4" />
              {t('aiPage', 'aiModels')}
            </button>
            <button
              onClick={() => setActiveTab('detections')}
              className={cn(
                "flex items-center gap-2 px-4 py-2 text-sm font-medium rounded-md transition-all duration-200",
                activeTab === 'detections'
                  ? "bg-white dark:bg-botbot-dark text-purple-600 dark:text-purple-400 shadow-sm"
                  : "text-gray-600 dark:text-gray-400 hover:text-gray-800 dark:hover:text-gray-200"
              )}
            >
              <History className="w-4 h-4" />
              {t('aiPage', 'recentDetections')}
            </button>
          </div>
        </div>
      </div>

      {/* Tab Content */}
      <div className="flex-1 px-4 pb-4 min-h-0">
        <div className="h-full bg-white/5 dark:bg-botbot-darker/50 backdrop-blur-sm rounded-lg p-4">
          {activeTab === 'detections' ? (
            <RecentDetectionsTab />
          ) : (
            <AIModelsTab />
          )}
        </div>
      </div>
    </div>
  );
}
