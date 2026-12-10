'use client';

import { useState, useEffect, useMemo, useCallback } from 'react';
import { Search, Loader2, Check, AlertCircle, X, Camera } from 'lucide-react';
import { cn } from '@/utils/cn';
import { useYoloControl } from '@/hooks/ros/useYoloControl';
import { useNotifications } from '@/contexts/NotificationsContext';
import { YOLO_CLASSES, ALL_CLASSES } from '@/utils/yolo-classes';

interface YoloSettingsPanelProps {
  onSettingsApplied?: () => void;
}

interface ToggleRowProps {
  label: string;
  caption: string;
  enabled: boolean;
  pending: boolean;
  disabled: boolean;
  onToggle: () => void;
}

function ToggleRow({ label, caption, enabled, pending, disabled, onToggle }: ToggleRowProps) {
  return (
    <div className="flex items-center justify-between gap-3">
      <div className="min-w-0">
        <p className="text-sm font-medium text-gray-700 dark:text-gray-300">{label}</p>
        <p className="text-xs text-gray-500 dark:text-gray-400">{caption}</p>
      </div>
      <button
        onClick={onToggle}
        disabled={disabled || pending}
        className={cn(
          'relative inline-flex h-6 w-11 flex-shrink-0 items-center rounded-full transition-colors',
          enabled ? 'bg-purple-600' : 'bg-gray-300 dark:bg-gray-600',
          (disabled || pending) && 'opacity-50 cursor-not-allowed'
        )}
      >
        {pending ? (
          <Loader2 className="absolute left-1/2 -translate-x-1/2 w-3 h-3 animate-spin text-white" />
        ) : (
          <span
            className={cn(
              'inline-block h-4 w-4 transform rounded-full bg-white transition-transform',
              enabled ? 'translate-x-6' : 'translate-x-1'
            )}
          />
        )}
      </button>
    </div>
  );
}

export default function YoloSettingsPanel({ onSettingsApplied }: YoloSettingsPanelProps) {
  const {
    state,
    pending,
    lastError,
    isConnected,
    setInference,
    setTracking,
    setContinuousUpload,
    takeSnapshot,
    applyFilterSettings,
    clearError,
  } = useYoloControl();
  const { dispatch } = useNotifications();

  const [minConfidence, setMinConfidence] = useState(state.minConfidence);
  const [selectedObjects, setSelectedObjects] = useState<Set<string>>(
    () => new Set(state.classFilter)
  );
  const [searchQuery, setSearchQuery] = useState('');
  const [success, setSuccess] = useState(false);

  // Re-sync local edits with the store when it moves underneath us — after an
  // apply (same values, no visible change) or a robot switch (reset to boot
  // defaults). There is no state-query service, so this mirror is all we have.
  useEffect(() => {
    setMinConfidence(state.minConfidence);
    setSelectedObjects(new Set(state.classFilter));
  }, [state.minConfidence, state.classFilter]);

  const notify = useCallback(
    (type: 'success' | 'error' | 'info' | 'warning', message: string) => {
      dispatch({
        type: 'ADD_NOTIFICATION',
        payload: { title: 'YOLO', type, message },
      });
    },
    [dispatch]
  );

  // Filter classes based on search
  const filteredCategories = useMemo(() => {
    if (!searchQuery.trim()) return YOLO_CLASSES;

    const query = searchQuery.toLowerCase();
    const result: typeof YOLO_CLASSES = {};

    Object.entries(YOLO_CLASSES).forEach(([category, items]) => {
      const filtered = items.filter(
        item => item.name.toLowerCase().includes(query) || item.id.toString().includes(query)
      );
      if (filtered.length > 0) {
        result[category] = filtered;
      }
    });

    return result;
  }, [searchQuery]);

  const hasChanges = useMemo(() => {
    const confChanged = Math.abs(minConfidence - state.minConfidence) > 0.001;
    const stored = new Set(state.classFilter);
    const classesChanged =
      selectedObjects.size !== stored.size ||
      Array.from(selectedObjects).some(name => !stored.has(name));
    return confChanged || classesChanged;
  }, [minConfidence, selectedObjects, state.minConfidence, state.classFilter]);

  const toggleObject = useCallback((name: string) => {
    setSelectedObjects(prev => {
      const next = new Set(prev);
      if (next.has(name)) {
        next.delete(name);
      } else {
        next.add(name);
      }
      return next;
    });
  }, []);

  const selectAll = useCallback(() => {
    setSelectedObjects(new Set(ALL_CLASSES.map(c => c.name)));
  }, []);

  const clearAll = useCallback(() => {
    setSelectedObjects(new Set());
  }, []);

  const handleInferenceToggle = async () => {
    const next = !state.inferenceOn;
    try {
      const response = await setInference(next);
      notify('success', response.message || `Inference ${next ? 'enabled' : 'disabled'}`);
    } catch (error) {
      notify(
        'error',
        error instanceof Error ? error.message : 'Failed to toggle inference'
      );
    }
  };

  const handleTrackingToggle = async () => {
    const next = !state.trackingOn;
    try {
      await setTracking(next);
      notify(
        next ? 'info' : 'success',
        next
          ? 'Tracking enabled — track IDs and upload dedupe were reset'
          : 'Tracking disabled'
      );
    } catch (error) {
      notify(
        'error',
        error instanceof Error ? error.message : 'Failed to toggle tracking'
      );
    }
  };

  const handleUploadToggle = async () => {
    const next = !state.uploadOn;
    try {
      const response = await setContinuousUpload(next);
      notify('success', response.message || `Upload ${next ? 'enabled' : 'disabled'}`);
    } catch (error) {
      notify(
        'error',
        error instanceof Error ? error.message : 'Failed to toggle upload'
      );
    }
  };

  const handleSnapshot = async () => {
    try {
      const response = await takeSnapshot();
      notify('success', response.message || 'Snapshot uploaded');
    } catch (error) {
      notify(
        'error',
        error instanceof Error ? error.message : 'Snapshot may not have completed'
      );
    }
  };

  const handleApply = async () => {
    clearError();
    try {
      await applyFilterSettings({
        minConfidence,
        classFilter: Array.from(selectedObjects),
      });
      setSuccess(true);
      onSettingsApplied?.();

      // Clear success after a delay
      setTimeout(() => {
        setSuccess(false);
      }, 3000);
    } catch (error) {
      notify(
        'error',
        error instanceof Error ? error.message : 'Failed to apply settings'
      );
    }
  };

  // Get confidence color based on value
  const getConfidenceColor = (value: number) => {
    if (value >= 0.9) return 'bg-green-500';
    if (value >= 0.7) return 'bg-yellow-500';
    return 'bg-orange-500';
  };

  return (
    <div className="h-full flex flex-col p-4 overflow-y-auto custom-scrollbar">
      {/* Header */}
      <div className="flex-shrink-0 mb-4">
        <h3 className="text-lg font-semibold text-gray-900 dark:text-white">
          YOLO Settings
        </h3>
        <p className="text-sm text-gray-500 dark:text-gray-400 mt-1">
          Runtime controls and upload filters for the YOLO node
        </p>
      </div>

      {/* Connection Warning */}
      {!isConnected && (
        <div className="flex-shrink-0 mb-4 flex items-center gap-3 p-3 bg-yellow-50 dark:bg-yellow-900/20 border border-yellow-200 dark:border-yellow-800 rounded-lg">
          <AlertCircle className="w-5 h-5 text-yellow-600 dark:text-yellow-400 flex-shrink-0" />
          <p className="text-sm text-yellow-700 dark:text-yellow-300">
            Robot is not connected. Connect to control the YOLO node.
          </p>
        </div>
      )}

      <div className="flex-1 space-y-5">
        {/* Runtime Controls Section */}
        <div className="space-y-3">
          <label className="text-sm font-medium text-gray-700 dark:text-gray-300">
            Runtime
          </label>
          <div className="space-y-3 p-3 border border-gray-200 dark:border-gray-700 rounded-lg">
            <ToggleRow
              label="Inference"
              caption={
                state.inferenceOn
                  ? 'Publishing annotated stream and detections'
                  : 'Stream and detections are paused'
              }
              enabled={state.inferenceOn}
              pending={pending.inference}
              disabled={!isConnected}
              onToggle={handleInferenceToggle}
            />
            <ToggleRow
              label="Tracking (BoT-SORT)"
              caption="On: stable IDs, ~3 Hz · Off: ~10 Hz, no IDs"
              enabled={state.trackingOn}
              pending={pending.tracking}
              disabled={!isConnected || pending.upload || pending.snapshot}
              onToggle={handleTrackingToggle}
            />
            {state.trackingOn ? (
              <ToggleRow
                label="Continuous upload"
                caption="One annotated photo per new track — class filter applies"
                enabled={state.uploadOn}
                pending={pending.upload}
                disabled={!isConnected || pending.tracking}
                onToggle={handleUploadToggle}
              />
            ) : (
              <div className="flex items-center justify-between gap-3">
                <div className="min-w-0">
                  <p className="text-sm font-medium text-gray-700 dark:text-gray-300">
                    Snapshot
                  </p>
                  <p className="text-xs text-gray-500 dark:text-gray-400">
                    Tracking is off — uploads a single annotated photo
                  </p>
                </div>
                <button
                  onClick={handleSnapshot}
                  disabled={!isConnected || pending.snapshot || pending.tracking}
                  className={cn(
                    'flex items-center gap-1.5 px-3 py-1.5 text-xs font-medium text-white rounded-lg transition-colors flex-shrink-0',
                    !isConnected || pending.snapshot || pending.tracking
                      ? 'bg-purple-400 cursor-not-allowed'
                      : 'bg-purple-600 hover:bg-purple-700'
                  )}
                >
                  {pending.snapshot ? (
                    <>
                      <Loader2 className="w-3.5 h-3.5 animate-spin" />
                      Uploading…
                    </>
                  ) : (
                    <>
                      <Camera className="w-3.5 h-3.5" />
                      Take snapshot
                    </>
                  )}
                </button>
              </div>
            )}
          </div>
        </div>

        {/* Minimum Confidence Section */}
        <div className="space-y-3">
          <div className="flex items-center justify-between">
            <label className="text-sm font-medium text-gray-700 dark:text-gray-300">
              Minimum Confidence
            </label>
            <span className={cn(
              "px-2.5 py-1 rounded-full text-sm font-medium text-white",
              getConfidenceColor(minConfidence)
            )}>
              {Math.round(minConfidence * 100)}%
            </span>
          </div>
          <div className="space-y-2">
            <input
              type="range"
              min="0"
              max="1"
              step="0.01"
              value={minConfidence}
              onChange={(e) => setMinConfidence(parseFloat(e.target.value))}
              className="w-full h-2 bg-gray-200 dark:bg-botbot-dark rounded-lg appearance-none cursor-pointer accent-purple-600"
            />
            <div className="flex justify-between text-xs text-gray-500 dark:text-gray-400">
              <span>0%</span>
              <span>50%</span>
              <span>100%</span>
            </div>
          </div>
          <p className="text-xs text-gray-500 dark:text-gray-400">
            Detections below this confidence are dropped — applies to detection and upload
          </p>
        </div>

        {/* Upload Class Filter Section */}
        <div className="space-y-3">
          <div className="flex items-center justify-between">
            <label className="text-sm font-medium text-gray-700 dark:text-gray-300">
              Upload Class Filter
            </label>
            <div className="flex items-center gap-2">
              <span className="text-xs text-gray-500 dark:text-gray-400">
                {selectedObjects.size === 0 ? 'All classes' : `${selectedObjects.size} selected`}
              </span>
              <button
                onClick={selectAll}
                className="text-xs px-2 py-1 text-purple-600 dark:text-purple-400 hover:bg-purple-50 dark:hover:bg-purple-900/20 rounded transition-colors"
              >
                Select All
              </button>
              <button
                onClick={clearAll}
                className="text-xs px-2 py-1 text-gray-600 dark:text-gray-400 hover:bg-gray-100 dark:hover:bg-botbot-dark rounded transition-colors"
              >
                Clear
              </button>
            </div>
          </div>

          {/* Search */}
          <div className="relative">
            <Search className="absolute left-3 top-1/2 -translate-y-1/2 w-4 h-4 text-gray-400" />
            <input
              type="text"
              placeholder="Search objects..."
              value={searchQuery}
              onChange={(e) => setSearchQuery(e.target.value)}
              className="w-full pl-10 pr-4 py-2 text-sm border border-gray-200 dark:border-gray-700 rounded-lg bg-white dark:bg-botbot-dark focus:outline-none focus:ring-2 focus:ring-purple-500 dark:focus:ring-purple-400"
            />
          </div>

          {/* Selected Objects Chips */}
          {selectedObjects.size > 0 && (
            <div className="flex flex-wrap gap-2">
              {Array.from(selectedObjects).slice(0, 8).map(name => (
                <span
                  key={name}
                  className="inline-flex items-center gap-1 px-2 py-1 bg-purple-100 dark:bg-purple-900/30 text-purple-700 dark:text-purple-300 rounded-full text-xs"
                >
                  {name}
                  <button
                    onClick={() => toggleObject(name)}
                    className="hover:text-purple-900 dark:hover:text-purple-100"
                  >
                    <X className="w-3 h-3" />
                  </button>
                </span>
              ))}
              {selectedObjects.size > 8 && (
                <span className="px-2 py-1 text-xs text-gray-500 dark:text-gray-400">
                  +{selectedObjects.size - 8} more
                </span>
              )}
            </div>
          )}

          {/* Categories Grid */}
          <div className="max-h-60 overflow-y-auto border border-gray-200 dark:border-gray-700 rounded-lg">
            {Object.entries(filteredCategories).map(([category, items]) => (
              <div key={category} className="border-b border-gray-100 dark:border-gray-800 last:border-0">
                <div className="px-3 py-2 bg-gray-50 dark:bg-botbot-dark/50 text-xs font-medium text-gray-600 dark:text-gray-400 uppercase tracking-wide">
                  {category}
                </div>
                <div className="p-2 flex flex-wrap gap-1.5">
                  {items.map(item => (
                    <button
                      key={item.id}
                      onClick={() => toggleObject(item.name)}
                      className={cn(
                        "px-2.5 py-1 text-xs rounded-md transition-colors",
                        selectedObjects.has(item.name)
                          ? "bg-purple-600 text-white"
                          : "bg-gray-100 dark:bg-botbot-dark text-gray-700 dark:text-gray-300 hover:bg-gray-200 dark:hover:bg-botbot-darker"
                      )}
                    >
                      {item.name}
                    </button>
                  ))}
                </div>
              </div>
            ))}
            {Object.keys(filteredCategories).length === 0 && (
              <div className="p-4 text-center text-sm text-gray-500 dark:text-gray-400">
                No objects match your search
              </div>
            )}
          </div>

          <p className="text-xs text-gray-500 dark:text-gray-400">
            Filters only what gets uploaded to the database — the model still detects
            everything. Empty = all classes.
          </p>
        </div>
      </div>

      {/* Footer */}
      <div className="flex-shrink-0 mt-4 pt-4 border-t border-gray-200 dark:border-gray-700">
        {/* Error Message */}
        {lastError && (
          <div className="flex items-center gap-2 mb-3 p-3 bg-red-50 dark:bg-red-900/20 border border-red-200 dark:border-red-800 rounded-lg">
            <AlertCircle className="w-4 h-4 text-red-600 dark:text-red-400 flex-shrink-0" />
            <p className="text-sm text-red-700 dark:text-red-300">{lastError}</p>
          </div>
        )}

        {/* Success Message */}
        {success && (
          <div className="flex items-center gap-2 mb-3 p-3 bg-green-50 dark:bg-green-900/20 border border-green-200 dark:border-green-800 rounded-lg">
            <Check className="w-4 h-4 text-green-600 dark:text-green-400 flex-shrink-0" />
            <p className="text-sm text-green-700 dark:text-green-300">Settings applied successfully!</p>
          </div>
        )}

        <button
          onClick={handleApply}
          disabled={pending.apply || !isConnected || !hasChanges}
          className={cn(
            "w-full flex items-center justify-center gap-2 px-4 py-2.5 text-sm font-medium text-white rounded-lg transition-colors",
            pending.apply || !isConnected || !hasChanges
              ? "bg-purple-400 cursor-not-allowed"
              : "bg-purple-600 hover:bg-purple-700"
          )}
        >
          {pending.apply ? (
            <>
              <Loader2 className="w-4 h-4 animate-spin" />
              Applying...
            </>
          ) : hasChanges ? (
            'Apply Settings'
          ) : (
            'No changes to apply'
          )}
        </button>
      </div>
    </div>
  );
}
