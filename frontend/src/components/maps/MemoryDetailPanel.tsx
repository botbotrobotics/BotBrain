'use client';

import { useState, useEffect, useCallback } from 'react';
import { ArrowLeft, Save, Trash2, ChevronDown, ChevronUp, X, Plus, MapPin, Box, Loader2 } from 'lucide-react';
import { motion } from 'framer-motion';
import type { SpatialMemoryRow } from '@/services/spatial-memory';
import { getZoneColor } from '@/utils/pin-clustering';

const ZONE_OPTIONS = [
  'kitchen', 'hallway', 'office', 'bedroom', 'bathroom', 'living room',
  'garage', 'outdoor', 'warehouse', 'lab', 'lobby', 'corridor',
  'storage', 'meeting room', 'other',
];

interface MemoryDetailPanelProps {
  memory: SpatialMemoryRow;
  getImageUrl: (path: string) => Promise<string | null>;
  onBack: () => void;
  onSave: (fields: { description?: string; tags?: string[]; zone_label?: string | null }) => Promise<boolean>;
  onDelete: () => Promise<boolean>;
}

export default function MemoryDetailPanel({
  memory,
  getImageUrl,
  onBack,
  onSave,
  onDelete,
}: MemoryDetailPanelProps) {
  const [imageUrl, setImageUrl] = useState<string | null>(null);
  const [description, setDescription] = useState(memory.description);
  const [tags, setTags] = useState<string[]>(memory.tags || []);
  const [zoneLabel, setZoneLabel] = useState(memory.zone_label || '');
  const [newTag, setNewTag] = useState('');
  const [showObjects, setShowObjects] = useState(false);
  const [isEditing, setIsEditing] = useState(false);
  const [isSaving, setIsSaving] = useState(false);
  const [showDeleteConfirm, setShowDeleteConfirm] = useState(false);
  const [isDeleting, setIsDeleting] = useState(false);

  useEffect(() => {
    let cancelled = false;
    if (memory.image_path) {
      getImageUrl(memory.image_path).then(url => {
        if (!cancelled) setImageUrl(url);
      });
    }
    return () => { cancelled = true; };
  }, [memory.image_path, getImageUrl]);

  // Reset local state when memory changes
  useEffect(() => {
    setDescription(memory.description);
    setTags(memory.tags || []);
    setZoneLabel(memory.zone_label || '');
    setIsEditing(false);
  }, [memory.id]);

  const hasChanges = description !== memory.description ||
    JSON.stringify(tags) !== JSON.stringify(memory.tags || []) ||
    zoneLabel !== (memory.zone_label || '');

  const handleSave = useCallback(async () => {
    setIsSaving(true);
    try {
      const fields: { description?: string; tags?: string[]; zone_label?: string | null } = {};
      if (description !== memory.description) fields.description = description;
      if (JSON.stringify(tags) !== JSON.stringify(memory.tags || [])) fields.tags = tags;
      if (zoneLabel !== (memory.zone_label || '')) fields.zone_label = zoneLabel || null;
      await onSave(fields);
      setIsEditing(false);
    } finally {
      setIsSaving(false);
    }
  }, [description, tags, zoneLabel, memory, onSave]);

  const handleDelete = useCallback(async () => {
    setIsDeleting(true);
    try {
      await onDelete();
    } finally {
      setIsDeleting(false);
    }
  }, [onDelete]);

  const addTag = useCallback(() => {
    const tag = newTag.trim().toLowerCase();
    if (tag && !tags.includes(tag)) {
      setTags([...tags, tag]);
      setIsEditing(true);
    }
    setNewTag('');
  }, [newTag, tags]);

  const removeTag = useCallback((tag: string) => {
    setTags(tags.filter(t => t !== tag));
    setIsEditing(true);
  }, [tags]);

  const objects = memory.objects || [];

  return (
    <motion.div
      initial={{ x: 20, opacity: 0 }}
      animate={{ x: 0, opacity: 1 }}
      exit={{ x: 20, opacity: 0 }}
      transition={{ duration: 0.2 }}
      className="flex flex-col h-full"
    >
      {/* Header */}
      <button
        onClick={onBack}
        className="flex items-center gap-1.5 text-sm text-gray-500 dark:text-gray-400 hover:text-gray-700 dark:hover:text-gray-300 mb-3 transition-colors"
      >
        <ArrowLeft size={14} />
        Back to memories
      </button>

      <div className="flex-1 overflow-y-auto space-y-3 min-h-0 pr-0.5 custom-scrollbar">
        {/* Image */}
        {imageUrl && (
          <div className="w-full aspect-video rounded-xl overflow-hidden bg-gray-100 dark:bg-gray-800">
            <img src={imageUrl} alt="Memory capture" className="w-full h-full object-cover" />
          </div>
        )}

        {/* Description */}
        <div>
          <label className="text-[10px] uppercase tracking-wider text-gray-400 dark:text-gray-500 font-semibold">
            Description
          </label>
          <textarea
            value={description}
            onChange={(e) => { setDescription(e.target.value); setIsEditing(true); }}
            rows={3}
            className="w-full mt-1 p-2 text-xs bg-white dark:bg-gray-800/60 border border-gray-200 dark:border-gray-700 rounded-lg text-gray-700 dark:text-gray-300 focus:outline-none focus:ring-2 focus:ring-purple-500/30 focus:border-purple-400 resize-none transition-all"
          />
        </div>

        {/* Zone */}
        <div>
          <label className="text-[10px] uppercase tracking-wider text-gray-400 dark:text-gray-500 font-semibold">
            Zone
          </label>
          <select
            value={zoneLabel}
            onChange={(e) => { setZoneLabel(e.target.value); setIsEditing(true); }}
            className="w-full mt-1 p-2 text-xs bg-white dark:bg-gray-800/60 border border-gray-200 dark:border-gray-700 rounded-lg text-gray-700 dark:text-gray-300 focus:outline-none focus:ring-2 focus:ring-purple-500/30 focus:border-purple-400 transition-all"
          >
            <option value="">No zone</option>
            {ZONE_OPTIONS.map(z => (
              <option key={z} value={z}>{z}</option>
            ))}
          </select>
        </div>

        {/* Tags */}
        <div>
          <label className="text-[10px] uppercase tracking-wider text-gray-400 dark:text-gray-500 font-semibold">
            Tags
          </label>
          <div className="flex flex-wrap gap-1.5 mt-1.5">
            {tags.map(tag => (
              <span
                key={tag}
                className="inline-flex items-center gap-1 text-[10px] font-medium px-2 py-0.5 rounded-full bg-purple-100 dark:bg-purple-900/30 text-purple-600 dark:text-purple-400"
              >
                {tag}
                <button
                  onClick={() => removeTag(tag)}
                  className="hover:text-red-500 transition-colors"
                >
                  <X size={10} />
                </button>
              </span>
            ))}
            <div className="inline-flex items-center gap-0.5">
              <input
                type="text"
                value={newTag}
                onChange={(e) => setNewTag(e.target.value)}
                onKeyDown={(e) => e.key === 'Enter' && addTag()}
                placeholder="Add tag..."
                className="w-16 text-[10px] px-1.5 py-0.5 bg-transparent border border-dashed border-gray-300 dark:border-gray-600 rounded-full text-gray-600 dark:text-gray-400 placeholder-gray-400 focus:outline-none focus:border-purple-400"
              />
              {newTag && (
                <button onClick={addTag} className="text-purple-500 hover:text-purple-700">
                  <Plus size={12} />
                </button>
              )}
            </div>
          </div>
        </div>

        {/* Objects */}
        <div>
          <button
            onClick={() => setShowObjects(!showObjects)}
            className="flex items-center gap-1.5 text-[10px] uppercase tracking-wider text-gray-400 dark:text-gray-500 font-semibold hover:text-gray-600 dark:hover:text-gray-300 transition-colors w-full"
          >
            <Box size={12} />
            Objects ({objects.length})
            {showObjects ? <ChevronUp size={12} className="ml-auto" /> : <ChevronDown size={12} className="ml-auto" />}
          </button>
          {showObjects && (
            <motion.div
              initial={{ height: 0, opacity: 0 }}
              animate={{ height: 'auto', opacity: 1 }}
              exit={{ height: 0, opacity: 0 }}
              className="mt-1.5 space-y-1"
            >
              {objects.map((obj, i) => (
                <div
                  key={i}
                  className="flex items-start gap-2 p-2 bg-gray-50 dark:bg-gray-800/40 rounded-lg text-xs"
                >
                  {obj.color && (
                    <div
                      className="w-3 h-3 rounded-full mt-0.5 flex-shrink-0 border border-gray-200 dark:border-gray-600"
                      style={{ backgroundColor: obj.color }}
                    />
                  )}
                  <div className="flex-1 min-w-0">
                    <p className="font-medium text-gray-700 dark:text-gray-300">{obj.name}</p>
                    <div className="flex flex-wrap gap-x-2 gap-y-0.5 mt-0.5 text-[10px] text-gray-500 dark:text-gray-400">
                      {obj.estimated_distance_m !== undefined && (
                        <span>{obj.estimated_distance_m.toFixed(1)}m</span>
                      )}
                      {obj.material && <span>{obj.material}</span>}
                      {obj.size && <span>{obj.size}</span>}
                      {obj.position && <span>{obj.position}</span>}
                    </div>
                    {obj.relations && obj.relations.length > 0 && (
                      <p className="text-[10px] text-gray-400 dark:text-gray-500 mt-0.5 italic">
                        {obj.relations.join(', ')}
                      </p>
                    )}
                  </div>
                </div>
              ))}
            </motion.div>
          )}
        </div>

        {/* Pose */}
        {memory.pose_x != null && memory.pose_y != null && (
          <div className="flex items-center gap-1.5 text-xs text-gray-500 dark:text-gray-400">
            <MapPin size={12} />
            <span className="font-mono text-[10px]">
              ({memory.pose_x.toFixed(2)}, {memory.pose_y.toFixed(2)}{memory.pose_theta != null ? `, θ=${(memory.pose_theta * 180 / Math.PI).toFixed(0)}°` : ''})
            </span>
          </div>
        )}
      </div>

      {/* Action Buttons */}
      <div className="flex gap-2 mt-3 pt-3 border-t border-gray-100 dark:border-gray-700/50">
        {showDeleteConfirm ? (
          <div className="flex-1 flex gap-2">
            <button
              onClick={handleDelete}
              disabled={isDeleting}
              className="flex-1 flex items-center justify-center gap-1.5 py-2 text-sm font-medium rounded-lg bg-red-600 hover:bg-red-700 text-white transition-colors disabled:opacity-50"
            >
              {isDeleting ? <Loader2 size={14} className="animate-spin" /> : <Trash2 size={14} />}
              Confirm
            </button>
            <button
              onClick={() => setShowDeleteConfirm(false)}
              className="flex-1 py-2 text-sm font-medium rounded-lg border border-gray-200 dark:border-gray-600 text-gray-600 dark:text-gray-400 hover:bg-gray-50 dark:hover:bg-gray-800 transition-colors"
            >
              Cancel
            </button>
          </div>
        ) : (
          <>
            {(isEditing || hasChanges) && (
              <button
                onClick={handleSave}
                disabled={isSaving || !hasChanges}
                className="flex-1 flex items-center justify-center gap-1.5 py-2 text-sm font-medium rounded-lg bg-purple-600 hover:bg-purple-700 text-white transition-colors disabled:opacity-50"
              >
                {isSaving ? <Loader2 size={14} className="animate-spin" /> : <Save size={14} />}
                Save
              </button>
            )}
            <button
              onClick={() => setShowDeleteConfirm(true)}
              className="flex items-center justify-center gap-1.5 py-2 px-3 text-sm font-medium rounded-lg border border-red-200 dark:border-red-800 text-red-600 dark:text-red-400 hover:bg-red-50 dark:hover:bg-red-900/20 transition-colors"
            >
              <Trash2 size={14} />
            </button>
          </>
        )}
      </div>
    </motion.div>
  );
}
