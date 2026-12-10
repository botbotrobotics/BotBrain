import { SupabaseClient } from '@supabase/supabase-js';

// eslint-disable-next-line @typescript-eslint/no-explicit-any
type AnySupabaseClient = SupabaseClient<any, any, any>;

// Storage bucket names
const YOLO_BUCKET = 'yolo_images';

/**
 * Determine which bucket an image path belongs to
 */
export function detectBucket(urlOrPath: string | null): 'yolo_images' | null {
  if (!urlOrPath || urlOrPath === 'n/a') {
    return null;
  }

  if (urlOrPath.includes('yolo_images')) {
    return YOLO_BUCKET;
  }

  // Default to yolo_images for backward compatibility
  return YOLO_BUCKET;
}

/**
 * Extract the storage path from a full URL or return the path as-is if it's already relative
 */
export function extractStoragePath(urlOrPath: string | null): string | null {
  if (!urlOrPath || urlOrPath === 'n/a') {
    return null;
  }

  // If it's already a relative path, return it
  if (!urlOrPath.startsWith('http')) {
    return urlOrPath;
  }

  // Extract path from full URL
  try {
    const url = new URL(urlOrPath);
    const pathMatch = url.pathname.match(/\/storage\/v1\/object\/public\/(.+)/);
    if (pathMatch) {
      return pathMatch[1];
    }
    
    // Try authenticated path pattern
    const authPathMatch = url.pathname.match(/\/storage\/v1\/object\/sign\/(.+)/);
    if (authPathMatch) {
      return authPathMatch[1];
    }

    // If it's a storage URL but doesn't match patterns, try to extract the path after /storage/v1/object/
    if (url.pathname.includes('/storage/v1/object/')) {
      const parts = url.pathname.split('/storage/v1/object/');
      if (parts[1]) {
        // Remove 'public/' or 'sign/' prefix if present
        return parts[1].replace(/^(public|sign)\//, '');
      }
    }
  } catch (e) {
    console.error('Error parsing URL:', e);
  }

  return null;
}

/**
 * Get a signed URL for a protected storage object
 * Automatically detects the bucket from the path
 */
export async function getSignedImageUrl(
  supabase: AnySupabaseClient,
  urlOrPath: string | null,
  expiresIn: number = 3600 // 1 hour default
): Promise<string | null> {
  const path = extractStoragePath(urlOrPath);

  if (!path) {
    return null;
  }

  // Detect which bucket this image belongs to
  const bucket = detectBucket(urlOrPath);
  if (!bucket) {
    return null;
  }

  try {
    // Remove the bucket name from the path
    const cleanPath = path.replace(`${bucket}/`, '');

    const { data, error } = await supabase.storage
      .from(bucket)
      .createSignedUrl(cleanPath, expiresIn);

    if (error) {
      console.error('Error creating signed URL:', error);
      return null;
    }

    return data?.signedUrl || null;
  } catch (e) {
    console.error('Error getting signed URL:', e);
    return null;
  }
}

/**
 * Get multiple signed URLs in batch
 */
export async function getSignedImageUrls(
  supabase: AnySupabaseClient,
  urlsOrPaths: (string | null)[],
  expiresIn: number = 3600
): Promise<(string | null)[]> {
  const promises = urlsOrPaths.map(url => getSignedImageUrl(supabase, url, expiresIn));
  return Promise.all(promises);
}

/**
 * Delete an image from storage
 * Automatically detects the bucket from the path
 */
export async function deleteStorageImage(
  supabase: AnySupabaseClient,
  urlOrPath: string | null
): Promise<boolean> {
  const path = extractStoragePath(urlOrPath);

  if (!path) {
    return false;
  }

  // Detect which bucket this image belongs to
  const bucket = detectBucket(urlOrPath);
  if (!bucket) {
    return false;
  }

  try {
    // Remove the bucket name from the path
    const cleanPath = path.replace(`${bucket}/`, '');

    const { error } = await supabase.storage
      .from(bucket)
      .remove([cleanPath]);

    if (error) {
      console.error('Error deleting image from storage:', error);
      return false;
    }

    return true;
  } catch (e) {
    console.error('Error deleting storage image:', e);
    return false;
  }
}

/**
 * Delete multiple images from storage
 */
export async function deleteStorageImages(
  supabase: AnySupabaseClient,
  urlsOrPaths: (string | null)[]
): Promise<boolean[]> {
  const promises = urlsOrPaths.map(url => deleteStorageImage(supabase, url));
  return Promise.all(promises);
}