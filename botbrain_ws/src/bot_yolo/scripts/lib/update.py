"""ROS-agnostic detection uploader (Supabase).

Encapsulates the "push detections + annotated image to Supabase" logic: filtering,
per-track dedupe/cooldown, JPEG encoding and the database insert. Takes plain config
and plain detection dicts, so it can be reused/tested without ROS. Logging is done
through injected callables (default to print).

Config knobs are held as attributes and can be updated at runtime via set_config(),
mirroring how the node used to re-read ROS params each frame.
"""
import time
import cv2
from collections import OrderedDict
from datetime import datetime, timezone

class Update:
    def __init__(
        self,
        session_id,
        min_confidence=0.50,
        object_filter="",
        track_cooldown_sec=2.0,
        track_cache_max=512,
        track_dedupe_once=True,
        require_tracked=True,
        upload_image=True,
        upload_jpeg_quality=85,
        bucket="yolo_images",   # storage bucket for the images
        table="yolo_data",      # database table for the rows
        log_info=None,
        log_warn=None,
        log_error=None,
        ros_logger=None,   # passed to SupabaseUploader so its internal logs (real path) show
    ):
        self.ros_logger = ros_logger
        self.bucket = bucket
        self.table = table
        self.session_id = str(session_id or "").strip()
        self.min_confidence = min_confidence
        self.object_filter = object_filter
        self.track_cooldown_sec = track_cooldown_sec
        self.track_cache_max = track_cache_max
        self.track_dedupe_once = track_dedupe_once
        self.require_tracked = require_tracked
        self.upload_image = upload_image
        self.upload_jpeg_quality = upload_jpeg_quality

        self._log_info = log_info or (lambda m: print(m))
        self._log_warn = log_warn or (lambda m: print(m))
        self._log_error = log_error or (lambda m: print(m))

        self._track_last_insert = OrderedDict()
        self._track_seen_once = OrderedDict()
        self.uploader = None

    def set_config(self, **kwargs):
        """Update config knobs at runtime (only the keys passed are changed)."""
        for k, v in kwargs.items():
            if hasattr(self, k):
                setattr(self, k, v)

    # ---------------- setup ---------------- #

    def init_uploader(self):
        """Initialize the Supabase uploader; leaves it None if unavailable."""
        try:
            from bot_bringup.supabase_uploader import SupabaseUploader
            self.uploader = SupabaseUploader(logger=self.ros_logger)
            self._log_info("SupabaseUploader initialized.")
        except Exception as e:
            self._log_warn(f"SupabaseUploader not available: {e}")
            self.uploader = None
        return self.uploader is not None

    def available(self):
        return self.uploader is not None

    # ---------------- filtering / dedupe ---------------- #

    def _composite_key(self, track_id: str) -> str:
        tid = (track_id or "").strip()
        return f"{self.session_id}:{tid}" if tid else self.session_id

    def _passes_filters(self, det: dict) -> bool:
        try:
            conf = float(det.get("confidence", "0") or 0.0)
        except Exception:
            conf = 0.0
        if self.min_confidence >= 0.0 and conf < self.min_confidence:
            return False

        names_set, ids_set = set(), set()
        for tok in str(self.object_filter or "").split(","):
            t = tok.strip().lower()
            if not t:
                continue
            try:
                ids_set.add(int(t))
            except ValueError:
                names_set.add(t)

        if names_set or ids_set:
            obj_name = str(det.get("object", "")).strip().lower()
            try:
                obj_id = int(det.get("object_id", "-1"))
            except Exception:
                obj_id = -1
            if not (obj_name in names_set or obj_id in ids_set):
                return False
        return True

    def _passes_track_cooldown(self, composite_key: str) -> bool:
        if not composite_key:
            return True
        now = time.time()
        last = self._track_last_insert.get(composite_key)
        if last is not None and (now - last) < self.track_cooldown_sec:
            return False
        self._track_last_insert[composite_key] = now
        self._track_last_insert.move_to_end(composite_key)
        while len(self._track_last_insert) > self.track_cache_max:
            self._track_last_insert.popitem(last=False)
        return True

    def _dedupe_once_check_and_mark(self, composite_key: str) -> bool:
        """Returns True if already seen (should skip), False if first time."""
        if not composite_key:
            return False
        if composite_key in self._track_seen_once:
            return True
        self._track_seen_once[composite_key] = True
        self._track_seen_once.move_to_end(composite_key)
        while len(self._track_seen_once) > self.track_cache_max:
            self._track_seen_once.popitem(last=False)
        return False

    def clear_cache(self):
        self._track_last_insert.clear()
        self._track_seen_once.clear()

    # ---------------- upload ---------------- #

    def encode_jpeg(self, frame_rgb):
        """RGB frame -> JPEG bytes (or None on failure)."""
        if frame_rgb is None:
            return None
        try:
            frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
            ok, jpeg = cv2.imencode(".jpg", frame_bgr,
                                    [cv2.IMWRITE_JPEG_QUALITY, self.upload_jpeg_quality])
            return jpeg.tobytes() if ok else None
        except Exception as e:
            self._log_warn(f"JPEG encode error: {e}")
            return None

    def upload_image_bytes(self, jpeg_bytes, folder):
        """Upload one JPEG to <session>/<folder>/<timestamp>.jpg in self.bucket.

        Returns the full storage path (bucket/user_id/robot_id/key) or '' on
        failure/unavailable.
        """
        if self.uploader is None or jpeg_bytes is None:
            return ""
        iso = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        object_key = f"{self.session_id}/{folder}/{iso}.jpg"
        try:
            uploaded = self.uploader.upload_file(
                bucket=self.bucket,
                dest_path=object_key,
                data=jpeg_bytes,
                content_type="image/jpeg",
                upsert=True,
            )
            # uploaded is the path the server wrote (it owns the prefix)
            if uploaded:
                return f"{self.bucket}/{uploaded}"
        except Exception as e:
            self._log_warn(f"Image upload failed: {e}")
        return ""

    def upload_result(self, jpeg_bytes, folder, row: dict) -> bool:
        """Generic upload: optional image + one row into self.table.

        Stamps user_id/session_id/image_link on a copy of `row`. No detection
        filtering/dedupe — callers that need those use upload()/upload_snapshot().
        """
        if self.uploader is None:
            return False
        image_link = ""
        if self.upload_image and jpeg_bytes is not None:
            image_link = self.upload_image_bytes(jpeg_bytes, folder)
        full_row = {
            **row,
            "user_id": self.uploader.user_id,
            "session_id": self.session_id,
            "image_link": image_link,
        }
        ok = self.uploader.upload_database(self.table, [full_row])
        if not ok:
            self._log_error(f"Failed to insert row into {self.table}.")
        return ok

    def upload(self, frame_rgb, dets_list: list):
        """Normal upload: filters by conf/class AND per-track dedupe/cooldown.

        Use when tracking is ON (detections carry a track_id). Runs continuously.
        """
        self._do_upload(frame_rgb, dets_list, dedupe=True)

    def upload_snapshot(self, frame_rgb, dets_list: list):
        """One-shot upload: filters by conf/class only, no track dedupe/cooldown.

        Use when tracking is OFF (no track ids). Meant to be called once and then
        the caller disables the uploader again.
        """
        self._do_upload(frame_rgb, dets_list, dedupe=False)

    def _do_upload(self, frame_rgb, dets_list: list, dedupe: bool):
        """Encode the frame once and push the surviving detections to Supabase.

        dedupe=True applies require_tracked + per-track dedupe/cooldown (needs track ids).
        dedupe=False skips those (snapshot mode); only conf/class filtering applies.
        """
        if self.uploader is None or not dets_list:
            return

        # Encode frame once (RGB -> BGR -> JPEG), reused for every detection
        jpeg_bytes = self.encode_jpeg(frame_rgb) if self.upload_image else None

        rows_to_insert = []
        frame_seen_composites = set()

        for det in dets_list:
            if not isinstance(det, dict):
                continue
            if not self._passes_filters(det):
                continue

            obj_label = str(det.get("object", "") or "")
            try:
                obj_id = int(det.get("object_id", "-1"))
            except Exception:
                obj_id = -1
            try:
                conf = float(det.get("confidence", "0") or 0.0)
            except Exception:
                conf = 0.0

            tid_val = det.get("track_id", "")
            tid_str = "" if tid_val is None else str(tid_val).strip()

            # track-based filtering only makes sense with tracking on (dedupe mode)
            if dedupe:
                if self.require_tracked and not tid_str:
                    continue
                composite = self._composite_key(tid_str)
                if composite and composite in frame_seen_composites:
                    continue
                if composite:
                    frame_seen_composites.add(composite)
                if self.track_dedupe_once and composite and self._dedupe_once_check_and_mark(composite):
                    continue
                if not self._passes_track_cooldown(composite):
                    continue

            if obj_id < 0 or not obj_label:
                continue

            iso = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            track_folder = tid_str if tid_str else "untracked"
            image_path = "n/a"

            if self.upload_image and jpeg_bytes is not None:
                try:
                    object_key = f"{self.session_id}/{track_folder}/{iso}.jpg"
                    uploaded = self.uploader.upload_file(
                        bucket=self.bucket,
                        dest_path=object_key,
                        data=jpeg_bytes,
                        content_type="image/jpeg",
                        upsert=True,
                    )
                    if uploaded:
                        image_path = f"{self.bucket}/{uploaded}"
                    # log the full storage path so it can be located in the Supabase bucket
                    self._log_info(
                        f"[upload] uploaded={uploaded} bucket={self.bucket} "
                        f"dest_path={object_key} full_path={image_path}")
                except Exception as e:
                    self._log_warn(f"Image upload failed: {e}")

            row = {
                "user_id": self.uploader.user_id,
                "object_identified": obj_label,
                "image_link": image_path,
                "object_id": obj_id,
                "confidence_score": conf,
                "session_id": self.session_id,
            }
            if tid_str:
                try:
                    row["track_id"] = int(tid_str)
                except Exception:
                    pass

            rows_to_insert.append(row)

        if not rows_to_insert:
            return

        ok = self.uploader.upload_database(self.table, rows_to_insert)
        if not ok:
            self._log_error("Failed to insert detections into Supabase.")
        else:
            self._log_info(f"Inserted {len(rows_to_insert)} detection(s). session_id={self.session_id}")
