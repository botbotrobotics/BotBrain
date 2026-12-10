"""Supabase uploader for the self-hosted BotBrain stack.

Talks to the 'robot-api' Edge Function (supabase/volumes/functions/robot-api),
which is also what the hosted edition uses, so this client is shared between them:

    SUPABASE_KEY  robot API key, rb_<32 hex>, issued by utils/link_robot.sh
    SUPABASE_URL  optional; defaults to http://localhost:8000 (Kong)

The function resolves the owning account from the key and stamps user_id on every
row and storage path, so there is no service_role key and no user id here.

Objects land under <bucket>/<user_id>/<dest_path>; upload_file returns that path so
callers store what was written instead of recomposing it.
"""
from typing import Any, Dict, List, Optional
from pathlib import Path
import os
import re
import traceback

import requests

KEY_PATTERN = re.compile(r"^rb_[a-f0-9]{32}$")
DEFAULT_URL = "http://localhost:8000"


class SupabaseClient:
    """Shared config/auth for the self-hosted stack.

    Raises RuntimeError when required configuration is missing so callers can
    treat "no Supabase configured" as a normal, non-fatal state.
    """

    def __init__(self, logger=None):
        self.log = logger

        # network_mode: host, so Kong is on localhost unless installed elsewhere
        self.supabase_url = (os.getenv("SUPABASE_URL") or DEFAULT_URL).rstrip("/")

        self.api_key = os.getenv("SUPABASE_KEY")
        if not self.api_key:
            raise RuntimeError(
                "SUPABASE_KEY environment variable not set — "
                "run utils/link_robot.sh to link this robot to an account"
            )
        if not KEY_PATTERN.match(self.api_key):
            raise RuntimeError(
                f"Invalid SUPABASE_KEY format. Expected rb_<32 hex chars>, got: {self.api_key[:8]}..."
            )

        # from the first successful response, not configured
        self.user_id: Optional[str] = None
        self.robot_id: Optional[str] = None
        self.robot_name: Optional[str] = None

        if self.log:
            self.log.info(
                f"Supabase configured: url={self.supabase_url} key={self.api_key[:8]}..."
            )

    def _headers(self, **extra: str) -> Dict[str, str]:
        headers = {"x-robot-api-key": self.api_key}
        headers.update(extra)
        return headers

    def _update_from_response(self, response_data: Dict[str, Any]):
        """Cache the identity the function reported."""
        for attr in ("user_id", "robot_id", "robot_name"):
            if not getattr(self, attr) and attr in response_data:
                setattr(self, attr, response_data[attr])
                if self.log:
                    self.log.info(f"Cached {attr}: {getattr(self, attr)}")


class SupabaseUploader(SupabaseClient):
    """Uploads bytes/files to Storage and inserts rows, both via robot-api."""

    def upload_file(
        self,
        bucket: str,
        dest_path: str,
        local_path: Optional[str] = None,
        data: Optional[bytes] = None,
        content_type: str = "application/octet-stream",
        upsert: bool = True,
    ) -> str:
        """Upload to <bucket>/<user_id>/<dest_path>; the function adds the prefix.

        Provide either `data` (bytes) or `local_path`. Returns the stored path, or
        "" on failure.
        """
        file_bytes: Optional[bytes] = None
        src_desc = ""

        if data is not None:
            file_bytes = data
            src_desc = f"<{len(file_bytes)} bytes>"
        elif local_path:
            file_path = Path(local_path).expanduser().resolve()
            if not file_path.is_file():
                if self.log:
                    self.log.error(f"Local file not found: {file_path}")
                return ""
            try:
                file_bytes = file_path.read_bytes()
            except Exception as e:
                if self.log:
                    self.log.error(f"Failed reading {file_path}: {e}")
                return ""
            src_desc = str(file_path)
        else:
            if self.log:
                self.log.error("upload_file: provide either local_path or data bytes.")
            return ""

        filename = dest_path.split("/")[-1] or "upload.bin"

        try:
            if self.log:
                self.log.info(f"Starting upload: {src_desc} -> {bucket}/{dest_path}")

            response = requests.post(
                f"{self.supabase_url}/functions/v1/robot-api/upload",
                headers=self._headers(),
                files={"file": (filename, file_bytes, content_type)},
                data={"bucket": bucket, "path": dest_path},
                timeout=60,
            )

            if response.status_code != 200:
                if self.log:
                    self.log.error(
                        f"Upload failed: HTTP {response.status_code}, "
                        f"Response: {response.text[:300]}"
                    )
                return ""

            payload = response.json()
            if not payload.get("success"):
                if self.log:
                    self.log.error(f"Upload failed: {payload.get('error', 'Unknown error')}")
                return ""

            self._update_from_response(payload)
            stored_path = payload.get("path", "")

            if self.log:
                self.log.info(f"Upload OK: {bucket}/{stored_path}")
            return stored_path

        except Exception as e:
            if self.log:
                self.log.error(f"Upload exception: {e}")
                self.log.error("Traceback:\n" + traceback.format_exc())
            return ""

    # ---------- Database ----------

    def upload_database(self, table: str, rows: List[Dict[str, Any]]) -> bool:
        """Insert rows into `table`. Returns True on success.

        user_id is stripped: the function decides ownership from the API key.
        """
        if not rows:
            if self.log:
                self.log.info(f"upload_database called with no rows for {table}")
            return True

        try:
            payload = {
                "table": table,
                "action": "insert",
                "data": [{k: v for k, v in row.items() if k != "user_id"} for row in rows],
            }

            response = requests.post(
                f"{self.supabase_url}/functions/v1/robot-api/data",
                headers=self._headers(**{"Content-Type": "application/json"}),
                json=payload,
                timeout=30,
            )

            if response.status_code != 200:
                if self.log:
                    self.log.error(
                        f"DB insert failed: HTTP {response.status_code}, "
                        f"Response: {response.text[:300]}"
                    )
                return False

            body = response.json()
            if not body.get("success"):
                if self.log:
                    self.log.error(f"DB insert failed: {body.get('error', 'Unknown error')}")
                return False

            self._update_from_response(body)

            if self.log:
                self.log.info(f"Inserted {len(rows)} row(s) into {table}.")
            return True

        except Exception as e:
            if self.log:
                self.log.error(f"DB insert exception: {e}")
                self.log.error("Traceback:\n" + traceback.format_exc())
            return False
