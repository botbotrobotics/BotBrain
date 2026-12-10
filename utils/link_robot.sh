#!/bin/sh
#
# Link this robot to the dashboard's local user, so bot_yolo can upload its
# detections.
#
# This edition has no sign-in: the dashboard runs as one fixed synthetic user (see
# "Resolve the owning account" below). This issues a robot API key (rb_<32 hex>)
# for that user and writes it to the root .env as SUPABASE_KEY.
#
# Usage:
#   sudo sh link_robot.sh          # interactive: reports what it did
#   sudo sh link_robot.sh --auto   # quiet and idempotent; run by supabase.service
#
# A valid key in .env is left alone; a missing or revoked one is replaced. --auto
# never fails on purpose: with the database down or not yet migrated it logs and
# exits 0, so a boot is never blocked. Self-healing -- wipe the database and the
# next boot reissues. Only the credentials are managed; everything else in .env is
# preserved.
#
set -e

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SUPABASE_ENV="$REPO_ROOT/supabase/.env"
ENV_FILE="$REPO_ROOT/.env"
ROBOT_CONFIG="$REPO_ROOT/botbrain_ws/robot_config.yaml"
DEFAULT_URL="http://localhost:8000"

BEGIN_MARK="# --- BEGIN robot credentials (managed by utils/link_robot.sh) ---"
END_MARK="# --- END robot credentials ---"

AUTO=0
[ "$1" = "--auto" ] && AUTO=1

log()  { printf "===> %s\n" "$*"; }
warn() { printf "WARNING: %s\n" "$*" >&2; }
die()  { printf "ERROR: %s\n" "$*" >&2; exit 1; }

# --auto must not fail the unit that called it; interactive should say why.
give_up() {
    if [ "$AUTO" = "1" ]; then
        log "$1 — nothing to do"
    else
        warn "$1"
    fi
    exit 0
}

read_env() {
    [ -f "$SUPABASE_ENV" ] || return 0
    grep "^$1=" "$SUPABASE_ENV" 2>/dev/null | head -n1 | cut -d= -f2-
}

# psql inside the db container: the access path supabase/run.sh uses.
db() {
    ( cd "$REPO_ROOT/supabase" \
      && docker compose exec -T db psql -U supabase_admin -d postgres -tAc "$1" 2>/dev/null \
    ) | tr -d '\r' | head -n1
}

sha256() { printf '%s' "$1" | openssl dgst -sha256 | awk '{print $NF}'; }

[ -f "$SUPABASE_ENV" ] || die "supabase/.env not found. Run supabase/setup.sh first."

PUBLIC_URL=$(read_env SUPABASE_PUBLIC_URL)
[ -n "$PUBLIC_URL" ] || PUBLIC_URL="$DEFAULT_URL"

# The stack may still be starting, or be stopped entirely.
if ! db "select 1" | grep -q 1; then
    give_up "Supabase database is not reachable"
fi

if [ "$(db "select to_regclass('public.robot_api_keys') is not null")" != "t" ]; then
    give_up "robot_api_keys table missing — run 'sh supabase/run.sh migrate' first"
fi

# --- Is the key already valid? ---------------------------------------------------
# The key is the anchor: a live row means linked, and nothing is rewritten.
# Last occurrence: the one docker compose uses if a duplicate slipped in.
CURRENT_KEY=$(grep '^SUPABASE_KEY=' "$ENV_FILE" 2>/dev/null | tail -n1 | cut -d= -f2-)
if printf '%s' "$CURRENT_KEY" | grep -qE '^rb_[a-f0-9]{32}$'; then
    HASH=$(sha256 "$CURRENT_KEY")
    if [ "$(db "select count(*) from public.robot_api_keys where key_hash = '$HASH' and revoked_at is null")" = "1" ]; then
        [ "$AUTO" = "1" ] || log "Already linked — key is valid, .env unchanged"
        exit 0
    fi
fi

# --- Resolve the owning account --------------------------------------------------
# This edition has no sign-in: the dashboard runs as one fixed synthetic user
# and auth.users is always empty, so there is no account to look up or choose
# between. Detections must be stamped with the same id the dashboard reads as,
# or they are stored but never shown.
#
# Must match LOCAL_USER_ID in frontend/src/utils/local-user.ts and the seed in
# supabase/migrations/005_oss_single_user.sql.
USER_ID="00000000-0000-4000-8000-000000000001"

case "$USER_ID" in
    [0-9a-fA-F]*-*-*-*-*) ;;
    *) give_up "Could not resolve the account id" ;;
esac

# --- robot_id --------------------------------------------------------------------
# robots.name/.address are NOT NULL. The model reads better than the hostname,
# which on a fresh Jetson is usually just "ubuntu".
ROBOT_NAME=""
if [ -f "$ROBOT_CONFIG" ]; then
    ROBOT_NAME=$(grep "^\s*robot_model:" "$ROBOT_CONFIG" 2>/dev/null \
        | sed -e 's/#.*//' -e 's/.*://' -e 's/"//g' -e "s/'//g" \
              -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//')
fi
[ -n "$ROBOT_NAME" ] || ROBOT_NAME=$(hostname)
# Keep it to a safe charset: it goes into SQL below.
ROBOT_NAME=$(printf '%s' "$ROBOT_NAME" | tr -cd 'A-Za-z0-9_.-')
[ -n "$ROBOT_NAME" ] || ROBOT_NAME="robot"

# robots.type is the dashboard's profile key, the same value the Fleet page stores.
# Mirrors MODEL_SLUG_TO_PROFILE in frontend/src/config/robot-profiles/model-slug-map.ts.
case "$ROBOT_NAME" in
    go2)  ROBOT_TYPE="Go2-R1" ;;
    go2w) ROBOT_TYPE="Go2W-R1" ;;
    g1)   ROBOT_TYPE="G1-R1" ;;
    tita) ROBOT_TYPE="Tita-R1" ;;
    *)    ROBOT_TYPE="$ROBOT_NAME" ;;
esac

ROBOT_ID=$(db "
with existing as (
    select id from public.robots
    where user_id = '$USER_ID' and name = '$ROBOT_NAME' limit 1
), created as (
    insert into public.robots (user_id, name, address, type)
    select '$USER_ID', '$ROBOT_NAME', 'localhost', '$ROBOT_TYPE'
    where not exists (select 1 from existing)
    returning id
)
select id from existing union all select id from created limit 1;")

case "$ROBOT_ID" in
    [0-9a-fA-F]*-*-*-*-*) ;;
    *) give_up "Could not create or find the robots row" ;;
esac

# --- Issue the key ---------------------------------------------------------------
# One live key per robot: revoke the rest so a lost .env cannot keep uploading.
NEW_KEY="rb_$(openssl rand -hex 16)"
NEW_HASH=$(sha256 "$NEW_KEY")

db "update public.robot_api_keys set revoked_at = now()
    where robot_id = '$ROBOT_ID' and revoked_at is null;" >/dev/null
# key_prefix is what the dashboard shows to identify a key (the first 12
# characters of the plaintext); it is NOT NULL, and not recoverable from the
# hash, so it has to be stored at issue time.
NEW_PREFIX=$(printf '%s' "$NEW_KEY" | cut -c1-12)

INSERTED=$(db "insert into public.robot_api_keys (robot_id, user_id, key_hash, key_prefix, name)
    values ('$ROBOT_ID', '$USER_ID', '$NEW_HASH', '$NEW_PREFIX', 'link_robot.sh')
    returning 1;")
[ "$INSERTED" = "1" ] || die "Failed to store the new API key"

# --- Merge the managed block into .env -------------------------------------------
# Drops the old block and any stray SUPABASE_KEY/SUPABASE_URL left outside it, so
# the file always converges to exactly one credential.
TMP="${ENV_FILE}.tmp.$$"
: > "$TMP"

if [ -f "$ENV_FILE" ]; then
    awk -v b="$BEGIN_MARK" -v e="$END_MARK" '
        $0 == b { skip = 1; next }
        $0 == e { skip = 0; next }
        skip    { next }
        /^SUPABASE_KEY=/ || /^SUPABASE_URL=/ { next }
        { print }
    ' "$ENV_FILE" | sed -e :a -e '/^\n*$/{$d;N;ba' -e '}' > "$TMP"
fi

{
    printf '%s\n' "$BEGIN_MARK"
    printf '%s\n' "# Do not edit by hand -- re-run: sudo utils/link_robot.sh"
    printf 'SUPABASE_KEY=%s\n' "$NEW_KEY"
    # only when the stack is not on the default host/port
    [ "$PUBLIC_URL" = "$DEFAULT_URL" ] || printf 'SUPABASE_URL=%s\n' "$PUBLIC_URL"
    printf '%s\n' "$END_MARK"
} >> "$TMP"

# Preserve mode/owner: this may run as root from supabase.service.
if [ -f "$ENV_FILE" ]; then
    chmod --reference="$ENV_FILE" "$TMP" 2>/dev/null || chmod 644 "$TMP"
    chown --reference="$ENV_FILE" "$TMP" 2>/dev/null || true
else
    OWNER=$(stat -c '%u:%g' "$REPO_ROOT" 2>/dev/null || echo "")
    [ -n "$OWNER" ] && chown "$OWNER" "$TMP" 2>/dev/null || true
fi
mv "$TMP" "$ENV_FILE"

log "Linked robot '$ROBOT_NAME' to account $USER_ID (new key issued, .env updated)"

# Env is fixed at container creation, so a restart is not enough.
if ( cd "$REPO_ROOT" && docker compose ps -q yolo 2>/dev/null | grep -q . ); then
    log "Recreating the yolo container to pick up the new key"
    ( cd "$REPO_ROOT" && docker compose up -d --force-recreate yolo >/dev/null 2>&1 ) \
        || warn "Could not recreate the yolo container; it will pick this up on the next boot"
else
    log "yolo is not running; it will pick up the key when it starts"
fi

if [ "$AUTO" != "1" ]; then
    echo ""
    echo "Detections will upload once YOLO is enabled in the dashboard."
    echo "Check with: docker logs yolo 2>&1 | grep 'Supabase configured'"
fi
