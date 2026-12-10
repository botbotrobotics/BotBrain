#!/bin/sh
#
# Manage the BotBrain Supabase docker compose stack.
#
# Usage:
#   sh run.sh start            # docker compose up -d --wait + apply migrations
#   sh run.sh stop             # docker compose down
#   sh run.sh restart [svc]    # restart the stack (or named services)
#   sh run.sh status           # docker compose ps
#   sh run.sh logs [svc]       # follow logs (all or one service)
#   sh run.sh migrate          # apply pending migrations/*.sql (idempotent);
#                              # use after a plain 'docker compose up -d'
#   sh run.sh secrets          # print passwords and API keys from .env
#   sh run.sh root-env         # print what the repo-root .env should contain
#

set -e

cd "$(dirname "$0")"

# The repo root, for the one command that has to look outside supabase/.
REPO_ROOT="$(cd .. && pwd)"
ROOT_ENV="$REPO_ROOT/.env"

if [ ! -f docker-compose.yml ]; then
    echo "ERROR: docker-compose.yml not found in $(pwd)" >&2
    exit 1
fi

log() { printf "===> %s\n" "$*"; }

# First match wins, matching setup.sh. This file has no duplicate keys.
read_env() {
    grep "^$1=" .env 2>/dev/null | head -n1 | cut -d= -f2-
}

# Last match wins: that is what docker compose does with the root .env, and
# link_robot.sh reads it the same way.
read_root_env() {
    [ -f "$ROOT_ENV" ] || return 0
    grep "^$1=" "$ROOT_ENV" 2>/dev/null | tail -n1 | cut -d= -f2-
}

# Must stay byte-identical to utils/link_robot.sh, or that script stops
# recognising its own block and appends a second one on the next boot.
BEGIN_MARK="# --- BEGIN robot credentials (managed by utils/link_robot.sh) ---"
END_MARK="# --- END robot credentials ---"

# psql as the in-container superuser: needed for triggers on auth.users
# and policies on storage.objects. client_min_messages=warning silences
# NOTICEs from the IF EXISTS / IF NOT EXISTS guards in the migrations.
dbsql() {
    docker compose exec -T -e PGOPTIONS="--client-min-messages=warning" \
        db psql -U supabase_admin -d postgres -v ON_ERROR_STOP=1 "$@"
}

# Apply migrations/*.sql in filename order, each exactly once (tracked in
# _botbrain.migrations). Waits for the auth and storage services to have
# created their schemas first, since the migrations reference them.
apply_migrations() {
    log "Applying database migrations"
    tries=60
    until [ "$(dbsql -tAc "select (to_regclass('auth.users') is not null
                                   and to_regclass('storage.buckets') is not null)::int" 2>/dev/null)" = "1" ]; do
        tries=$((tries - 1))
        if [ "$tries" -le 0 ]; then
            echo "ERROR: database not ready. Is the stack running? (sh run.sh status)" >&2
            exit 1
        fi
        sleep 2
    done

    dbsql -q -c "create schema if not exists _botbrain;
                 create table if not exists _botbrain.migrations (
                     name text primary key,
                     applied_at timestamptz not null default now()
                 );" >/dev/null

    for f in migrations/*.sql; do
        [ -e "$f" ] || continue
        name=$(basename "$f")
        applied=$(dbsql -tAc "select 1 from _botbrain.migrations where name = '$name'")
        if [ "$applied" = "1" ]; then
            log "  $name: already applied, skipping"
        else
            log "  $name: applying"
            dbsql -q < "$f" >/dev/null
            dbsql -q -c "insert into _botbrain.migrations (name) values ('$name')" >/dev/null
        fi
    done
}

CMD="${1:-help}"
[ "$#" -gt 0 ] && shift

case "$CMD" in
    start|up)
        docker compose up -d --wait "$@"
        apply_migrations
        ;;
    migrate)
        apply_migrations
        ;;
    stop|down)
        exec docker compose down "$@"
        ;;
    restart)
        exec docker compose restart "$@"
        ;;
    status|ps)
        exec docker compose ps "$@"
        ;;
    logs)
        exec docker compose logs -f "$@"
        ;;
    secrets)
        if [ ! -f .env ]; then
            echo "ERROR: .env not found. Run 'sh setup.sh' first." >&2
            exit 1
        fi
        for var in SUPABASE_PUBLIC_URL ANON_KEY SERVICE_ROLE_KEY \
                   POSTGRES_PASSWORD DASHBOARD_USERNAME DASHBOARD_PASSWORD; do
            line=$(grep "^${var}=" .env | head -n1)
            echo "${line:-${var}=}"
        done
        echo ""
        # Deliberately NOT a pasteable env block. These names are the stack's own;
        # the repo-root .env uses different ones and needs three more values that
        # are not in this file. Pasting this output into it breaks the install.
        echo "To see what the repo-root .env should contain: sh run.sh root-env"
        echo ""
        ;;
    root-env)
        if [ ! -f .env ]; then
            echo "ERROR: .env not found. Run 'sh setup.sh' first." >&2
            exit 1
        fi
        # Refuse to read a truncated root .env. 'run.sh root-env > ../.env' empties
        # the file before this command runs, which would silently drop PORT and the
        # robot credentials below -- the very values only that file still holds.
        if [ -f "$ROOT_ENV" ] && [ ! -s "$ROOT_ENV" ]; then
            echo "ERROR: $ROOT_ENV exists but is empty." >&2
            echo "       If you ran 'root-env > .env', the shell truncated it first." >&2
            echo "       PORT and the robot key are unrecoverable from here -- restore" >&2
            echo "       the file from a backup, then re-run 'sudo utils/link_robot.sh'." >&2
            exit 1
        fi

        echo "# The repo-root .env, as it should look on this install."
        echo "#"
        echo "# This is a REPORT, not a generator -- utils/install.sh writes this file and"
        echo "# utils/link_robot.sh owns the managed block. Do not redirect this into it:"
        echo "# 'sh run.sh root-env > ../.env' truncates the file before this runs and"
        echo "# loses PORT and the robot key. Write to a scratch file and compare instead."
        echo ""
        echo "NEXT_PUBLIC_SUPABASE_URL=$(read_env SUPABASE_PUBLIC_URL)"
        echo "NEXT_PUBLIC_SUPABASE_ANON_KEY=$(read_env ANON_KEY)"

        # install.sh writes PORT=80; read it back in case it was changed by hand.
        port=$(read_root_env PORT)
        if [ -n "$port" ]; then
            echo "PORT=${port}"
        else
            echo "PORT=80   # guessed: no root .env to read."
        fi

        # The robot credentials: only ever recoverable from the file itself. The
        # database stores a SHA-256 of the key, so a lost key cannot be reprinted --
        # it has to be reissued. Never emit a synthetic rb_ value: supabase_uploader.py
        # validates the shape, so a fake would pass locally and fail against the API.
        if [ -f "$ROOT_ENV" ] && grep -q '^SUPABASE_KEY=' "$ROOT_ENV"; then
            awk -v b="$BEGIN_MARK" -v e="$END_MARK" '
                $0 == b { inblock = 1 }
                inblock { print }
                $0 == e { inblock = 0 }
            ' "$ROOT_ENV"
        else
            echo "$BEGIN_MARK"
            echo "# Do not edit by hand -- re-run: sudo utils/link_robot.sh"
            echo "SUPABASE_KEY=   # MISSING -- run 'sudo utils/link_robot.sh' to issue one"
            echo "$END_MARK"
        fi

        # Anything else the operator added by hand, so a comparison does not flag it.
        if [ -f "$ROOT_ENV" ]; then
            extra=$(awk -v b="$BEGIN_MARK" -v e="$END_MARK" '
                $0 == b { skip = 1; next }
                $0 == e { skip = 0; next }
                skip || /^[[:space:]]*#/ || /^[[:space:]]*$/ { next }
                /^(NEXT_PUBLIC_SUPABASE_URL|NEXT_PUBLIC_SUPABASE_ANON_KEY|PORT)=/ { next }
                /^(SUPABASE_KEY|SUPABASE_URL)=/ { next }
                { print }
            ' "$ROOT_ENV")
            if [ -n "$extra" ]; then
                echo ""
                echo "# Not written by the installer -- carried over from the current file:"
                echo "$extra"
            fi
        fi
        echo ""
        ;;
    help|-h|--help)
        cat <<EOF
Usage: $(basename "$0") <command>

Commands:
  start           Start the stack and apply pending migrations
  stop            Stop the stack (docker compose down)
  restart [svc]   Restart the stack (or named services)
  status          Show service status
  logs [svc]      Follow logs (optionally for a single service)
  migrate         Apply pending migrations/*.sql (idempotent);
                  use after a plain 'docker compose up -d'
  secrets         Show passwords and API keys from .env
  root-env        Print what the repo-root .env should contain (report only;
                  install.sh writes that file, link_robot.sh owns its key block)

EOF
        ;;
    *)
        echo "Unknown command: $CMD" >&2
        echo "Run '$0 help' for usage." >&2
        exit 1
        ;;
esac
