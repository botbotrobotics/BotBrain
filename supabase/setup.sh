#!/bin/sh
#
# One-shot setup for the minimal self-hosted Supabase stack used by BotBrain.
#
# What it does:
#   1. Checks prerequisites (docker + compose plugin, openssl)
#   2. Creates the data directories
#   3. Creates .env from .env.example, prompts for the main URLs and
#      generates all secrets (JWT secret, API keys, passwords)
#   4. Pulls the Docker images
#   5. Prints the values needed for BotBrain's frontend/.env.local
#
# It does NOT start any containers. Start the stack afterwards with:
#   sh run.sh start          (also applies migrations/*.sql)
# or
#   docker compose up -d && sh run.sh migrate
#
# Usage:
#   sh setup.sh          # interactive (prompts for URLs)
#   sh setup.sh -y       # accept defaults, no prompts
#
# Safe to re-run: an existing .env is kept.
#
# Secret generation derived from the supabase self-hosting utils
# (utils/generate-keys.sh), in turn derived from Inder Singh's setup.sh
# (Apache License 2.0, https://github.com/singh-inder/supabase-automated-self-host).
#

set -e

cd "$(dirname "$0")"

ASSUME_YES=0

print_help() {
    cat <<EOF
Usage: setup.sh [options]

Options:
  -y, --yes   Non-interactive: accept defaults, no prompts
  -h, --help  Show this help and exit
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        -y|--yes) ASSUME_YES=1; shift ;;
        -h|--help) print_help; exit 0 ;;
        *) echo "Unknown option: $1" >&2; print_help; exit 1 ;;
    esac
done

log()  { printf "===> %s\n" "$*"; }
warn() { printf "WARNING: %s\n" "$*" >&2; }
die()  { printf "ERROR: %s\n" "$*" >&2; exit 1; }

# Prompt with a default; echoes the chosen value on stdout.
# Reads from /dev/tty so prompts work even when stdin is a pipe (curl | sh).
# Falls back to the default with -y or when no controlling terminal exists.
ask() {
    # ask <prompt> <default>  -> echoes chosen value
    if [ "$ASSUME_YES" = "1" ] || ! ( : < /dev/tty ) 2>/dev/null; then
        printf '%s' "$2"
        return
    fi
    printf "%s [%s]: " "$1" "$2" > /dev/tty
    read -r reply < /dev/tty
    [ -z "$reply" ] && reply="$2"
    printf '%s' "$reply"
}

read_env() {
    grep "^$1=" .env 2>/dev/null | head -n1 | cut -d= -f2-
}

# --- Secret / JWT helpers (openssl only) ---

gen_hex()    { openssl rand -hex "$1"; }
gen_base64() { openssl rand -base64 "$1"; }

base64_url_encode() {
    openssl enc -base64 -A | tr '+/' '-_' | tr -d '='
}

# gen_token <payload-json>  (uses $jwt_secret; HS256)
gen_token() {
    header='{"alg":"HS256","typ":"JWT"}'
    header_base64=$(printf %s "$header" | base64_url_encode)
    payload_base64=$(printf %s "$1" | base64_url_encode)
    signed_content="${header_base64}.${payload_base64}"
    signature=$(printf %s "$signed_content" | openssl dgst -binary -sha256 -hmac "$jwt_secret" | base64_url_encode)
    printf '%s' "${signed_content}.${signature}"
}

# --- 1. Prerequisites ---

log "Checking prerequisites"
command -v docker >/dev/null 2>&1 \
    || die "docker not found. Install Docker Engine: https://docs.docker.com/engine/install/"
docker compose version >/dev/null 2>&1 \
    || die "'docker compose' plugin not found. Install it: https://docs.docker.com/compose/install/"
command -v openssl >/dev/null 2>&1 \
    || die "openssl not found. Install it with your package manager (e.g. apt-get install openssl)."
docker info >/dev/null 2>&1 \
    || die "Docker daemon is not running (or you lack permission; try adding your user to the 'docker' group)."

# --- 2. Data directories ---

mkdir -p volumes/db/data volumes/storage

# --- 3. .env ---

if [ -f .env ]; then
    log "Existing .env found; keeping it (delete .env to regenerate)"
else
    log "Creating .env from .env.example"
    cp .env.example .env

    if [ "$ASSUME_YES" != "1" ] && ( : < /dev/tty ) 2>/dev/null; then
        echo ""
        echo "Configure the main URLs (press Enter to accept the default)."
        echo "Use this machine's IP or hostname instead of localhost if the"
        echo "BotBrain dashboard will be opened from other devices."
        echo ""
    fi

    public_url=$(ask "SUPABASE_PUBLIC_URL (Supabase API, port 8000)" "http://localhost:8000")
    site_url=$(ask   "SITE_URL (BotBrain dashboard URL)"             "http://localhost:3000")
    api_url="${public_url}/auth/v1"

    log "Generating secrets and API keys"
    jwt_secret=$(gen_base64 30)
    iat=$(date +%s)
    exp=$((iat + 5 * 3600 * 24 * 365)) # 5 years
    anon_key=$(gen_token "{\"role\":\"anon\",\"iss\":\"supabase\",\"iat\":$iat,\"exp\":$exp}")
    service_role_key=$(gen_token "{\"role\":\"service_role\",\"iss\":\"supabase\",\"iat\":$iat,\"exp\":$exp}")
    postgres_password=$(gen_hex 16)
    dashboard_password=$(gen_hex 16)
    s3_key_id=$(gen_hex 16)
    s3_key_secret=$(gen_hex 32)
    pg_meta_crypto_key=$(gen_base64 24)

    sed -i.old \
        -e "s|^SUPABASE_PUBLIC_URL=.*$|SUPABASE_PUBLIC_URL=${public_url}|" \
        -e "s|^API_EXTERNAL_URL=.*$|API_EXTERNAL_URL=${api_url}|" \
        -e "s|^SITE_URL=.*$|SITE_URL=${site_url}|" \
        -e "s|^JWT_SECRET=.*$|JWT_SECRET=${jwt_secret}|" \
        -e "s|^ANON_KEY=.*$|ANON_KEY=${anon_key}|" \
        -e "s|^SERVICE_ROLE_KEY=.*$|SERVICE_ROLE_KEY=${service_role_key}|" \
        -e "s|^POSTGRES_PASSWORD=.*$|POSTGRES_PASSWORD=${postgres_password}|" \
        -e "s|^DASHBOARD_PASSWORD=.*$|DASHBOARD_PASSWORD=${dashboard_password}|" \
        -e "s|^S3_PROTOCOL_ACCESS_KEY_ID=.*$|S3_PROTOCOL_ACCESS_KEY_ID=${s3_key_id}|" \
        -e "s|^S3_PROTOCOL_ACCESS_KEY_SECRET=.*$|S3_PROTOCOL_ACCESS_KEY_SECRET=${s3_key_secret}|" \
        -e "s|^PG_META_CRYPTO_KEY=.*$|PG_META_CRYPTO_KEY=${pg_meta_crypto_key}|" \
        .env
    rm -f .env.old
fi

# Keys added after the first release: generated only when missing, so an
# existing .env gets them too and keeps everything else.
if [ -z "$(read_env SECRET_KEY_BASE)" ]; then
    log "Generating SECRET_KEY_BASE (Realtime)"
    secret_key_base=$(gen_base64 48)
    if grep -q '^SECRET_KEY_BASE=' .env; then
        sed -i.old "s|^SECRET_KEY_BASE=.*$|SECRET_KEY_BASE=${secret_key_base}|" .env
        rm -f .env.old
    else
        printf '\nSECRET_KEY_BASE=%s\n' "$secret_key_base" >> .env
    fi
fi

# --- 4. Pull images ---

log "Pulling Docker images (first run may take several minutes)"
docker compose pull

# --- 5. Summary ---

anon_key=$(read_env ANON_KEY)

echo ""
echo "======================================================================"
echo " Setup complete. The stack is NOT running yet."
echo "======================================================================"
echo ""
echo "Start it with:"
echo ""
echo "  sh run.sh start"
echo ""
echo "(or 'docker compose up -d' followed by 'sh run.sh migrate' to create"
echo " BotBrain's database schema)"
echo ""
echo "The anon key the dashboard needs:"
echo ""
echo "  ${anon_key}"
echo ""
echo "On a robot install, utils/install.sh already puts it in the repo-root .env."
echo "For a standalone frontend it goes in frontend/.env.local, as"
echo "NEXT_PUBLIC_SUPABASE_ANON_KEY. Those are two different files -- run"
echo "'sh run.sh root-env' to see what the repo-root one should contain."
echo ""
echo "Useful commands:"
echo "  sh run.sh status | logs | stop | start   # manage the stack"
echo "  sh run.sh secrets                        # show passwords and keys"
echo "  sh run.sh root-env                       # what the repo-root .env needs"
echo ""
