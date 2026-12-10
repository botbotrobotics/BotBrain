#!/bin/bash
#
# BotBrain one-line installer.
#
#   curl -fsSL https://raw.githubusercontent.com/botbotrobotics/BotBrain/main/utils/get-botbrain.sh | bash
#
# What it does:
#   1. Installs base dependencies if missing: git, curl, openssl, dialog
#   2. Installs Docker Engine + compose plugin if missing (Docker official repo)
#   3. Registers the NVIDIA runtime in Docker if missing (the containers use it)
#   4. Clones the BotBrain repository (default: ~/BotBrain)
#   5. Launches the interactive installation wizard (sudo ./utils/install.sh)
#
# Usage:
#   get-botbrain.sh [options]
#     -d, --dir <path>      Install directory (default: ~/BotBrain)
#     -b, --branch <name>   Git branch to clone (default: main)
#         --no-run          Clone and install dependencies only; do not
#                           launch the installation wizard
#     -h, --help            Show this help
#
# Environment overrides:
#   BOTBRAIN_DIR        Same as --dir
#   BOTBRAIN_REPO_URL   Repository to clone (default:
#                       https://github.com/botbotrobotics/BotBrain.git)
#
# The script is safe to pipe: all prompts read from /dev/tty, never stdin.
#

set -e

REPO_URL="${BOTBRAIN_REPO_URL:-https://github.com/botbotrobotics/BotBrain.git}"
BRANCH="main"
NO_RUN=0

log()  { printf "===> %s\n" "$*"; }
warn() { printf "WARNING: %s\n" "$*" >&2; }
die()  { printf "ERROR: %s\n" "$*" >&2; exit 1; }

print_help() {
    sed -n '2,27p' "$0" 2>/dev/null | sed 's/^# \{0,1\}//'
}

# --- Root / sudo handling ---------------------------------------------------
# Works both as a normal user (sudo used internally) and under `sudo bash`
# (files are owned by the invoking user, not root).
if [ "$(id -u)" = "0" ]; then
    SUDO=""
    TARGET_USER="${SUDO_USER:-root}"
else
    SUDO="sudo"
    TARGET_USER="$USER"
fi
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6)"
[ -n "$TARGET_HOME" ] || TARGET_HOME="$HOME"

INSTALL_DIR="${BOTBRAIN_DIR:-$TARGET_HOME/BotBrain}"

while [ $# -gt 0 ]; do
    case "$1" in
        -d|--dir) INSTALL_DIR="$2"; shift 2 ;;
        -b|--branch) BRANCH="$2"; shift 2 ;;
        --no-run) NO_RUN=1; shift ;;
        -h|--help) print_help; exit 0 ;;
        *) die "Unknown option: $1 (use --help)" ;;
    esac
done

# True when the user can interact (needed for the dialog wizard and prompts)
has_tty() { ( : < /dev/tty ) 2>/dev/null; }

# Prompt yes/no on /dev/tty; defaults to no. Returns 0 for yes.
confirm() {
    has_tty || return 1
    printf "%s [y/N]: " "$1" > /dev/tty
    read -r reply < /dev/tty
    case "$reply" in [Yy]*) return 0 ;; *) return 1 ;; esac
}

# --- OS detection -----------------------------------------------------------
OS_FAMILY=""
OS_ID=""
OS_CODENAME=""

detect_os() {
    [ -f /etc/os-release ] || die "Cannot detect OS: /etc/os-release missing. Linux only."
    # shellcheck disable=SC1091
    . /etc/os-release
    OS_ID="$ID"
    OS_CODENAME="${VERSION_CODENAME:-}"
    case "$ID" in
        ubuntu|debian) OS_FAMILY="debian" ;;
        centos|rhel|fedora|rocky|almalinux|ol) OS_FAMILY="rhel" ;;
        *)
            case "${ID_LIKE:-}" in
                *debian*|*ubuntu*) OS_FAMILY="debian" ;;
                *rhel*|*fedora*|*centos*) OS_FAMILY="rhel" ;;
                *) die "Unsupported distribution: $ID" ;;
            esac
            ;;
    esac
    log "Detected OS: $ID ($OS_FAMILY)"
}

pkg_install() {
    if [ "$OS_FAMILY" = "debian" ]; then
        export DEBIAN_FRONTEND=noninteractive
        $SUDO apt-get update -qq -y
        $SUDO apt-get install -qq -y "$@"
    else
        $SUDO dnf install -q -y "$@"
    fi
}

# --- 1. Base dependencies ---------------------------------------------------
install_base_deps() {
    missing=""
    for cmd in git curl openssl dialog; do
        command -v "$cmd" >/dev/null 2>&1 || missing="$missing $cmd"
    done
    if [ -n "$missing" ]; then
        log "Installing missing packages:$missing"
        # shellcheck disable=SC2086
        pkg_install ca-certificates $missing
    else
        log "Base dependencies already installed"
    fi
}

# --- 2. Docker Engine + compose plugin --------------------------------------
docker_present() {
    command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1
}

install_docker() {
    if docker_present; then
        log "Docker already installed: $(docker --version)"
        return 0
    fi

    log "Installing Docker Engine and Compose plugin"
    if [ "$OS_FAMILY" = "debian" ]; then
        $SUDO install -m 0755 -d /etc/apt/keyrings
        curl -fsSL "https://download.docker.com/linux/${OS_ID}/gpg" \
            | $SUDO gpg --dearmor --yes -o /etc/apt/keyrings/docker.gpg
        $SUDO chmod a+r /etc/apt/keyrings/docker.gpg
        codename="${OS_CODENAME:-$(lsb_release -cs 2>/dev/null || echo stable)}"
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] https://download.docker.com/linux/${OS_ID} ${codename} stable" \
            | $SUDO tee /etc/apt/sources.list.d/docker.list >/dev/null
        pkg_install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
    else
        repo_distro="centos"
        case "$OS_ID" in
            fedora) repo_distro="fedora" ;;
            rhel)   repo_distro="rhel" ;;
        esac
        $SUDO dnf config-manager --add-repo "https://download.docker.com/linux/${repo_distro}/docker-ce.repo" 2>/dev/null \
            || $SUDO dnf-3 config-manager --add-repo "https://download.docker.com/linux/${repo_distro}/docker-ce.repo"
        pkg_install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
    fi

    log "Enabling and starting docker service"
    $SUDO systemctl enable --now docker || warn "Could not enable docker via systemctl; start it manually."

    # Let the target user run docker without sudo (effective on next login)
    if [ "$TARGET_USER" != "root" ]; then
        $SUDO usermod -aG docker "$TARGET_USER" || true
        log "Added $TARGET_USER to the docker group (takes effect on next login)"
    fi

    docker_present || die "Docker installation finished but 'docker compose' is still unavailable."
}

# --- 3. NVIDIA runtime for Docker --------------------------------------------
# The compose services run with `runtime: nvidia`. JetPack ships the NVIDIA
# Container Toolkit, but Docker only knows the runtime once it is registered in
# /etc/docker/daemon.json. sudo because the docker group applies on next login.
ensure_nvidia_runtime() {
    if $SUDO docker info --format '{{range $k, $v := .Runtimes}}{{$k}} {{end}}' 2>/dev/null \
        | tr ' ' '\n' | grep -qx nvidia; then
        log "NVIDIA runtime already registered in Docker"
        return 0
    fi

    if ! command -v nvidia-ctk >/dev/null 2>&1; then
        if [ -f /etc/nv_tegra_release ] && [ "$OS_FAMILY" = "debian" ]; then
            log "Installing the NVIDIA Container Toolkit"
            pkg_install nvidia-container-toolkit \
                || die "Could not install nvidia-container-toolkit. Install it and re-run."
        else
            warn "nvidia-ctk not found: install the NVIDIA Container Toolkit, then run 'sudo nvidia-ctk runtime configure --runtime=docker'."
            return 0
        fi
    fi

    log "Registering the NVIDIA runtime in Docker"
    $SUDO nvidia-ctk runtime configure --runtime=docker
    $SUDO systemctl restart docker || warn "Could not restart docker; restart it manually before the build step."
}

# --- 4. Clone the repository -------------------------------------------------
clone_repo() {
    if [ -e "$INSTALL_DIR" ]; then
        if [ -d "$INSTALL_DIR/.git" ] && [ -f "$INSTALL_DIR/utils/install.sh" ]; then
            log "Existing BotBrain checkout found at $INSTALL_DIR"
            if confirm "Update it with 'git pull' and continue?"; then
                git -C "$INSTALL_DIR" pull --ff-only || die "git pull failed; resolve manually in $INSTALL_DIR"
                return 0
            fi
            die "Keeping the existing checkout untouched. Re-run with --dir <other-path> to install elsewhere."
        fi
        die "$INSTALL_DIR already exists and is not a BotBrain checkout. Re-run with --dir <other-path>."
    fi

    log "Cloning BotBrain ($BRANCH) into $INSTALL_DIR"
    git clone --depth=1 --branch "$BRANCH" "$REPO_URL" "$INSTALL_DIR"

    # When running under sudo, hand ownership to the real user
    if [ "$(id -u)" = "0" ] && [ "$TARGET_USER" != "root" ]; then
        chown -R "$TARGET_USER":"$(id -gn "$TARGET_USER")" "$INSTALL_DIR"
    fi
}

# --- Main --------------------------------------------------------------------
log "BotBrain installer starting"
detect_os
install_base_deps
install_docker
ensure_nvidia_runtime
clone_repo

echo ""
log "BotBrain downloaded to: $INSTALL_DIR"

if [ "$NO_RUN" = "1" ] || ! has_tty; then
    [ "$NO_RUN" = "1" ] || warn "No terminal available; skipping the interactive wizard."
    echo ""
    echo "To finish the installation, run:"
    echo ""
    echo "  cd $INSTALL_DIR && sudo ./utils/install.sh"
    echo ""
    exit 0
fi

log "Launching the installation wizard"
cd "$INSTALL_DIR"
if [ "$(id -u)" = "0" ]; then
    exec ./utils/install.sh < /dev/tty > /dev/tty 2>&1
else
    exec sudo ./utils/install.sh < /dev/tty > /dev/tty 2>&1
fi
