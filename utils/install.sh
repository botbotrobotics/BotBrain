#!/bin/bash

if [ "$EUID" -ne 0 ]; then
    echo "Error: this script must be run with sudo."
    echo "Please run: sudo ./utils/install.sh"
    exit 1
fi

# This script lives in utils/; resolve the repository root and run from there
# so all relative paths (docker-compose.yaml, botbrain_ws/, supabase/, .env)
# keep working no matter where the script is invoked from.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

USER_HOME="$(getent passwd "${SUDO_USER:-$USER}" | cut -d: -f6)"
export PATH="$USER_HOME/.local/bin:$PATH"

# The images are built for JetPack 6 (L4T R36). On another L4T release the install
# completes, but YOLO and jtop fail; the welcome screen and the summary say so.
L4T_RELEASE=$(sed -n 's/^# \(R[0-9]*\) (release).*/\1/p' /etc/nv_tegra_release 2>/dev/null)
L4T_WARNING=""
if [ -n "$L4T_RELEASE" ] && [ "$L4T_RELEASE" != "R36" ]; then
    L4T_WARNING="this Jetson runs L4T $L4T_RELEASE. BotBrain requires JetPack 6.2 (L4T R36): YOLO and jtop will not work."
fi

# Install pip3 if not already installed
echo "=========================================="
echo "Checking for pip3..."
echo "=========================================="

if ! command -v pip3 &> /dev/null; then
    echo "pip3 is not installed. Installing python3-pip..."
    apt update
    apt install -y python3-pip

    if [ $? -eq 0 ]; then
        echo "✓ pip3 installed successfully!"
    else
        echo "✗ Warning: Failed to install pip3"
        echo "Please install it manually with: sudo apt install python3-pip"
    fi
else
    echo "✓ pip3 is already installed."
fi

echo ""

# Install jtop for Jetson Nano monitoring
echo "=========================================="
echo "Installing jtop (Jetson stats tool)..."
echo "=========================================="

# Pinned to match the jetson-stats client baked into botbrain:base — the ROS2
# jtop_publisher node refuses to connect on any host/client version mismatch,
# so this must be bumped together with that image (see supabase/docker-compose.yml
# for the same exact-pin convention used for every other cross-boundary dependency).
JTOP_PIN_VERSION="4.3.2"
CURRENT_JTOP_VERSION=$(jtop --version 2>/dev/null | awk '{print $NF}')

# pip ships jtop.service as package data under <prefix>/jetson_stats/ but never
# registers it with systemd: that step lives in a setup.py hook, which modern pip
# does not run when it builds a wheel. jetson-stats 4.3.2 has no CLI flag for it
# either (only the interactive 'jetson_config' TUI), so an unattended installer has
# to copy the unit itself. Without it /run/jtop.sock is never created and
# bot_jetson_stats fails on_configure() on every boot.
find_jtop_unit() {
    local dir
    # The prefix depends on how pip was invoked, so probe rather than hardcode.
    for dir in /usr/local/jetson_stats /usr/jetson_stats /opt/jetson_stats; do
        if [ -f "$dir/jtop.service" ]; then
            echo "$dir/jtop.service"
            return 0
        fi
    done
    return 1
}

install_jtop_service() {
    local unit attempt
    if ! unit=$(find_jtop_unit); then
        echo "  Could not find jtop.service in any known jetson-stats prefix."
        return 1
    fi

    # Copied, not symlinked: a pip upgrade rewrites the file under that prefix.
    echo "Registering $unit with systemd..."
    install -m 644 "$unit" /etc/systemd/system/jtop.service || return 1
    systemctl daemon-reload || return 1
    systemctl enable --now jtop.service || return 1

    # The unit reports active slightly before the socket appears, and the socket is
    # what the containerised node actually connects to -- wait for both.
    for attempt in $(seq 1 15); do
        if systemctl is-active --quiet jtop.service && [ -S /run/jtop.sock ]; then
            return 0
        fi
        sleep 1
    done
    echo "  jtop.service did not produce /run/jtop.sock within 15s."
    return 1
}

# Re-surfaced in the closing summary: this block runs long before the dialog TUI,
# so a warning printed only here scrolls away unread.
JTOP_WARNING=""

if ! systemctl is-active --quiet jtop.service || [ "$CURRENT_JTOP_VERSION" != "$JTOP_PIN_VERSION" ]; then
    echo "jtop.service is not active or not at the pinned version (found: ${CURRENT_JTOP_VERSION:-none}, need: $JTOP_PIN_VERSION). Installing jetson-stats..."

    if ! sudo -H pip3 install "jetson-stats==$JTOP_PIN_VERSION"; then
        JTOP_WARNING="pip failed to install jetson-stats==$JTOP_PIN_VERSION."
    elif ! install_jtop_service; then
        JTOP_WARNING="jetson-stats $JTOP_PIN_VERSION installed, but jtop.service did not come up."
    fi

    if [ -n "$JTOP_WARNING" ]; then
        echo "✗ Warning: $JTOP_WARNING"
        echo "  bot_jetson_stats will stay 'unconfigured' and publish no board telemetry."
        echo "  Retry after the install with:"
        echo "    sudo -H pip3 install jetson-stats==$JTOP_PIN_VERSION"
        echo "    sudo cp /usr/local/jetson_stats/jtop.service /etc/systemd/system/"
        echo "    sudo systemctl daemon-reload && sudo systemctl enable --now jtop.service"
    else
        echo "✓ jetson-stats $JTOP_PIN_VERSION installed and jtop.service is active!"
    fi
else
    echo "✓ jtop.service is already active."
fi

echo ""

# Check if dialog is installed, if not install it
if ! command -v dialog &> /dev/null; then
    echo "Dialog is not installed. Installing dialog..."

    # Detect the operating system and install dialog
    if [ -f /etc/os-release ]; then
        . /etc/os-release
        OS=$ID
    elif [ "$(uname)" = "Darwin" ]; then
        OS="macos"
    else
        echo "Unable to detect operating system."
        exit 1
    fi

    case $OS in
        ubuntu|debian)
            sudo apt-get update
            sudo apt-get install -y dialog
            ;;
        fedora|rhel|centos)
            sudo dnf install -y dialog || sudo yum install -y dialog
            ;;
        arch|manjaro)
            sudo pacman -S --noconfirm dialog
            ;;
        macos)
            if command -v brew &> /dev/null; then
                brew install dialog
            else
                echo "Homebrew is not installed. Please install Homebrew first: https://brew.sh"
                exit 1
            fi
            ;;
        *)
            echo "Unsupported operating system: $OS"
            echo "Please install 'dialog' manually and run this script again."
            exit 1
            ;;
    esac

    # Verify installation
    if ! command -v dialog &> /dev/null; then
        echo "Failed to install dialog. Please install it manually."
        exit 1
    fi

    echo "Dialog installed successfully!"
fi

# Raise kernel socket buffer ceiling for CycloneDDS
echo ""
echo "=========================================="
echo "Raising kernel socket buffer limits for DDS..."
echo "=========================================="

cat > /etc/sysctl.d/99-botbrain-dds.conf << 'EOF'
net.core.rmem_max = 2147483647
net.core.wmem_max = 2147483647
EOF
sysctl --system > /dev/null 2>&1

if [ "$(sysctl -n net.core.rmem_max 2>/dev/null)" = "2147483647" ]; then
    echo "✓ net.core.rmem_max/wmem_max raised for CycloneDDS"
else
    echo "✗ Warning: Failed to apply DDS socket buffer limits. Check /etc/sysctl.d/99-botbrain-dds.conf and run: sudo sysctl --system"
fi

# Put the Jetson in its highest-performance power mode (MAXN_SUPER, else MAXN).
# Boards without nvpmodel or without such a mode are left as they are. The mode
# persists across reboots.
echo ""
echo "=========================================="
echo "Setting the Jetson power mode..."
echo "=========================================="

# pick_power_mode <nvpmodel.conf> -> "<id> <name>" of MAXN_SUPER, else MAXN
pick_power_mode() {
    local want id
    for want in MAXN_SUPER MAXN; do
        id=$(sed -n "s/^< POWER_MODEL ID=\([0-9]*\) NAME=${want} >.*/\1/p" "$1" | head -n1)
        if [ -n "$id" ]; then
            echo "$id $want"
            return 0
        fi
    done
    return 1
}

POWER_MODE_NOTE=""
if ! command -v nvpmodel > /dev/null 2>&1 || [ ! -f /etc/nvpmodel.conf ]; then
    POWER_MODE_NOTE="unchanged -- nvpmodel not found (not a Jetson)"
elif ! PM_PICK=$(pick_power_mode /etc/nvpmodel.conf); then
    POWER_MODE_NOTE="unchanged -- this board has no MAXN mode"
else
    PM_ID=${PM_PICK%% *}
    PM_NAME=${PM_PICK#* }
    # If nvpmodel asks to reboot now, answer no: the installer asks for a reboot at the end.
    if PM_OUT=$(echo "no" | nvpmodel -m "$PM_ID" 2>&1); then
        POWER_MODE_NOTE="$PM_NAME"
    else
        POWER_MODE_NOTE="unchanged -- 'nvpmodel -m $PM_ID' failed: $PM_OUT"
    fi
fi

if [ "$POWER_MODE_NOTE" = "${PM_NAME:-}" ] && [ -n "$POWER_MODE_NOTE" ]; then
    echo "✓ Power mode set to $POWER_MODE_NOTE"
else
    echo "• Power mode $POWER_MODE_NOTE"
fi

# Set purple color scheme for dialog with different tones
export DIALOGRC="/tmp/dialogrc_custom"
cat > "$DIALOGRC" << 'EOF'
# Dialog color configuration
use_colors = ON
screen_color = (WHITE,BLACK,OFF)
shadow_color = (BLACK,BLACK,ON)
dialog_color = (WHITE,MAGENTA,OFF)
title_color = (WHITE,MAGENTA,ON)
border_color = (WHITE,MAGENTA,OFF)
border2_color = (WHITE,MAGENTA,OFF)
button_active_color = (BLACK,WHITE,ON)
button_inactive_color = (WHITE,MAGENTA,OFF)
button_key_active_color = (BLACK,WHITE,ON)
button_key_inactive_color = (WHITE,MAGENTA,OFF)
button_label_active_color = (BLACK,WHITE,ON)
button_label_inactive_color = (WHITE,MAGENTA,OFF)
inputbox_color = (WHITE,MAGENTA,OFF)
inputbox_border_color = (WHITE,MAGENTA,OFF)
inputbox_border2_color = (WHITE,MAGENTA,OFF)
searchbox_color = (WHITE,MAGENTA,OFF)
searchbox_title_color = (WHITE,MAGENTA,ON)
searchbox_border_color = (WHITE,MAGENTA,OFF)
searchbox_border2_color = (WHITE,MAGENTA,OFF)
position_indicator_color = (WHITE,MAGENTA,ON)
menubox_color = (WHITE,MAGENTA,OFF)
menubox_border_color = (WHITE,MAGENTA,OFF)
menubox_border2_color = (WHITE,MAGENTA,OFF)
item_color = (WHITE,MAGENTA,OFF)
item_selected_color = (BLACK,WHITE,ON)
tag_color = (WHITE,MAGENTA,OFF)
tag_selected_color = (BLACK,WHITE,ON)
tag_key_color = (WHITE,MAGENTA,OFF)
tag_key_selected_color = (BLACK,WHITE,ON)
check_color = (WHITE,MAGENTA,OFF)
check_selected_color = (BLACK,WHITE,ON)
uarrow_color = (WHITE,MAGENTA,ON)
darrow_color = (WHITE,MAGENTA,ON)
EOF

# ---------------------------------------------------------------------------
# Configuration wizard (step machine with Back navigation)
#
# Every page exposes three buttons:
#   Next  -> advance to the next page          (dialog exit code 0)
#   Back  -> return to the previous page        (dialog exit code 3, --extra-button)
#   Exit  -> abort the installation             (dialog exit code 1/255, cancel/ESC)
#
# Each step function only collects values into variables. Files are written
# only AFTER the final confirmation, so navigating Back never leaves partial
# state behind. Going Back re-shows the page with empty fields so the user can
# type a fresh, correct value.
# ---------------------------------------------------------------------------

# Button layout for the data pages (positions are fixed by dialog):
#   OK    -> left   button -> "Back"  (exit code 0)
#   Extra -> middle button -> "Next"  (exit code 3, the value-capturing button)
#   Cancel-> right  button -> "Exit"  (exit code 1)
# The default focus is the middle "Next" button so Enter advances.
NAV_BACK="Back"
NAV_NEXT="Next"
NAV_EXIT="Exit"
NAV_FLAGS="--default-button extra --ok-label $NAV_BACK --extra-button --extra-label $NAV_NEXT --cancel-label $NAV_EXIT"

# Defaults so going Back and changing earlier answers stays consistent
WEB_PORT="80"
TITA_NAMESPACE=""
FRONT_SERIAL=""
REAR_SERIAL=""

# Local Supabase backend defaults (used for the "default" installation type
# and as fallbacks for fields left blank in the "custom" form)
SB_MODE="default"
SB_KONG_HTTP_PORT="8000"
SB_KONG_HTTPS_PORT="8443"
SB_PG_PORT="5432"
SB_PUBLIC_URL=""      # blank -> derived: http://localhost:<api port>
SB_SITE_URL=""        # blank -> derived from the web server port
SB_DASH_USER="supabase"

# Abort cleanly (used for Exit/ESC on any page)
cancel_install() {
    rm -f "$TEMP_FORM" 2>/dev/null
    clear
    echo "Installation cancelled by user."
    exit 1
}

# --- Step 1: Welcome ---
step_welcome() {
    local text="\nWelcome to the BotBrain Workspace Installation Wizard\n\nThis installer will guide you through the setup process for your BotBrain workspace environment.\n\nUse Continue to start or Exit to quit. On every page you can press Back to return to the previous step."
    local height=13
    if [ -n "$L4T_WARNING" ]; then
        text="$text\n\nWARNING: $L4T_WARNING"
        height=17
    fi
    dialog --title "BotBrain Workspace Installer" \
           --default-button no \
           --yes-label "$NAV_EXIT" --no-label "Continue" \
           --yesno "$text" $height 70
    case $? in
        1) return 0 ;;        # Continue (right button = No)
        *) cancel_install ;;  # Exit (left button = Yes) or ESC
    esac
}

# --- Step 2: Robot model ---
step_robot_model() {
    while true; do
        ROBOT_MODEL=$(dialog --title "Robot Model Selection" \
                             $NAV_FLAGS \
                             --menu "\nSelect your robot model:" 15 70 6 \
                             "go2" "Unitree Go2" \
                             "go2w" "Unitree Go2W" \
                             "g1" "Unitree G1" \
                             "tita" "Tita" \
                             "other" "Custom Robot" \
                             3>&1 1>&2 2>&3)
        case $? in
            3) ;;
            0) return 2 ;;
            *) cancel_install ;;
        esac

        # Reset dependent values each time this step is (re)entered
        WEB_PORT="80"
        TITA_NAMESPACE=""

        # Custom model name
        if [ "$ROBOT_MODEL" = "other" ]; then
            CUSTOM_MODEL=$(dialog --title "Custom Robot Model" \
                                  $NAV_FLAGS \
                                  --inputbox "\nEnter your robot model name:" 10 70 \
                                  3>&1 1>&2 2>&3)
            case $? in
                3) ROBOT_MODEL="$CUSTOM_MODEL" ;;
                0) continue ;;
                *) cancel_install ;;
            esac
        fi

        # Tita namespace
        if [ "$ROBOT_MODEL" = "tita" ]; then
            TITA_NAMESPACE=$(dialog --title "Tita Namespace Configuration" \
                                    $NAV_FLAGS \
                                    --inputbox "\nEnter the Tita namespace for your robot:\n\n(This is used for robot-specific communication)" 12 70 \
                                    3>&1 1>&2 2>&3)
            case $? in
                3) ;;
                0) continue ;;
                *) cancel_install ;;
            esac
        fi

        return 0
    done
}

# --- Network interfaces (auto-detected, no wizard page) ---
# The DDS/robot interface is the physical ethernet port. It is detected from
# /sys/class/net so it is found even when no cable is connected at install
# time (the robot may be plugged in later); an interface with an active link
# is preferred when there is more than one. The Wi-Fi interface is the first
# wireless-capable device. If detection fails, the user is asked manually
# after the wizard, before the configuration is saved.
detect_network_interfaces() {
    NETWORK_INTERFACE=""
    WIFI_INTERFACE=""
    if [ "$(uname)" = "Darwin" ]; then
        NETWORK_INTERFACE=$(networksetup -listallhardwareports 2>/dev/null | awk '/Hardware Port: (Ethernet|.*LAN)/ {getline; print $2; exit}')
        WIFI_INTERFACE=$(networksetup -listallhardwareports 2>/dev/null | awk '/Wi-Fi|AirPort/ {getline; print $2; exit}')
        return 0
    fi

    local first_ethernet=""
    for dev in /sys/class/net/*; do
        local iface
        iface=$(basename "$dev")
        [ "$iface" = "lo" ] && continue
        if [ -e "$dev/wireless" ]; then
            [ -z "$WIFI_INTERFACE" ] && WIFI_INTERFACE="$iface"
            continue
        fi
        [ -e "$dev/device" ] || continue                          # skip virtual devices (docker0, veth, bridges)
        [ "$(cat "$dev/type" 2>/dev/null)" = "1" ] || continue    # ethernet only
        [ -z "$first_ethernet" ] && first_ethernet="$iface"
        if [ "$(cat "$dev/carrier" 2>/dev/null)" = "1" ] && [ -z "$NETWORK_INTERFACE" ]; then
            NETWORK_INTERFACE="$iface"                            # prefer a port with an active link
        fi
    done
    [ -z "$NETWORK_INTERFACE" ] && NETWORK_INTERFACE="$first_ethernet"
    return 0
}

# Fallback prompt used only when auto-detection fails
ask_interface() {
    dialog --title "$1" \
           --inputbox "\nCould not auto-detect the $2.\n\nPlease enter the interface name manually:" 12 70 \
           3>&1 1>&2 2>&3 || cancel_install
}

# --- Step 3: Wi-Fi credentials ---
step_wifi_credentials() {
    TEMP_FORM=$(mktemp)
    dialog --title "Wi-Fi Credentials Configuration" \
           $NAV_FLAGS \
           --form "\nEnter the default Wi-Fi credentials:\n\nThese will be used for automatic Wi-Fi connection." 14 70 2 \
           "SSID:" 1 1 "" 1 20 40 0 \
           "Password:" 2 1 "" 2 20 40 0 \
           2> "$TEMP_FORM"
    case $? in
        3)
            WIFI_SSID=$(sed -n '1p' "$TEMP_FORM")
            WIFI_PASSWORD=$(sed -n '2p' "$TEMP_FORM")
            rm -f "$TEMP_FORM"
            return 0
            ;;
        0) rm -f "$TEMP_FORM"; return 2 ;;
        *) cancel_install ;;
    esac
}

# --- Step 4: Supabase (local backend) ---
# A self-hosted Supabase stack (./supabase) is installed on this machine; all
# keys and passwords are generated automatically. "Default" uses the standard
# ports/URLs; "Custom" lets the user override them (blank field = default).
step_supabase() {
    while true; do
        SB_MODE=$(dialog --title "Supabase Backend Installation" \
                         $NAV_FLAGS \
                         --menu "\nA local Supabase backend (database, authentication, storage)\nwill be installed for the web interface.\nAll secrets and API keys are generated automatically.\n\nChoose the installation type:" 17 70 2 \
                         "default" "Default installation (recommended)" \
                         "custom" "Custom (ports, URLs, dashboard user)" \
                         3>&1 1>&2 2>&3)
        case $? in
            3) ;;
            0) return 2 ;;
            *) cancel_install ;;
        esac

        # Reset to defaults each time this step is (re)entered
        SB_KONG_HTTP_PORT="8000"
        SB_KONG_HTTPS_PORT="8443"
        SB_PG_PORT="5432"
        SB_PUBLIC_URL=""
        SB_SITE_URL=""
        SB_DASH_USER="supabase"

        if [ "$SB_MODE" = "custom" ]; then
            TEMP_FORM=$(mktemp)
            dialog --title "Supabase Custom Configuration" \
                   $NAV_FLAGS \
                   --form "\nCustomize the local Supabase backend.\nLeave a field blank to use the default value.\n" 20 78 6 \
                   "API port (Kong HTTP) [8000]:"        1 1 "" 1 40 30 6 \
                   "API TLS port (Kong HTTPS) [8443]:"   2 1 "" 2 40 30 6 \
                   "Postgres port [5432]:"               3 1 "" 3 40 30 6 \
                   "Public URL [http://localhost:8000]:" 4 1 "" 4 40 30 120 \
                   "Site URL [web server address]:"      5 1 "" 5 40 30 120 \
                   "Dashboard username [supabase]:"      6 1 "" 6 40 30 60 \
                   2> "$TEMP_FORM"
            case $? in
                3)
                    _v=$(sed -n '1p' "$TEMP_FORM"); [ -n "$_v" ] && SB_KONG_HTTP_PORT="$_v"
                    _v=$(sed -n '2p' "$TEMP_FORM"); [ -n "$_v" ] && SB_KONG_HTTPS_PORT="$_v"
                    _v=$(sed -n '3p' "$TEMP_FORM"); [ -n "$_v" ] && SB_PG_PORT="$_v"
                    _v=$(sed -n '4p' "$TEMP_FORM"); [ -n "$_v" ] && SB_PUBLIC_URL="$_v"
                    _v=$(sed -n '5p' "$TEMP_FORM"); [ -n "$_v" ] && SB_SITE_URL="$_v"
                    _v=$(sed -n '6p' "$TEMP_FORM"); [ -n "$_v" ] && SB_DASH_USER="$_v"
                    rm -f "$TEMP_FORM"
                    ;;
                0) rm -f "$TEMP_FORM"; continue ;;
                *) cancel_install ;;
            esac
        fi
        return 0
    done
}

# --- Step 5: Front camera ---
step_front_camera() {
    FRONT_SERIAL=$(dialog --title "Front Camera Serial Number" \
                          $NAV_FLAGS \
                          --inputbox "\nEnter the serial number of your front RealSense camera:\n\n(Leave empty if there is no front camera. You can find the serial on the camera label or using 'rs-enumerate-devices')" 12 70 \
                          "$FRONT_SERIAL" \
                          3>&1 1>&2 2>&3)
    case $? in
        3) return 0 ;;
        0) return 2 ;;
        *) cancel_install ;;
    esac
}

# --- Step 6: Rear camera ---
step_rear_camera() {
    REAR_SERIAL=$(dialog --title "Rear Camera Serial Number" \
                         $NAV_FLAGS \
                         --inputbox "\nEnter the serial number of your rear RealSense camera:\n\n(Leave empty if there is no rear camera. You can find the serial on the camera label or using 'rs-enumerate-devices')" 12 70 \
                         "$REAR_SERIAL" \
                         3>&1 1>&2 2>&3)
    case $? in
        3) return 0 ;;
        0) return 2 ;;
        *) cancel_install ;;
    esac
}

# --- Step 7: Confirmation ---
step_confirm() {
    dialog --title "Installation Confirmation" \
           --default-button extra --yes-label "$NAV_BACK" --extra-button --extra-label "Install" --no-label "$NAV_EXIT" \
           --yesno "\nConfiguration complete!\n\nYour BotBrain Workspace will be configured with:\n\n• Robot Model: $ROBOT_MODEL\n• Network Interface: ${NETWORK_INTERFACE:-<not detected>} (auto-detected)\n• Wi-Fi Interface: ${WIFI_INTERFACE:-<not detected>} (auto-detected)\n• Wi-Fi SSID: $WIFI_SSID\n• Supabase Backend: $SB_MODE (local, self-hosted)\n• Front Camera Serial: ${FRONT_SERIAL:-<none>}\n• Rear Camera Serial: ${REAR_SERIAL:-<none>}\n\nThe installation will:\n\n1. Pull Docker images from docker-compose\n2. Set up and enable botbrain.service\n3. Set up and enable web_server.service\n4. Set up and enable supabase.service\n5. Set up and enable the clock guard\n6. Install and configure the local Supabase backend\n7. Start builder services (builder_base, builder_yolo, web_server_builder)\n\nThis process may take several minutes.\n\nButtons: Back (left) to review, Exit (right) to abort, Install (center) to proceed." 29 70
    case $? in
        3) return 0 ;;
        0) return 2 ;;
        *) cancel_install ;;
    esac
}

# --- Wizard navigation loop ---
detect_network_interfaces

STEP=1
TOTAL_STEPS=7
while [ "$STEP" -le "$TOTAL_STEPS" ]; do
    case $STEP in
        1)  step_welcome ;;
        2)  step_robot_model ;;
        3)  step_wifi_credentials ;;
        4)  step_supabase ;;
        5)  step_front_camera ;;
        6)  step_rear_camera ;;
        7)  step_confirm ;;
    esac
    rc=$?
    if [ "$rc" -eq 0 ]; then
        STEP=$((STEP + 1))
    elif [ "$rc" -eq 2 ]; then
        STEP=$((STEP - 1))
        [ "$STEP" -lt 1 ] && STEP=1
    fi
done

# ---------------------------------------------------------------------------
# Persist configuration (only reached after the user confirmed with Install)
# ---------------------------------------------------------------------------

# Interfaces are auto-detected; ask manually only if detection failed
if [ -z "$NETWORK_INTERFACE" ]; then
    NETWORK_INTERFACE=$(ask_interface "Network Interface Configuration" "network interface for ROS2/DDS communication")
fi
if [ -z "$WIFI_INTERFACE" ]; then
    WIFI_INTERFACE=$(ask_interface "Wi-Fi Interface Configuration" "Wi-Fi interface")
fi

# Update cyclonedds_config.xml with selected network interface
CYCLONEDDS_CONFIG="botbrain_ws/cyclonedds_config.xml"
# Per-robot file, not versioned: create it from the template on first install
[ -f "$CYCLONEDDS_CONFIG" ] || cp -p "utils/templates/cyclonedds_config.xml" "$CYCLONEDDS_CONFIG"

if [ -f "$CYCLONEDDS_CONFIG" ]; then
    # Update the ethernet interface in cyclonedds_config.xml (keeping loopback interface unchanged)
    sed -i.bak "/<NetworkInterface name=\"lo\"/! s/<NetworkInterface name=\"[^\"]*\" priority=\"10\"/<NetworkInterface name=\"$NETWORK_INTERFACE\" priority=\"10\"/" "$CYCLONEDDS_CONFIG"

    # Delete backup file
    rm -f "${CYCLONEDDS_CONFIG}.bak"

    echo "Updated cyclonedds_config.xml with network interface: $NETWORK_INTERFACE"
else
    echo "Warning: $CYCLONEDDS_CONFIG not found. Skipping CycloneDDS configuration."
fi

# Derive the final Supabase URLs (blank custom fields fall back to defaults)
[ -z "$SB_PUBLIC_URL" ] && SB_PUBLIC_URL="http://localhost:${SB_KONG_HTTP_PORT}"
if [ -z "$SB_SITE_URL" ]; then
    if [ "$WEB_PORT" = "80" ]; then
        SB_SITE_URL="http://localhost"
    else
        SB_SITE_URL="http://localhost:${WEB_PORT}"
    fi
fi

# Create .env file in root directory (for docker-compose.yaml).
# The anon key is generated by the local Supabase setup later in the install
# and patched into this file before the web frontend is built.
ENV_FILE=".env"
cat > "$ENV_FILE" << EOF
NEXT_PUBLIC_SUPABASE_URL=$SB_PUBLIC_URL
NEXT_PUBLIC_SUPABASE_ANON_KEY=pending-generated-during-install
PORT=$WEB_PORT
EOF
echo "Created .env file at $ENV_FILE (anon key added after Supabase setup)"

# Update robot_config.yaml with all selections
CONFIG_FILE="botbrain_ws/robot_config.yaml"
# Per-robot file, not versioned: create it from the template on first install
[ -f "$CONFIG_FILE" ] || cp -p "utils/templates/robot_config.yaml" "$CONFIG_FILE"

if [ -f "$CONFIG_FILE" ]; then
    # Create temporary file with all updates
    cp "$CONFIG_FILE" "${CONFIG_FILE}.tmp"

    # Apply all sed replacements to the temporary file
    sed -i "s/robot_model: \".*\"/robot_model: \"$ROBOT_MODEL\"/" "${CONFIG_FILE}.tmp"

    # If Tita was selected, also update the namespace
    if [ "$ROBOT_MODEL" = "tita" ] && [ -n "$TITA_NAMESPACE" ]; then
        sed -i "s/tita_namespace: \".*\"/tita_namespace: \"$TITA_NAMESPACE\"/" "${CONFIG_FILE}.tmp"
    fi

    sed -i "s/network_interface: \".*\"/network_interface: \"$NETWORK_INTERFACE\"/" "${CONFIG_FILE}.tmp"
    sed -i "s/wifi_interface: \".*\"/wifi_interface: \"$WIFI_INTERFACE\"/" "${CONFIG_FILE}.tmp"
    sed -i "s/wifi_ssid: \".*\"/wifi_ssid: \"$WIFI_SSID\"/" "${CONFIG_FILE}.tmp"
    sed -i "s/wifi_password: \".*\"/wifi_password: \"$WIFI_PASSWORD\"/" "${CONFIG_FILE}.tmp"
    # Camera serials live under the nested camera_serial_number block.
    # An empty serial means "no camera on that side" (realsense.launch.py skips it).
    sed -i "s/^    front: .*/    front: '$FRONT_SERIAL'/" "${CONFIG_FILE}.tmp"
    sed -i "s/^    back: .*/    back: '$REAR_SERIAL'/" "${CONFIG_FILE}.tmp"

    # Replace the original file with the temporary file
    mv "${CONFIG_FILE}.tmp" "$CONFIG_FILE"

    echo "Updated robot_config.yaml with all configuration settings"
else
    clear
    echo "Error: $CONFIG_FILE not found!"
    exit 1
fi

# Installation with progress tracking using mixedgauge
clear

# Clear/create log file at the start
> /tmp/install_log.txt

# Labels for the installation tasks shown in the progress display
TASK_LABELS=(
    "Pull Docker images"
    "Setup botbrain.service"
    "Setup web_server.service"
    "Setup supabase.service"
    "Setup clock guard"
    "Install and configure Supabase"
    "Start builder services"
)

# Render the progress screen. Each argument is the state of one task:
#   0 -> done (✓)   7 -> running ($2-style animation text)   anything else -> pending
render_progress() {
    local animation=$1; shift
    local text="\n"
    local i=0
    for state in "$@"; do
        local status="   "
        [[ "$state" == "0" ]] && status=" ✓ "
        [[ "$state" == "7" ]] && status="$animation"
        text+="[$status] ${TASK_LABELS[$i]}\n\n"
        i=$((i + 1))
    done
    dialog --title "Installing BotBrain Workspace" --infobox "$text" 19 70
}

# Function to show progress (static version for completion)
show_progress() {
    render_progress " ● " "$@"
}

# Animated progress display for running tasks
show_progress_animated() {
    local dots=0
    while true; do
        local animation=""
        case $((dots % 4)) in
            0) animation="   " ;;
            1) animation=".  " ;;
            2) animation=".. " ;;
            3) animation="..." ;;
        esac
        render_progress "$animation" "$@"
        dots=$((dots + 1))
        sleep 0.5
    done
}

# Step 1: Pull Docker images
if [ -f "docker-compose.yml" ] || [ -f "docker-compose.yaml" ]; then
    show_progress_animated "7" "-" "-" "-" "-" "-" "-" &
    DIALOG_PID=$!

    echo "=== Docker Compose Pull Output ===" >> /tmp/install_log.txt
    docker compose pull >> /tmp/install_log.txt 2>&1
    PULL_RESULT=$?

    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null

    echo "Docker pull exit code: $PULL_RESULT" >> /tmp/install_log.txt
    echo "" >> /tmp/install_log.txt

    if [ $PULL_RESULT -ne 0 ]; then
        dialog --title "Installation Error" --msgbox "Failed to pull Docker images.\n\nCheck /tmp/install_log.txt for details." 10 70
        clear
        exit 1
    fi
else
    dialog --title "Installation Error" --msgbox "docker-compose.yaml file not found in the current directory." 10 70
    clear
    exit 1
fi

# Step 2: Set up botbrain.service
show_progress_animated "0" "7" "-" "-" "-" "-" "-" &
DIALOG_PID=$!

if [ -f "utils/systemd/botbrain.service" ]; then
    # The workspace path is the repository root
    WORKSPACE_PATH="$REPO_ROOT"

    # Create a temporary service file with the correct working directory
    sed "s|BOTBRAIN_WORKSPACE_PATH|$WORKSPACE_PATH|g" utils/systemd/botbrain.service > /tmp/botbrain.service.tmp

    # Copy the modified service file to systemd
    cp /tmp/botbrain.service.tmp /etc/systemd/system/botbrain.service >> /tmp/install_log.txt 2>&1
    systemctl daemon-reload >> /tmp/install_log.txt 2>&1
    systemctl enable botbrain.service >> /tmp/install_log.txt 2>&1
    BOTBRAIN_ENABLE_RESULT=$?

    # Clean up temporary file
    rm -f /tmp/botbrain.service.tmp

    if [ $BOTBRAIN_ENABLE_RESULT -ne 0 ]; then
        kill $DIALOG_PID 2>/dev/null
        wait $DIALOG_PID 2>/dev/null
        dialog --title "Installation Error" --msgbox "Failed to set up botbrain.service.\n\nCheck /tmp/install_log.txt for details." 10 70
        clear
        exit 1
    fi
else
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "utils/systemd/botbrain.service file not found in the repository." 10 70
    clear
    exit 1
fi

kill $DIALOG_PID 2>/dev/null
wait $DIALOG_PID 2>/dev/null

# Step 3: Set up web_server.service
show_progress_animated "0" "0" "7" "-" "-" "-" "-" &
DIALOG_PID=$!

if [ -f "utils/systemd/web_server.service" ]; then
    # The workspace path is the repository root
    WORKSPACE_PATH="$REPO_ROOT"

    # Create a temporary service file with the correct working directory
    sed "s|BOTBRAIN_WORKSPACE_PATH|$WORKSPACE_PATH|g" utils/systemd/web_server.service > /tmp/web_server.service.tmp

    # Copy the modified service file to systemd
    cp /tmp/web_server.service.tmp /etc/systemd/system/web_server.service >> /tmp/install_log.txt 2>&1
    systemctl daemon-reload >> /tmp/install_log.txt 2>&1
    systemctl enable web_server.service >> /tmp/install_log.txt 2>&1
    WEB_SERVER_ENABLE_RESULT=$?

    # Clean up temporary file
    rm -f /tmp/web_server.service.tmp

    if [ $WEB_SERVER_ENABLE_RESULT -ne 0 ]; then
        kill $DIALOG_PID 2>/dev/null
        wait $DIALOG_PID 2>/dev/null
        dialog --title "Installation Error" --msgbox "Failed to set up web_server.service.\n\nCheck /tmp/install_log.txt for details." 10 70
        clear
        exit 1
    fi
else
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "utils/systemd/web_server.service file not found in the repository." 10 70
    clear
    exit 1
fi

kill $DIALOG_PID 2>/dev/null
wait $DIALOG_PID 2>/dev/null

# Step 4: Set up supabase.service
show_progress_animated "0" "0" "0" "7" "-" "-" "-" &
DIALOG_PID=$!

if [ -f "utils/systemd/supabase.service" ]; then
    # The workspace path is the repository root
    WORKSPACE_PATH="$REPO_ROOT"

    # Create a temporary service file with the correct working directory
    sed "s|BOTBRAIN_WORKSPACE_PATH|$WORKSPACE_PATH|g" utils/systemd/supabase.service > /tmp/supabase.service.tmp

    # Copy the modified service file to systemd
    cp /tmp/supabase.service.tmp /etc/systemd/system/supabase.service >> /tmp/install_log.txt 2>&1
    systemctl daemon-reload >> /tmp/install_log.txt 2>&1
    systemctl enable supabase.service >> /tmp/install_log.txt 2>&1
    SUPABASE_ENABLE_RESULT=$?

    # Clean up temporary file
    rm -f /tmp/supabase.service.tmp

    if [ $SUPABASE_ENABLE_RESULT -ne 0 ]; then
        kill $DIALOG_PID 2>/dev/null
        wait $DIALOG_PID 2>/dev/null
        dialog --title "Installation Error" --msgbox "Failed to set up supabase.service.\n\nCheck /tmp/install_log.txt for details." 10 70
        clear
        exit 1
    fi
else
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "utils/systemd/supabase.service file not found in the repository." 10 70
    clear
    exit 1
fi

kill $DIALOG_PID 2>/dev/null
wait $DIALOG_PID 2>/dev/null

# Step 5: Set up the clock guard (clock_guard.service, clock_save.service, clock_save.timer)
show_progress_animated "0" "0" "0" "0" "7" "-" "-" &
DIALOG_PID=$!

if [ -f "utils/systemd/clock_guard.service" ] && [ -f "utils/systemd/clock_save.service" ] && [ -f "utils/systemd/clock_save.timer" ]; then
    # The workspace path is the repository root
    WORKSPACE_PATH="$REPO_ROOT"

    # Copy each unit file to systemd with the correct script path
    for UNIT in clock_guard.service clock_save.service clock_save.timer; do
        sed "s|BOTBRAIN_WORKSPACE_PATH|$WORKSPACE_PATH|g" "utils/systemd/$UNIT" > "/tmp/$UNIT.tmp"
        cp "/tmp/$UNIT.tmp" "/etc/systemd/system/$UNIT" >> /tmp/install_log.txt 2>&1
        rm -f "/tmp/$UNIT.tmp"
    done
    systemctl daemon-reload >> /tmp/install_log.txt 2>&1
    systemctl enable clock_guard.service clock_save.timer >> /tmp/install_log.txt 2>&1
    CLOCK_ENABLE_RESULT=$?

    if [ $CLOCK_ENABLE_RESULT -ne 0 ]; then
        kill $DIALOG_PID 2>/dev/null
        wait $DIALOG_PID 2>/dev/null
        dialog --title "Installation Error" --msgbox "Failed to set up the clock guard.\n\nCheck /tmp/install_log.txt for details." 10 70
        clear
        exit 1
    fi
else
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "utils/systemd/clock_guard.service, clock_save.service or clock_save.timer not found in the repository." 10 70
    clear
    exit 1
fi

kill $DIALOG_PID 2>/dev/null
wait $DIALOG_PID 2>/dev/null

# Step 6: Install and configure the local Supabase backend
show_progress_animated "0" "0" "0" "0" "0" "7" "-" &
DIALOG_PID=$!

echo "=== Supabase Setup Output ===" >> /tmp/install_log.txt

# 5a. Create supabase/.env with generated secrets and pull the Supabase images
#     (setup.sh is idempotent: an existing .env and its secrets are kept)
sh supabase/setup.sh -y >> /tmp/install_log.txt 2>&1
SB_RESULT=$?
echo "supabase/setup.sh exit code: $SB_RESULT" >> /tmp/install_log.txt

if [ $SB_RESULT -ne 0 ]; then
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "Failed to set up the local Supabase backend.\n\nCheck /tmp/install_log.txt for details." 10 70
    clear
    exit 1
fi

# 5b. Apply the chosen configuration (defaults or the custom form values)
SB_API_EXTERNAL_URL="${SB_PUBLIC_URL}/auth/v1"
sed -i \
    -e "s|^SUPABASE_PUBLIC_URL=.*$|SUPABASE_PUBLIC_URL=${SB_PUBLIC_URL}|" \
    -e "s|^API_EXTERNAL_URL=.*$|API_EXTERNAL_URL=${SB_API_EXTERNAL_URL}|" \
    -e "s|^SITE_URL=.*$|SITE_URL=${SB_SITE_URL}|" \
    -e "s|^KONG_HTTP_PORT=.*$|KONG_HTTP_PORT=${SB_KONG_HTTP_PORT}|" \
    -e "s|^KONG_HTTPS_PORT=.*$|KONG_HTTPS_PORT=${SB_KONG_HTTPS_PORT}|" \
    -e "s|^POSTGRES_PORT=.*$|POSTGRES_PORT=${SB_PG_PORT}|" \
    -e "s|^DASHBOARD_USERNAME=.*$|DASHBOARD_USERNAME=${SB_DASH_USER}|" \
    supabase/.env >> /tmp/install_log.txt 2>&1

# 5c. Patch the generated anon key into the root .env (baked into the web build)
SB_ANON_KEY=$(grep '^ANON_KEY=' supabase/.env | head -n1 | cut -d= -f2-)
if [ -z "$SB_ANON_KEY" ]; then
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "Supabase setup did not produce an ANON_KEY in supabase/.env.\n\nCheck /tmp/install_log.txt for details." 10 70
    clear
    exit 1
fi
sed -i "s|^NEXT_PUBLIC_SUPABASE_ANON_KEY=.*$|NEXT_PUBLIC_SUPABASE_ANON_KEY=${SB_ANON_KEY}|" .env

# 5d. Start the Supabase stack through its service and apply the database schema
systemctl start supabase.service >> /tmp/install_log.txt 2>&1
SB_START_RESULT=$?
echo "systemctl start supabase.service exit code: $SB_START_RESULT" >> /tmp/install_log.txt

if [ $SB_START_RESULT -ne 0 ]; then
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "Failed to start supabase.service.\n\nCheck /tmp/install_log.txt and 'journalctl -u supabase.service' for details." 10 70
    clear
    exit 1
fi

sh supabase/run.sh migrate >> /tmp/install_log.txt 2>&1
SB_MIGRATE_RESULT=$?
echo "supabase migrate exit code: $SB_MIGRATE_RESULT" >> /tmp/install_log.txt

if [ $SB_MIGRATE_RESULT -ne 0 ]; then
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "Failed to apply the Supabase database schema.\n\nCheck /tmp/install_log.txt for details." 10 70
    clear
    exit 1
fi

kill $DIALOG_PID 2>/dev/null
wait $DIALOG_PID 2>/dev/null

# Verify .env file exists before building
if [ -f ".env" ]; then
    echo "Found .env file, contents:" >> /tmp/install_log.txt
    cat .env >> /tmp/install_log.txt
else
    echo "WARNING: .env file not found before build!" >> /tmp/install_log.txt
fi

# Step 7: Run builder services
show_progress_animated "0" "0" "0" "0" "0" "0" "7" &
DIALOG_PID=$!

echo "=== Docker Compose Up Builder Services Output ===" >> /tmp/install_log.txt
docker compose up -d builder_base builder_yolo web_server_builder >> /tmp/install_log.txt 2>&1
BUILD_RESULT=$?

echo "Docker compose up exit code: $BUILD_RESULT" >> /tmp/install_log.txt
echo "" >> /tmp/install_log.txt

if [ $BUILD_RESULT -ne 0 ]; then
    kill $DIALOG_PID 2>/dev/null
    wait $DIALOG_PID 2>/dev/null
    dialog --title "Installation Error" --msgbox "Failed to start builder services.\n\nCheck /tmp/install_log.txt for details." 10 70
    clear
    exit 1
fi

# Wait for all builder services to complete
# These containers are designed to build and then exit, so we wait for them to finish
echo "Waiting for builder services to complete..." >> /tmp/install_log.txt
BUILDER_BASE_ID=$(docker compose ps -q -a builder_base)
BUILDER_YOLO_ID=$(docker compose ps -q -a builder_yolo)
WEB_SERVER_BUILDER_ID=$(docker compose ps -q -a web_server_builder)

# Wait for each container to finish
if [ -n "$BUILDER_BASE_ID" ]; then
    echo "Waiting for builder_base to complete..." >> /tmp/install_log.txt
    docker wait "$BUILDER_BASE_ID" >> /tmp/install_log.txt 2>&1
fi

if [ -n "$BUILDER_YOLO_ID" ]; then
    echo "Waiting for builder_yolo to complete..." >> /tmp/install_log.txt
    docker wait "$BUILDER_YOLO_ID" >> /tmp/install_log.txt 2>&1
fi

if [ -n "$WEB_SERVER_BUILDER_ID" ]; then
    echo "Waiting for web_server_builder to complete..." >> /tmp/install_log.txt
    docker wait "$WEB_SERVER_BUILDER_ID" >> /tmp/install_log.txt 2>&1
fi

kill $DIALOG_PID 2>/dev/null
wait $DIALOG_PID 2>/dev/null

# Check if any of the builder services failed (non-zero exit code)
BUILDER_BASE_STATUS=$(docker inspect -f '{{.State.ExitCode}}' "$BUILDER_BASE_ID" 2>/dev/null || echo "1")
BUILDER_YOLO_STATUS=$(docker inspect -f '{{.State.ExitCode}}' "$BUILDER_YOLO_ID" 2>/dev/null || echo "1")
WEB_SERVER_BUILDER_STATUS=$(docker inspect -f '{{.State.ExitCode}}' "$WEB_SERVER_BUILDER_ID" 2>/dev/null || echo "1")

echo "builder_base exit code: $BUILDER_BASE_STATUS" >> /tmp/install_log.txt
echo "builder_yolo exit code: $BUILDER_YOLO_STATUS" >> /tmp/install_log.txt
echo "web_server_builder exit code: $WEB_SERVER_BUILDER_STATUS" >> /tmp/install_log.txt

if [ "$BUILDER_BASE_STATUS" -ne 0 ] || [ "$BUILDER_YOLO_STATUS" -ne 0 ] || [ "$WEB_SERVER_BUILDER_STATUS" -ne 0 ]; then
    dialog --title "Installation Error" --msgbox "One or more builder services failed during build.\n\nCheck /tmp/install_log.txt and docker logs for details." 10 70
    clear
    exit 1
fi

# Show completion
show_progress "0" "0" "0" "0" "0" "0" "0"
sleep 2

# Installation complete
clear
dialog --title "Installation Complete" \
       --msgbox "\nBotBrain Workspace installation completed successfully!\n\nAll components have been configured and installed:\n\n✓ Robot configuration saved\n✓ Docker images pulled\n✓ botbrain.service enabled\n✓ web_server.service enabled\n✓ supabase.service enabled and running\n✓ clock guard enabled\n✓ Supabase database schema applied\n✓ builder_base service running\n✓ builder_yolo service running\n✓ web_server_builder service running\n\nYou can now start using your BotBrain workspace." 22 70

clear
echo "Installation completed successfully!"
echo ""
echo "Configuration summary:"
echo "  - Robot model: $ROBOT_MODEL"
echo "  - Network interface: $NETWORK_INTERFACE (auto-detected)"
echo "  - Wi-Fi interface: $WIFI_INTERFACE (auto-detected)"
echo "  - Wi-Fi SSID: $WIFI_SSID"
echo "  - Supabase backend: $SB_MODE ($SB_PUBLIC_URL)"
echo "  - Front camera serial: ${FRONT_SERIAL:-<none>}"
echo "  - Rear camera serial: ${REAR_SERIAL:-<none>}"
echo ""
echo "Services status:"
echo "  - botbrain.service: enabled"
echo "  - web_server.service: enabled"
echo "  - supabase.service: enabled and started"
echo "  - clock_guard.service, clock_save.timer: enabled"
if [ -n "$JTOP_WARNING" ]; then
    echo "  - jtop.service: NOT ACTIVE -- $JTOP_WARNING"
    echo "      bot_jetson_stats will publish no board telemetry until this is fixed."
    echo "      sudo cp /usr/local/jetson_stats/jtop.service /etc/systemd/system/"
    echo "      sudo systemctl daemon-reload && sudo systemctl enable --now jtop.service"
else
    echo "  - jtop.service: enabled and started"
fi
echo "  - Power mode: $POWER_MODE_NOTE"
if [ -n "$L4T_WARNING" ]; then
    echo "  - JetPack: WARNING -- $L4T_WARNING"
fi
echo ""
echo "Supabase:"
echo "  - API URL: $SB_PUBLIC_URL"
echo "  - Studio dashboard: $SB_PUBLIC_URL (login: $SB_DASH_USER)"
echo "  - Keys and passwords: sh supabase/run.sh secrets"
echo "  - Manage: sudo systemctl start|stop supabase.service"
echo ""
echo "Installation complete!"