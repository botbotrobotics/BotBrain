SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_FILE="$SCRIPT_DIR/robot_config.yaml"

if [ ! -f "$CONFIG_FILE" ]; then
    echo "⚠️  Robot Setup Warning: Configuration file not found at $CONFIG_FILE"
    return 1
fi

# Wait for the DDS interface to be up with an IPv4 address before sourcing the
# robot setup. The setup script reconfigures this interface via nmcli, which
# briefly tears it down; CycloneDDS binds it by name (cyclonedds_config.xml) and
# aborts the process outright if it is missing at startup -- taking robot_node,
# and with it the whole state_machine bring-up, down for the rest of the boot.
# The interface name is read from the config so it stays user-configurable.
NETWORK_INTERFACE=$(grep "^\s*network_interface:" "$CONFIG_FILE" | sed -e 's/#.*//' -e 's/.*://' -e 's/"//g' -e "s/'//g" -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//')

if [ -n "$NETWORK_INTERFACE" ]; then
    # Bounded wait: on a robot with no cable attached the stack should still come
    # up (degraded) so the web interface stays reachable for diagnosis.
    WAIT_TIMEOUT=60
    waited=0
    while ! ip addr show "$NETWORK_INTERFACE" 2>/dev/null | grep -q "inet "; do
        if [ "$waited" -ge "$WAIT_TIMEOUT" ]; then
            echo "⚠️  Robot Setup Warning: interface '$NETWORK_INTERFACE' has no IPv4 address after ${WAIT_TIMEOUT}s; continuing anyway."
            break
        fi
        [ "$waited" -eq 0 ] && echo "Waiting for interface '$NETWORK_INTERFACE' to be up with an IP..."
        sleep 1
        waited=$((waited + 1))
    done
    if [ "$waited" -lt "$WAIT_TIMEOUT" ]; then
        echo "Interface '$NETWORK_INTERFACE' is up with an IP."
    fi
fi

ROBOT_MODEL=$(grep "^\s*robot_model:" "$CONFIG_FILE" | sed -e 's/#.*//' -e 's/.*://' -e 's/"//g' -e "s/'//g" -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//')

if [ -z "$ROBOT_MODEL" ]; then
    echo "⚠️  Robot Setup Warning: 'robot_model' key not found or is empty in $CONFIG_FILE"
    return 1
fi

SETUP_SCRIPT_PATH="$SCRIPT_DIR/src/${ROBOT_MODEL}_pkg/${ROBOT_MODEL}_setup.bash"

if [ -f "$SETUP_SCRIPT_PATH" ]; then
    source "$SETUP_SCRIPT_PATH"
else
    echo "⚠️  Robot Setup Warning: Setup script for model '$ROBOT_MODEL' not found at: $SETUP_SCRIPT_PATH"
    return 1
fi