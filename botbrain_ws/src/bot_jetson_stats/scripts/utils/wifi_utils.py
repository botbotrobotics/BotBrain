#!/usr/bin/env python3
"""
nmcli helpers used by the wifi_services lifecycle node.

Pure module functions — no ROS dependency. Pass `logger=None` to disable
debug logging or a `rclpy` logger to receive it.

Convention: names prefixed with `_` are module-private and not part of the
public API.
"""

import os
import re
import shlex
import subprocess
import time
from typing import Optional


# ============================================================
# Subprocess primitives
# ============================================================

ENV_BASE = {
    "LC_ALL": "C",
    "LANG": "C",
    "TERM": "dumb",
    "NM_CLI_NO_COLOR": "1",
}


def run(cmd: str, timeout: float = 15.0) -> str:
    """Run a shell command and return stdout (merged with stderr)."""
    args = shlex.split(cmd)
    env = {**os.environ, **ENV_BASE}
    try:
        return subprocess.check_output(
            args, text=True, stderr=subprocess.STDOUT, env=env, timeout=timeout
        )
    except subprocess.CalledProcessError as e:
        return e.output or ""
    except Exception:
        return ""


# Opt-in flag: when enabled, nmcli commands are prefixed with `sudo -n`
# (non-interactive). Off by default so behavior is unchanged unless the node
# is launched with use_sudo=True and passwordless sudo is configured.
_USE_SUDO = False


def set_use_sudo(enabled: bool) -> None:
    """Enable/disable prefixing nmcli commands with 'sudo -n'."""
    global _USE_SUDO
    _USE_SUDO = bool(enabled)


def nmcli(cmd: str, timeout: float = 15.0) -> str:
    """Run an nmcli command (via 'sudo -n' when sudo is enabled)."""
    if _USE_SUDO:
        cmd = "sudo -n " + cmd
    return run(cmd, timeout=timeout)


# ============================================================
# NetworkManager status
# ============================================================

def network_manager_running() -> bool:
    """Return True if NetworkManager is currently running."""
    return nmcli("nmcli -t -f RUNNING general").strip() == "running"


# ============================================================
# Request resolvers (interface / timeout)
# ============================================================

def _pick_wifi_interface() -> str:
    """Return the first interface of TYPE=wifi from nmcli, or '' if none."""
    for line in run("nmcli -t -f DEVICE,TYPE dev").splitlines():
        parts = line.split(":")
        if len(parts) >= 2 and parts[1] == "wifi":
            return parts[0]
    return ""


def resolve_wifi_interface(req_interface: Optional[str], param_interface: str) -> str:
    """Resolve interface: request -> parameter -> auto-detect."""
    if isinstance(req_interface, str) and req_interface.strip():
        return req_interface.strip()
    if isinstance(param_interface, str) and param_interface.strip():
        return param_interface.strip()
    return _pick_wifi_interface()


def resolve_timeout(req_timeout: float, default_timeout: float):
    """Resolve timeout: request_timeout -> default_timeout."""
    return (req_timeout if (req_timeout and req_timeout > 0) else default_timeout)


# ============================================================
# Interface state queries
# ============================================================

def current_ip(interface: str) -> str:
    """Current IP (without netmask) assigned to the interface, or '' if none."""
    ip = run(f"nmcli -g IP4.ADDRESS dev show {shlex.quote(interface)}").strip()
    if not ip:
        out = run(f"ip -4 -o addr show dev {shlex.quote(interface)}").strip()
        if out:
            parts = out.split()
            ip = next((p for p in parts if "/" in p and p.count('.') == 3), "")
    return ip.split("/")[0] if "/" in ip else ip


def active_wifi_ssid() -> str:
    """Return the SSID of the currently active Wi-Fi connection, or '' if none."""
    line = nmcli("nmcli -t -f active,ssid dev wifi").strip()
    for l in line.splitlines():
        if l.startswith("yes:"):
            return l.split(":", 1)[1]
    return ""


def _device_state(interface: str) -> str:
    """
    Return a stable state string for interface: 'connected', 'disconnected', 'connecting', etc.
    Tries 'dev status' first (2 fields), then falls back to 'device show' numeric state.
    """
    line = run("nmcli -t -f DEVICE,STATE dev status").strip()
    for l in line.splitlines():
        if l.startswith(f"{interface}:"):
            parts = l.split(":")
            if len(parts) >= 2:
                return parts[1].strip()

    line = run(f"nmcli -t -f GENERAL.STATE device show {shlex.quote(interface)}").strip()
    if line:
        after_colon = line.split(":", 1)[-1].strip()
        if "(" in after_colon and ")" in after_colon:
            human = after_colon.split("(", 1)[1].split(")", 1)[0].strip()
            if human:
                return human
        code = after_colon.split()[0]
        return "connected" if code == "100" else "disconnected" if code == "20" else "unknown"
    return ""


# ============================================================
# Wi-Fi scan / list
# ============================================================

def wifi_rescan(interface: str, logger=None) -> None:
    """Trigger an nmcli wifi rescan, optionally bound to an interface."""
    cmd = "nmcli dev wifi rescan"
    if interface:
        cmd += f" ifname {shlex.quote(interface)}"
    if logger:
        logger.debug(f"wifi rescan on '{interface or 'auto'}'")
    nmcli(cmd)


def _wifi_list_primary(interface: str, logger=None) -> str:
    """Modern nmcli form: 'nmcli dev wifi list [ifname X]'."""
    cmd = f"nmcli dev wifi list ifname {shlex.quote(interface)}" if interface else "nmcli dev wifi list"
    if logger:
        logger.debug(f"wifi list (primary) on '{interface or 'auto'}'")
    return nmcli(cmd)


def _wifi_list_fallback(interface: str, logger=None) -> str:
    """Legacy nmcli form (without 'list') for older builds."""
    cmd = f"nmcli dev wifi ifname {shlex.quote(interface)}" if interface else "nmcli dev wifi"
    if logger:
        logger.debug(f"wifi list (fallback) on '{interface or 'auto'}'")
    return nmcli(cmd)


def wifi_list(interface: str, logger=None) -> str:
    """List wifi networks; tries primary form, falls back to legacy on failure."""
    out = _wifi_list_primary(interface, logger=logger)
    if out and not out.startswith("Error:"):
        return out
    if logger:
        logger.debug("wifi list primary form failed, trying legacy fallback")
    alt = _wifi_list_fallback(interface, logger=logger)
    return alt if alt and not alt.startswith("Error:") else out


def list_ssids(interface: str = "", logger=None) -> list[str]:
    """Return the SSIDs currently visible in a terse wifi scan (one per line)."""
    cmd = "nmcli -t -f SSID dev wifi list"
    if interface:
        cmd += f" ifname {shlex.quote(interface)}"
    if logger:
        logger.debug(f"scanning SSIDs on '{interface or 'auto'}'")
    return [l.strip() for l in nmcli(cmd).splitlines() if l.strip()]


# ============================================================
# Wi-Fi radio
# ============================================================

def wifi_radio_state() -> str:
    """Return 'enabled' or 'disabled' (current Wi-Fi radio state)."""
    return nmcli("nmcli radio wifi").strip().lower()


def set_wifi_radio(enable: bool, logger=None) -> tuple[bool, str]:
    """Turn the Wi-Fi radio on/off and return (ok, current_state)."""
    cmd = "nmcli radio wifi on" if enable else "nmcli radio wifi off"
    if logger:
        logger.debug(f"radio: {'on' if enable else 'off'} -> {cmd}")
    nmcli(cmd)

    state = wifi_radio_state()
    return (state == "enabled") == enable, state


# ============================================================
# Saved connections
# ============================================================

def _list_saved_connections() -> str:
    """Return raw nmcli output of all saved connections (NAME:TYPE per line)."""
    return nmcli("nmcli -t -f NAME,TYPE connection show").strip()


def saved_wifi_names() -> list[str]:
    """Return the list of Wi-Fi profile names saved in NetworkManager."""
    names = []
    for l in _list_saved_connections().splitlines():
        parts = l.split(":")
        if len(parts) >= 2 and parts[1].strip().lower() in ("802-11-wireless", "wifi"):
            names.append(parts[0].strip())
    return names


def is_saved_wifi(ssid: str) -> bool:
    """Return True if a saved Wi-Fi profile exists with this SSID."""
    if not ssid:
        return False
    return ssid in saved_wifi_names()


# ============================================================
# Auth-type predicates
# ============================================================

def is_open_auth(auth: str) -> bool:
    """Return True if the auth type indicates an open network (no password)."""
    return auth in ("", "open")


def is_psk_auth(auth: str) -> bool:
    """Return True if the auth type is PSK (WPA/WPA2 Personal)."""
    return auth in ("psk", "wpa-psk", "wpa2-psk")


def is_enterprise_auth(auth: str) -> bool:
    """Return True if the auth type is WPA2-Enterprise/EAP."""
    return auth in ("wpa2-enterprise", "enterprise", "eap")


def should_use_saved_profile(auth: str, psk: str, ssid: str) -> bool:
    """Return True if a saved NetworkManager profile should be reused
    (auth missing or 'psk', no PSK provided, and the SSID is already saved)."""
    auth_compatible_with_saved = (not auth) or (auth == 'psk')
    psk_not_provided = not psk
    return auth_compatible_with_saved and psk_not_provided and is_saved_wifi(ssid)


# ============================================================
# Connection actions
# ============================================================

def _sanitize_cmd(cmd: str) -> str:
    """Mask credential tokens before logging (psk/identity/password)."""
    cmd = re.sub(r"(password\s+)\S+", r"\1***", cmd)
    cmd = re.sub(r"(802-1x\.password\s+)\S+", r"\1***", cmd)
    cmd = re.sub(r"(802-1x\.identity\s+)\S+", r"\1<identity>", cmd)
    return cmd


def connect_saved_profile(ssid: str, interface: str, logger=None) -> str:
    """Bring up a previously saved NetworkManager profile by SSID/name."""
    cmd = f"nmcli connection up {shlex.quote(ssid)}"
    if interface:
        cmd += f" ifname {shlex.quote(interface)}"
    if logger:
        logger.debug(f"connect: saved-profile up -> {cmd}")
    return nmcli(cmd, 30)


def connect_open(ssid: str, interface: str, bssid: str, logger=None) -> str:
    """Connect to an open (no-auth) Wi-Fi network."""
    cmd = f"nmcli dev wifi connect {shlex.quote(ssid)} ifname {shlex.quote(interface)}"
    if bssid:
        cmd += f" bssid {shlex.quote(bssid)}"
    if logger:
        logger.debug(f"connect: open -> {cmd}")
    return nmcli(cmd, 25)


def connect_psk(ssid: str, interface: str, bssid: str, psk: str, logger=None) -> str:
    """Connect to a WPA/WPA2-PSK Wi-Fi network."""
    cmd = (
        f"nmcli dev wifi connect {shlex.quote(ssid)} ifname {shlex.quote(interface)} "
        f"password {shlex.quote(psk)}"
    )
    if bssid:
        cmd += f" bssid {shlex.quote(bssid)}"
    if logger:
        logger.debug(f"connect: psk -> {_sanitize_cmd(cmd)}")
    return nmcli(cmd, 30)


def connect_enterprise(
    ssid: str, interface: str, bssid: str,
    identity: str, password: str, ca_cert_path: str,
    logger=None,
) -> str:
    """Create a transient profile for EAP-PEAP/MSCHAPv2 and bring it up.
    Returns the profile name so the caller can clean it up afterwards."""
    con_name = f"ros2-wifi-{int(time.time())}"
    if logger:
        logger.debug(f"connect: enterprise -> creating transient profile '{con_name}'")

    nmcli(
        f"nmcli connection add type wifi ifname {shlex.quote(interface)} "
        f"con-name {shlex.quote(con_name)} ssid {shlex.quote(ssid)}"
    )
    modify_cmd = (
        f"nmcli connection modify {shlex.quote(con_name)} "
        f"wifi-sec.key-mgmt wpa-eap 802-1x.eap peap "
        f"802-1x.identity {shlex.quote(identity)} "
        f"802-1x.password {shlex.quote(password)} "
        f"802-1x.phase2-auth mschapv2"
    )
    if logger:
        logger.debug(f"connect: enterprise modify -> {_sanitize_cmd(modify_cmd)}")
    nmcli(modify_cmd)

    if bssid:
        if logger:
            logger.debug(f"connect: enterprise pinning bssid={bssid}")
        nmcli(f"nmcli connection modify {shlex.quote(con_name)} wifi.bssid {shlex.quote(bssid)}")
    if ca_cert_path:
        if logger:
            logger.debug(f"connect: enterprise CA cert -> {ca_cert_path}")
        nmcli(
            f"nmcli connection modify {shlex.quote(con_name)} "
            f"802-1x.ca-cert {shlex.quote(ca_cert_path)}"
        )
    if logger:
        logger.debug(f"connect: enterprise bringing up '{con_name}'")
    nmcli(
        f"nmcli connection up {shlex.quote(con_name)} ifname {shlex.quote(interface)}",
        40,
    )
    return con_name


def cleanup_transient_profile(con_name: Optional[str], logger=None) -> None:
    """Delete a transient nmcli profile (created by connect_enterprise)."""
    if not con_name:
        return
    if logger:
        logger.debug(f"connect: deleting transient profile '{con_name}'")
    nmcli(f"nmcli connection delete {shlex.quote(con_name)}")


def wait_for_connection(interface: str, deadline: float, expected_ssid: str = "", logger=None) -> tuple[bool, str]:
    """Poll until interface is connected to the expected SSID with an IP.

    When `expected_ssid` is given, success additionally requires that the
    active Wi-Fi SSID on the interface matches it. Without this guard the
    interface may already be connected to a *different* (e.g. previously
    working) network, which would otherwise be reported as a successful
    connection to the requested SSID — including when the supplied password
    was wrong and the target network never actually came up.
    """
    last_state = None
    while time.time() < deadline:
        state = _device_state(interface)
        ip = current_ip(interface)
        if logger and state != last_state:
            logger.debug(f"connect: state='{state}' ip='{ip or '-'}'")
            last_state = state
        if state.startswith("connected") and ip:
            active = active_wifi_ssid() if expected_ssid else ""
            if not expected_ssid or active == expected_ssid:
                return True, ip
            if logger:
                logger.debug(f"connect: interface up on '{active or '-'}' != expected '{expected_ssid}', still waiting")
        time.sleep(0.5)
    return False, ""


def delete_connection(ssid: str, logger=None) -> tuple[bool, str]:
    """Delete a saved NetworkManager connection. Returns (ok, raw_output)."""
    out = nmcli(f"nmcli connection delete {shlex.quote(ssid)}")
    if logger:
        logger.debug(f"connection delete '{ssid}' -> {out.strip() or '<empty>'}")
    return "deleted" in out.lower(), out


# ============================================================
# Watchdog / maintenance
# ============================================================

def verify_robot_connection_up(robot_interface: str, robot_conn: str, logger=None) -> None:
    """Bring the robot Ethernet connection up if its interface is not connected."""
    state_line = nmcli("nmcli device status")
    if robot_interface in state_line and " connected " not in state_line.split(robot_interface, 1)[-1][:100]:
        if robot_conn:
            if logger:
                logger.info(f"Watchdog: Bringing up robot Ethernet {robot_interface} via '{robot_conn}'")
            nmcli(f"nmcli connection up {shlex.quote(robot_conn)}")


# ============================================================
# Network status snapshots
# ============================================================

def default_status() -> dict:
    """Return a baseline network-status dict (mode='none', everything empty)."""
    return {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "mode": "none",
        "interface": "",
        "ssid": "",
        "ip": "",
    }


def wifi_status(param_interface: str = "") -> Optional[dict]:
    """Snapshot of the active Wi-Fi connection, or None if no Wi-Fi is active.

    `param_interface` is the configured Wi-Fi interface name, used as fallback
    when auto-detection is needed.
    """
    ssid = active_wifi_ssid()
    if not ssid:
        return None
    interface = resolve_wifi_interface(None, param_interface)
    return {"mode": "wifi", "interface": interface, "ssid": ssid, "ip": current_ip(interface) if interface else ""}
