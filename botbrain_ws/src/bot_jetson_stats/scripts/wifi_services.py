#!/usr/bin/env python3
# file: wifi_services.py
#
# ROS 2 node exposing:
#  SERVICES:
#    1) /available_networks  -> returns the literal output of `nmcli dev wifi`
#    2) /connect_wifi        -> attempts a Wi-Fi connection (open/PSK/Enterprise)
#    - /wifi_radio            (std_srvs/SetBool)  : True=on, False=off
#    - /saved_networks        (std_srvs/Trigger)  : newline-separated saved Wi-Fi profiles
#    - /update_network_status (std_srvs/Trigger)  : returns current Wi-Fi status as JSON
#
# Optional watchdog (disabled by default) that mimics your bash script logic.
#
# Requires `network-manager` inside the container and access to the host
# system D-Bus (mount /run/dbus/system_bus_socket or /run, use host network).

import json
import os
import shlex
import subprocess
import sys
import time
from typing import Optional

import rclpy
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.timer import Timer

from bot_custom_interfaces.srv import GetAvailableNetworks, ConnectWifi, ForgetNetwork
from std_srvs.srv import SetBool, Trigger

# Make sibling 'utils' package importable when this script is installed
# under lib/<pkg>/ (where 'utils/' is installed alongside it by CMake).
# sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from BotBrain.botbrain_ws.src.bot_jetson_stats.scripts.utils.wifi_utils import (
    set_use_sudo,
    resolve_wifi_interface,
    wifi_rescan,
    wifi_list,
    list_ssids,
    set_wifi_radio,
    wifi_radio_state,
    should_use_saved_profile,
    is_open_auth,
    is_psk_auth,
    is_enterprise_auth,
    is_saved_wifi,
    connect_saved_profile,
    connect_open,
    connect_psk,
    connect_enterprise,
    cleanup_transient_profile,
    wait_for_connection,
    network_manager_running,
    resolve_timeout,
    saved_wifi_names,
    delete_connection,
    default_status,
    wifi_status,
    active_wifi_ssid,
    verify_robot_connection_up,
)


class WifiServicesLifecycle(LifecycleNode):
    """
    Lifecycle node that hosts services (created on ACTIVATE, destroyed on DEACTIVATE):
      - /available_networks : GetAvailableNetworks
      - /connect_wifi       : ConnectWifi
      - /wifi_radio         : std_srvs/SetBool
      - /saved_networks     : std_srvs/Trigger
      - /update_network_status : std_srvs/Trigger (returns current status as JSON)
    Optional watchdog (disabled by default) to mimic the bash failover script.
    """

    def __init__(self):
        super().__init__("wifi_services")

        self.ros_logger = None
        
        self._srv_available = None
        self._srv_connect = None
        self._srv_radio = None
        self._srv_saved = None
        self._srv_forget = None
        self._srv_update_status = None
        self._watchdog_timer: Optional[Timer] = None

        self.wifi_interface = self.declare_parameter("wifi_interface", "").get_parameter_value().string_value
        self.robot_interface = self.declare_parameter("robot_interface", "").get_parameter_value().string_value
        self.force_rescan = self.declare_parameter("force_rescan", False).get_parameter_value().bool_value
        self.check_interval = self.declare_parameter("check_interval", 5.0).get_parameter_value().double_value
        self.robot_conn_name = self.declare_parameter("robot_conn_name", "").get_parameter_value().string_value
        self.default_timeout = self.declare_parameter("default_timeout", 30.0).get_parameter_value().double_value
        self.watchdog_enabled = self.declare_parameter("watchdog_enabled", False).get_parameter_value().bool_value

        # Run nmcli via 'sudo -n' when the environment requires it (default off).
        self.use_sudo = self.declare_parameter("use_sudo", False).get_parameter_value().bool_value
        # Watchdog auto-connect target (optional).
        self.wifi_ssid = self.declare_parameter("wifi_ssid", "").get_parameter_value().string_value
        self.wifi_pass = self.declare_parameter("wifi_pass", "").get_parameter_value().string_value

    # ----------------------
    # Lifecycles
    # ----------------------
        
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info("Configured wifi_services lifecycle node.")

        # Apply the sudo preference before any nmcli call is issued.
        set_use_sudo(self.use_sudo)
        if self.use_sudo:
            self.get_logger().info("nmcli commands will run via 'sudo -n'.")

        if not network_manager_running():
            self.get_logger().error("NetworkManager not running or unreachable via D-Bus. nmcli calls will fail.")
            return TransitionCallbackReturn.FAILURE

        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info("Activating: creating services /available_networks and /connect_wifi")
        
        self.ros_logger = self.get_logger()

        self._srv_available = self.create_service(GetAvailableNetworks, "available_networks", self._handle_available)
        self._srv_connect = self.create_service(ConnectWifi, "connect_wifi", self._handle_connect)
        self._srv_radio = self.create_service(SetBool, "wifi_radio", self._handle_wifi_radio)
        self._srv_saved = self.create_service(Trigger, "saved_networks", self._handle_saved_networks)
        self._srv_forget = self.create_service(ForgetNetwork, "forget_network", self._handle_forget_network)
        self._srv_update_status = self.create_service(Trigger, "update_network_status", self._handle_update_status)

        # Optional watchdog (disabled by default)
        if self.watchdog_enabled:
            if self.check_interval <= 0:
                self.check_interval = 5.0
            self._watchdog_timer = self.create_timer(self.check_interval, self._watchdog_tick)
            self.get_logger().info(f"Watchdog enabled, interval={self.check_interval}s")

        return TransitionCallbackReturn.SUCCESS

    def _destroy_active_resources(self) -> None:
        """Cancel watchdog timer and destroy all services."""
        if self._watchdog_timer:
            self._watchdog_timer.cancel()
            self._watchdog_timer = None

        for s in ( self._srv_available, self._srv_connect, self._srv_radio, self._srv_saved, self._srv_forget,
            self._srv_update_status):
            if s:
                self.destroy_service(s)

        self._srv_available = None
        self._srv_connect = None
        self._srv_radio = None
        self._srv_saved = None
        self._srv_forget = None
        self._srv_update_status = None

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info("Deactivating: destroying services & timers")
        self._destroy_active_resources()
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self._destroy_active_resources()
        return TransitionCallbackReturn.SUCCESS

    # ----------------------
    # Services Callbacks
    # ----------------------

    def _handle_available(self, request, response):
        interface = resolve_wifi_interface(request.interface, self.wifi_interface)
        do_rescan = bool(getattr(request, "rescan", False)) or self.force_rescan
        self.ros_logger.info(f"/available_networks called (interface={interface or 'auto'}, rescan={do_rescan})")

        if do_rescan:
            wifi_rescan(interface, logger=self.ros_logger)

        out = wifi_list(interface, logger=self.ros_logger)
        ok = bool(out) and not out.startswith("Error:")

        response.table = (out or "").rstrip("\n")
        response.message = "ok" if ok else (out.strip() if out else "empty or error")

        if ok:
            n = response.table.count("\n") + 1 if response.table else 0
            self.ros_logger.info(f"/available_networks: returned {n} entries")
        else:
            self.ros_logger.warning(f"/available_networks failed: {response.message}")

        return response

    def _handle_connect(self, request: ConnectWifi.Request, response: ConnectWifi.Response):
        ssid = request.ssid
        bssid = (request.bssid or "").strip()
        auth = (request.auth_type or "").strip().lower()
        self.ros_logger.info(
            f"/connect_wifi called (interface= '{request.interface}'ssid='{ssid}', auth='{auth or 'auto'}', "
            f"bssid='{bssid or '-'}', psk_provided={bool(request.psk)})"
        )

        if not network_manager_running():
            self.ros_logger.warning("/connect_wifi: NetworkManager not running")
            response.success = False
            response.message = "NetworkManager not running"
            return response

        interface = resolve_wifi_interface(request.interface, self.wifi_interface)
        if not interface:
            self.ros_logger.warning("/connect_wifi: no Wi-Fi interface found")
            response.success = False
            response.message = "No Wi-Fi interface found"
            return response

        timeout = resolve_timeout(request.timeout_s, self.default_timeout)
        deadline = time.time() + float(timeout)

        con_name_for_cleanup = None
        created_new_profile = False

        try:
            self.ros_logger.debug("/connect_wifi: triggering pre-connect rescan")
            wifi_rescan(interface, logger=self.ros_logger)

            if should_use_saved_profile(auth, request.psk, ssid):
                self.ros_logger.info(f"/connect_wifi: '{ssid}' has a saved profile, bringing it up")
                connect_saved_profile(ssid, interface, logger=self.ros_logger)

            elif is_open_auth(auth):
                self.ros_logger.info(f"/connect_wifi: open connect to '{ssid}' on '{interface}'")
                created_new_profile = True
                connect_open(ssid, interface, bssid, logger=self.ros_logger)

            elif is_psk_auth(auth):
                self.ros_logger.info(f"/connect_wifi: PSK connect to '{ssid}' on '{interface}'")
                created_new_profile = True
                connect_psk(ssid, interface, bssid, request.psk, logger=self.ros_logger)

            elif is_enterprise_auth(auth):
                self.ros_logger.info(f"/connect_wifi: enterprise connect to '{ssid}' on '{interface}'")
                con_name_for_cleanup = connect_enterprise(ssid, interface, bssid, request.identity, request.password, request.ca_cert_path, logger=self.ros_logger)
            else:
                self.ros_logger.warning(f"/connect_wifi: unsupported auth_type '{auth}'")
                response.success = False
                response.message = f"Unsupported auth_type: {auth}"
                return response

            ok, ip = wait_for_connection(interface, deadline, expected_ssid=ssid, logger=self.ros_logger)
            if not ok:
                self.ros_logger.error(f"/connect_wifi: failed to connect to '{ssid}' on '{interface}'")
                # A failed open/PSK attempt leaves a persistent (broken) profile
                # saved by `nmcli dev wifi connect`. Remove it so it is not
                # reused on later attempts (e.g. a wrong password sticking around).
                if created_new_profile:
                    self.ros_logger.info(f"/connect_wifi: removing failed profile '{ssid}'")
                    delete_connection(ssid, logger=self.ros_logger)
                response.success = False
                response.message = "Failed to connect to network"
                return response

            self.ros_logger.info(f"/connect_wifi: connected to '{ssid}' on '{interface}' ip={ip}")
            response.success = True
            response.message = "Connected"
            response.ip_address = ip
            return response

        # Cleanup for enterprise connections
        finally:
            if is_enterprise_auth(auth) and not getattr(request, "save_profile", False):
                cleanup_transient_profile(con_name_for_cleanup, logger=self.ros_logger)

    def _handle_wifi_radio(self, request: SetBool.Request, response: SetBool.Response):
        """
        Turn Wi-Fi radio on/off.
        True  -> nmcli radio wifi on
        False -> nmcli radio wifi off
        """
        self.ros_logger.info(f"/wifi_radio called (radio={request.data})")
        ok, state = set_wifi_radio(request.data, logger=self.ros_logger)
        response.success = ok
        response.message = f"wifi radio: {state} ({'ok' if ok else 'mismatch'})"
        return response

    def _handle_saved_networks(self, request, response):
        """
        List saved Wi-Fi profiles (names). Returns newline-separated list in message.
        """
        self.ros_logger.info(f"/saved_networks called")
        names = saved_wifi_names()
        response.success = True
        response.message = "\n".join(names) if names else "(none)"
        return response

    def _handle_forget_network(self, request: ForgetNetwork.Request, response: ForgetNetwork.Response):
        """
        Remove a saved Wi-Fi profile from NetworkManager.
        Example: nmcli connection delete "BotBot"
        """
        self.ros_logger.info(f"/forget_network called to SSID: {request.ssid}")
        ssid = (request.ssid or "").strip()
        if not ssid:
            self.ros_logger.info(f"SSID is empty")
            response.success = False
            response.message = "SSID não fornecido"
            return response

        ok, out = delete_connection(ssid, logger=self.ros_logger)
        if ok:
            response.success = True
            response.message = f"Rede esquecida: {ssid}"
        else:
            response.success = False
            response.message = f"Falha ao remover {ssid}: {out.strip()}"
        return response

    def _handle_update_status(self, request: Trigger.Request, response: Trigger.Response):
        """
        Return current network status as JSON in response.message:
          {"timestamp": "...", "mode": "wifi"|"none",
           "interface": "...", "ssid": "...", "ip": "..."}
        """
        self.ros_logger.info("/update_network_status called")
        status = default_status()
        active = wifi_status(self.wifi_interface)
        if active:
            status.update(active)

        response.success = status["mode"] != "none"
        response.message = json.dumps(status)
        return response

    # ----------------------
    # Watchdog 
    # ----------------------

    def _watchdog_tick(self):
        """
        Periodic maintenance loop (enabled via watchdog_enabled):
          - Ensure the Wi-Fi radio is on.
          - Ensure the robot Ethernet (robot_interface) is connected.
          - If not on a Wi-Fi, bring up the configured target SSID when in range.
        """
        # Wi-Fi radio on
        if wifi_radio_state() == "disabled":
            self.ros_logger.info("Watchdog: Wi-Fi radio OFF, turning ON...")
            set_wifi_radio(True, logger=self.ros_logger)
            time.sleep(1.0)

        # Ensure robot ethernet up
        robot_interface = self.robot_interface.strip()
        robot_conn = self.robot_conn_name.strip()
        if robot_interface:
            verify_robot_connection_up(robot_interface, robot_conn, self.ros_logger)

        # Already connected to a Wi-Fi -> nothing else to do
        if active_wifi_ssid():
            return

        # Not connected: bring up the configured target Wi-Fi if it is in range
        target_ssid = self.wifi_ssid.strip()
        target_psk = self.wifi_pass
        if not target_ssid:
            return

        interface = resolve_wifi_interface(None, self.wifi_interface)
        if interface and target_ssid in list_ssids(interface, logger=self.ros_logger):
            self.ros_logger.info(f"Watchdog: attempting connect to {target_ssid} on {interface}")
            if is_saved_wifi(target_ssid):
                connect_saved_profile(target_ssid, interface, logger=self.ros_logger)
            elif target_psk:
                connect_psk(target_ssid, interface, "", target_psk, logger=self.ros_logger)


def main():
    rclpy.init()
    node = WifiServicesLifecycle()
    rclpy.spin(node)  # Manage lifecycle externally (configure/activate) or add a manager
    rclpy.shutdown()


if __name__ == "__main__":
    main()