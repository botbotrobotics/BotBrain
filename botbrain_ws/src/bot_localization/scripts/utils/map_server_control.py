# SPDX-License-Identifier: AGPL-3.0-only
# ---------------------------------------------------------------------------
# map_server_control.py
# ---------------------------------------------------------------------------
#
# Drives a nav2 map_server lifecycle node from another node, so the static
# /map (OccupancyGrid) can be brought up, switched, and torn down on demand.
#
# rtab_manager owns the map_server lifecycle: map_server publishes /map during
# localization; while mapping it is deactivated and rtabmap (relayed) owns /map.
# This keeps all the map_server lifecycle/service plumbing out of rtab_manager.py.
#
# Public API (MapServerController):
#   wait_until_available  — wait for the map_server lifecycle services.
#   get_state             — current lifecycle state id (lifecycle_msgs/State).
#   change_state          — request a lifecycle transition.
#   set_yaml              — set map_server's yaml_filename parameter.
#   load_map              — switch the served map at runtime (nav2_msgs/LoadMap).
#   activate_with_map     — ensure map_server is ACTIVE serving the given .yaml.
#   deactivate            — stop map_server publishing /map (ACTIVE -> INACTIVE).
#   destroy               — drop the service clients.
#
# Calls are synchronous but do NOT block the executor (busy-wait on the future),
# matching rtab_manager's existing service-call style. Intended to be used from a
# ReentrantCallbackGroup under a MultiThreadedExecutor.
#
# IMPORTANT: deactivate() only goes ACTIVE -> INACTIVE, never CLEANUP. CLEANUP
# would discard yaml_filename and force the slow set_yaml+configure+activate path
# on every return to localization. (map_server is deliberately absent from
# config/navigation.json, so bot_state_machine does not treat it as a fault.)
# ---------------------------------------------------------------------------

import os
import time

from lifecycle_msgs.msg import Transition, State as LifecycleState
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import LoadMap
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType


class MapServerController:
    """Lifecycle + map-loading control for a nav2 map_server, driven from `node`."""

    def __init__(self, node, name='map_server', service_timeout_sec=10.0, callback_group=None):
        self._node = node
        self._log = node.get_logger()
        self._name = name
        self._timeout = float(service_timeout_sec)
        self.available = False

        self._cli_change_state = node.create_client(
            ChangeState, f'{name}/change_state', callback_group=callback_group)
        self._cli_get_state = node.create_client(
            GetState, f'{name}/get_state', callback_group=callback_group)
        self._cli_load_map = node.create_client(
            LoadMap, f'{name}/load_map', callback_group=callback_group)
        self._cli_set_params = node.create_client(
            SetParameters, f'{name}/set_parameters', callback_group=callback_group)

    # -- availability -------------------------------------------------------

    def wait_until_available(self, timeout_sec=15.0):
        """Wait for the change_state service (always advertised, even while
        UNCONFIGURED). Sets and returns self.available."""
        self.available = self._cli_change_state.wait_for_service(timeout_sec=timeout_sec)
        return self.available

    def destroy(self):
        for cli in (self._cli_change_state, self._cli_get_state,
                    self._cli_load_map, self._cli_set_params):
            if cli is not None:
                self._node.destroy_client(cli)

    # -- low-level service calls -------------------------------------------

    def _call(self, client, request, timeout_sec=None):
        """call_async + busy-wait on the future; returns the result or None."""
        timeout_sec = self._timeout if timeout_sec is None else timeout_sec
        if client is None:
            return None
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=2.0):
            self._log.warn(f"[map_server] service not available: {getattr(client, 'srv_name', '?')}")
            return None
        future = client.call_async(request)
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout_sec:
            time.sleep(0.01)
        if not future.done():
            self._log.error(f"[map_server] timeout calling {getattr(client, 'srv_name', '?')}")
            return None
        try:
            return future.result()
        except Exception as e:
            self._log.error(f"[map_server] call failed: {e}")
            return None

    def get_state(self):
        res = self._call(self._cli_get_state, GetState.Request(), timeout_sec=5.0)
        if res is None:
            self._log.error(f"[map_server] get_state: NO RESPONSE from {self._name}/get_state.")
            return None
        return res.current_state.id

    def change_state(self, transition_id: int) -> bool:
        req = ChangeState.Request()
        req.transition.id = transition_id
        res = self._call(self._cli_change_state, req, timeout_sec=10.0)
        ok = bool(res is not None and res.success)
        self._log.info(f"[map_server] change_state(id={transition_id}) -> success={ok}")
        return ok

    def set_yaml(self, yaml_path: str) -> bool:
        req = SetParameters.Request()
        p = Parameter()
        p.name = 'yaml_filename'
        p.value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=yaml_path)
        req.parameters = [p]
        res = self._call(self._cli_set_params, req, timeout_sec=5.0)
        return bool(res is not None and len(res.results) > 0 and all(r.successful for r in res.results))

    def load_map(self, yaml_path: str) -> bool:
        req = LoadMap.Request()
        req.map_url = yaml_path
        self._log.info(f"[map_server] -> calling {self._name}/load_map(map_url='{yaml_path}')")
        res = self._call(self._cli_load_map, req, timeout_sec=10.0)
        if res is None:
            self._log.error("[map_server] load_map: NO RESPONSE (service timeout/unavailable).")
            return False
        ok = (res.result == LoadMap.Response.RESULT_SUCCESS)
        self._log.info(f"[map_server] load_map('{yaml_path}') -> result={res.result} (success={ok})")
        return ok

    # -- high-level orchestration ------------------------------------------

    def _load_and_record(self, yaml_path: str) -> bool:
        """load_map + keep yaml_filename pointing at what is actually served.

        nav2's load_map switches the served map but leaves the yaml_filename
        parameter untouched, and that parameter is how the map editor learns which
        files to overwrite — a stale value makes every edit land on the wrong map.
        Recorded only after a successful load, so the parameter never advertises a
        map that failed to load."""
        if not self.load_map(yaml_path):
            return False
        if not self.set_yaml(yaml_path):
            self._log.warn(f"[map_server] served {yaml_path} but could not record yaml_filename.")
        return True

    def activate_with_map(self, yaml_path: str) -> bool:
        """Ensure map_server is ACTIVE and serving yaml_path on /map.
        Safe to call repeatedly. Returns True on success."""
        if not self.available:
            self._log.warn("[map_server] unavailable; cannot publish static /map.")
            return False
        if not os.path.exists(yaml_path):
            self._log.warn(
                f"[map_server] map yaml not found at {yaml_path}; "
                f"/map stays empty until a map is saved (generate_local_map / save_database).")
            return False

        state = self.get_state()
        self._log.info(f"[map_server] activate_with_map: current state={state}, target yaml='{yaml_path}'")
        if state == LifecycleState.PRIMARY_STATE_ACTIVE:
            self._log.info("[map_server] branch=ACTIVE -> load_map() to switch the served map.")
            return self._load_and_record(yaml_path)
        if state == LifecycleState.PRIMARY_STATE_INACTIVE:
            self._log.info("[map_server] branch=INACTIVE -> activate then load_map().")
            if not self.change_state(Transition.TRANSITION_ACTIVATE):
                return False
            return self._load_and_record(yaml_path)
        if state == LifecycleState.PRIMARY_STATE_UNCONFIGURED:
            self._log.info("[map_server] branch=UNCONFIGURED -> set_yaml + configure + activate.")
            if not self.set_yaml(yaml_path):
                self._log.error("[map_server] failed to set yaml_filename.")
                return False
            if not self.change_state(Transition.TRANSITION_CONFIGURE):
                self._log.error("[map_server] configure failed (bad/missing yaml?).")
                return False
            ok = self.change_state(Transition.TRANSITION_ACTIVATE)
            if ok:
                self._log.info(f"[map_server] active; serving static /map from {yaml_path}")
            return ok
        self._log.warn(f"[map_server] unexpected lifecycle state {state}; not activating.")
        return False

    def deactivate(self) -> None:
        """Stop map_server publishing /map (ACTIVE -> INACTIVE). Never CLEANUP:
        that would discard yaml_filename and force a full reconfigure on the way
        back to localization."""
        if not self.available:
            return
        if self.get_state() == LifecycleState.PRIMARY_STATE_ACTIVE:
            if self.change_state(Transition.TRANSITION_DEACTIVATE):
                self._log.info("[map_server] deactivated (mapping mode; rtabmap owns /map).")
