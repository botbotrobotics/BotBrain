#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.exceptions import InvalidHandle
from rclpy.lifecycle import LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn

from std_srvs.srv import Trigger, Empty
from rtabmap_msgs.srv import LoadDatabase
from nav2_msgs.srv import SaveMap
from bot_custom_interfaces.srv import SetLocalization, SetMapping, LoadDB, SaveDatabase, ListDbFiles, DeleteDB, SetDefaultMap, AnalyzeMap

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import yaml

from BotBrain.botbrain_ws.src.bot_localization.scripts.utils.map_analysis import analyze_db, format_report, to_json
from BotBrain.botbrain_ws.src.bot_localization.scripts.utils.map_server_control import MapServerController
from BotBrain.botbrain_ws.src.bot_localization.scripts.utils.map_relay import MapRelay

# Database directory path will be constructed dynamically based on robot_model parameter


class RtabmapManagerLifecycle(LifecycleNode):
    """
    Lifecycle-managed node that wraps RTAB-Map control services.
    Uses a dynamic database directory path based on robot_model parameter: <robot_model>_pkg/maps
    The package location is resolved using ament_index, making it workspace-location-independent.
    All database operations work with filenames only; full paths are constructed internally.

    Services exposed by THIS node (only available when ACTIVE):
      - ~/set_localization      (bot_custom_interfaces/SetLocalization)
      - ~/set_mapping           (bot_custom_interfaces/SetMapping)     # takes filename, constructs full path
      - ~/save_database         (bot_custom_interfaces/SaveDatabase)   # stops mapping, saves maps
      - ~/load_database         (bot_custom_interfaces/LoadDB)         # takes filename, constructs full path
      - ~/list_db_files         (bot_custom_interfaces/ListDbFiles)    # lists .db files in dynamic directory
      - ~/delete_database       (bot_custom_interfaces/DeleteDB)       # deletes .db file by filename
      - ~/get_current_database  (std_srvs/Trigger)                           # returns currently loaded database name
      - ~/get_default_map       (std_srvs/Trigger)                     # returns default_map from robot_config.yaml
      - ~/set_default_map       (bot_custom_interfaces/SetDefaultMap)  # sets default_map in robot_config.yaml
      - ~/generate_local_map    (std_srvs/Trigger)                     # dumps the grid to <stem>.pgm + .yaml
      - ~/update_map_server     (std_srvs/Trigger)                     # reloads the served map from disk

    /map ownership: while mapping, rtabmap's grid is relayed from /rtabmap/map onto
    /map and the nav2 map_server is deactivated. In localization the relay is stopped
    and map_server serves /map from <stem>.pgm/.yaml — which is what makes a map
    edited on disk (or by the frontend map editor) the map the robot actually uses.
    If a map has no .yaml yet, the relay stays up so /map is never left unpublished.

    Parameters:
      - robot_model           (string): Robot model name used to construct database path (required)
      - service_timeout_sec   (double): Timeout (sec) for waiting on downstream services (default: 15.0)
      - map_topic             (string): Topic the static/relayed map is published on (default: /map)
      - rtabmap_map_topic     (string): Topic rtabmap publishes its grid on (default: /rtabmap/map)

    Note: database_path fields in SetMapping and LoadDB services now expect filenames only,
    not full paths. The full path is constructed by joining the filename with the dynamic database directory.
    """

    def __init__(self):
        super().__init__('rtabmap_manager_lifecycle')

        # Parameters
        self.declare_parameter('robot_model', '')
        self.declare_parameter('mapping.database_path', '')
        self.declare_parameter('mapping.clear_on_load', False)
        self.declare_parameter('load.database_path', '')
        self.declare_parameter('load.clear_on_load', False)
        self.declare_parameter('service_timeout_sec', 60.0)
        self.declare_parameter('serial_number', '')
        self.declare_parameter('map_topic', '/map')
        # Topic where rtabmap's OccupancyGrid is published (remapped off /map in the launch).
        self.declare_parameter('rtabmap_map_topic', '/rtabmap/map')

        # RTAB-Map service clients (created in on_configure)
        self.cli_set_loc = None
        self.cli_set_map = None
        self.cli_load_db = None
        self.cli_save_map = None  # nav2 map_saver '/map_saver/save_map'

        # Our service servers (created in on_activate)
        self.srv_set_loc = None
        self.srv_set_map = None
        self.srv_save_db = None
        self.srv_load_db = None
        self.srv_list_db_files = None
        self.srv_delete_db = None
        self.srv_get_current_db = None
        self.srv_get_default_map = None
        self.srv_set_default_map = None
        self.srv_analyze_map = None
        self.srv_generate_local_map = None
        self.srv_update_map_server = None

        self.callback_group = ReentrantCallbackGroup()

        # /map ownership: rtabmap (relayed) while mapping, static map_server otherwise.
        self.mapping_active = False
        self.map_server = None
        self.map_relay = None
        self._boot_timer = None

        # Track the currently loaded database name (filename only)
        self.current_database_name = "dummy.db"

        # Robot identity (Jetson serial -> brain_id). Resolved in on_configure.
        # Consumed later by the sync scripts (not part of the open source version yet).
        self.brain_id = 'unknown'

        self.get_logger().info('Initialized (UNCONFIGURED).')

    # ---------------------------
    # Lifecycle transitions
    # ---------------------------

    def on_configure(self, state: State):
        self.get_logger().info('Configuring: creating RTAB-Map clients and ensuring availability...')

        timeout_sec = float(self.get_parameter('service_timeout_sec').value)


        # Create clients
        self.cli_set_loc = self.create_client(Empty, 'rtabmap/set_mode_localization', callback_group=self.callback_group)
        self.cli_set_map = self.create_client(Empty, 'rtabmap/set_mode_mapping', callback_group=self.callback_group)
        self.cli_load_db = self.create_client(LoadDatabase, 'rtabmap/load_database', callback_group=self.callback_group)
        self.cli_save_map = self.create_client(SaveMap, 'map_saver/save_map', callback_group=self.callback_group)

        if not self.cli_set_loc.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().error("Service 'rtabmap/set_mode_localization' not available.")
            self.on_cleanup(state) 
            return TransitionCallbackReturn.FAILURE
        if not self.cli_set_map.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().error("Service 'rtabmap/set_mode_mapping' not available.")
            self.on_cleanup(state) 
            return TransitionCallbackReturn.FAILURE
        if not self.cli_load_db.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().error("Service 'rtabmap/load_database' not available.")
            self.on_cleanup(state) 
            return TransitionCallbackReturn.FAILURE

        self.get_logger().info("All services are available. Configuration successful.")

        # Resolve brain_id from the serial_number parameter, fallback to 'unknown'
        # if no serial number is set (no serial available for now).
        serial_number = self.get_parameter('serial_number').value or ''
        if serial_number:
            self.brain_id = serial_number
        else:
            self.brain_id = 'unknown'
        self.get_logger().info(f'brain_id resolved: {self.brain_id}')

        # map_server control (lifecycle + map switching), wrapped in a helper. Non-fatal
        # if absent: we just fall back to rtabmap relaying /map in every mode.
        self.map_server = MapServerController(self, name='map_server', callback_group=self.callback_group)
        if self.map_server.wait_until_available(timeout_sec=15.0):
            self.get_logger().info("map_server detected; it will own the static /map during localization.")
        else:
            self.get_logger().warn("map_server lifecycle services not found; static /map disabled (rtabmap relay only).")

        # Relay that republishes rtabmap's grid onto /map while mapping.
        self.map_relay = MapRelay(
            self,
            in_topic=self.get_parameter('rtabmap_map_topic').get_parameter_value().string_value or '/rtabmap/map',
            out_topic=self.get_parameter('map_topic').get_parameter_value().string_value or '/map',
            callback_group=self.callback_group)

        # Resolve the current database from robot_config default_map (best-effort) so the
        # boot-time static map points at the right .yaml.
        try:
            with open(self._get_config_file_path(), 'r') as f:
                _cfg = yaml.safe_load(f) or {}
            _default_map = (_cfg.get('robot_configuration', {}) or {}).get('default_map', '')
            if _default_map:
                # A missing default map makes rtabmap.launch.py fall back to dummy.db — mirror it.
                # dummy.db itself is exempt: rtabmap creates it on the first boot.
                _db_path = self._construct_full_path(_default_map)
                if os.path.isfile(_db_path) or _default_map == 'dummy.db':
                    self.current_database_name = _default_map
                else:
                    self.get_logger().warn(f"default_map '{_default_map}' not found at {_db_path}, using dummy.db")
                    self.current_database_name = 'dummy.db'
        except Exception as e:
            self.get_logger().warn(f"Could not read default_map from robot_config: {e}")

        return TransitionCallbackReturn.SUCCESS


    def on_activate(self, state: State):
        self.get_logger().info('Activating: creating service servers...')

        # Create our public service servers
        self.srv_set_loc = self.create_service(SetLocalization, 'set_localization', self._srv_set_localization, callback_group=self.callback_group)
        self.srv_set_map = self.create_service(SetMapping, 'set_mapping', self._srv_set_mapping, callback_group=self.callback_group)
        self.srv_save_db = self.create_service(SaveDatabase, 'save_database', self._srv_save_database, callback_group=self.callback_group)
        self.srv_load_db = self.create_service(LoadDB, 'load_database', self._srv_load_database, callback_group=self.callback_group)
        self.srv_list_db_files = self.create_service(ListDbFiles, 'list_db_files', self._srv_list_db_files, callback_group=self.callback_group)
        self.srv_delete_db = self.create_service(DeleteDB, 'delete_database', self._srv_delete_database, callback_group=self.callback_group)
        self.srv_get_current_db = self.create_service(Trigger, 'get_current_database', self._srv_get_current_database, callback_group=self.callback_group)
        self.srv_get_default_map = self.create_service(Trigger, 'get_default_map', self._srv_get_default_map, callback_group=self.callback_group)
        self.srv_set_default_map = self.create_service(SetDefaultMap, 'set_default_map', self._srv_set_default_map, callback_group=self.callback_group)
        self.srv_analyze_map = self.create_service(AnalyzeMap, 'analyze_map', self._srv_analyze_map, callback_group=self.callback_group)
        self.srv_generate_local_map = self.create_service(Trigger, 'generate_local_map', self._srv_generate_local_map, callback_group=self.callback_group)
        self.srv_update_map_server = self.create_service(Trigger, 'update_map_server', self._srv_update_map_server, callback_group=self.callback_group)

        self.get_logger().info('Services are UP.')

        # Bring up the /map source shortly after activation, off the lifecycle callback so we
        # don't block the state machine's activate (map_server round-trips can be slow at boot).
        if self._boot_timer is not None:
            self._boot_timer.cancel()
        self._boot_timer = self.create_timer(2.0, self._boot_map_source, callback_group=self.callback_group)

        return TransitionCallbackReturn.SUCCESS

    def _boot_map_source(self):
        """One-shot: establish the correct /map publisher for the current mode after (re)activation."""
        if self._boot_timer is not None:
            self._boot_timer.cancel()
            self._boot_timer = None
        if self.mapping_active:
            self.map_relay.start()
            return
        if self._activate_static_map(self.current_database_name):
            return
        # No saved .pgm/.yaml for this map (or no map_server): fall back to relaying
        # rtabmap's grid so /map is never left without a publisher. This is the OSS
        # behaviour before map_server existed; the map converts itself the first time
        # save_database or generate_local_map runs.
        self.get_logger().warn(
            "[map_server] no static map available; relaying rtabmap onto /map instead. "
            "Call generate_local_map (or save a map) to produce the .pgm/.yaml.")
        self.map_relay.start()

    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating: destroying service servers...')
        # Drop the relay (its publisher is tied to this node); leave map_server active so the
        # static /map persists across teleop/autonomous transitions.
        if self._boot_timer is not None:
            self._boot_timer.cancel()
            self._boot_timer = None
        if self.map_relay is not None:
            self.map_relay.stop()
        if self.srv_set_loc:
            self.destroy_service(self.srv_set_loc)
        if self.srv_set_map:
            self.destroy_service(self.srv_set_map)
        if self.srv_save_db:
            self.destroy_service(self.srv_save_db)
        if self.srv_load_db:
            self.destroy_service(self.srv_load_db)
        if self.srv_list_db_files:
            self.destroy_service(self.srv_list_db_files)
        if self.srv_delete_db:
            self.destroy_service(self.srv_delete_db)
        if self.srv_get_current_db:
            self.destroy_service(self.srv_get_current_db)
        if self.srv_get_default_map:
            self.destroy_service(self.srv_get_default_map)
        if self.srv_set_default_map:
            self.destroy_service(self.srv_set_default_map)
        if self.srv_analyze_map:
            self.destroy_service(self.srv_analyze_map)
        if self.srv_generate_local_map:
            self.destroy_service(self.srv_generate_local_map)
        if self.srv_update_map_server:
            self.destroy_service(self.srv_update_map_server)

        self.get_logger().info('Service servers are DOWN.')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State):
        self.get_logger().info('Cleaning up: destroying clients...')
        if self.cli_set_loc is not None:
            self.destroy_client(self.cli_set_loc)
        if self.cli_set_map is not None:
            self.destroy_client(self.cli_set_map)
        if self.cli_load_db is not None:
            self.destroy_client(self.cli_load_db)
        if self.cli_save_map is not None:
            self.destroy_client(self.cli_save_map)
        if self.map_server is not None:
            self.map_server.destroy()
            self.map_server = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State):
        self.get_logger().info('Shutting down.')
        return self.on_cleanup(state)
    
    def _get_database_directory(self) -> str:
        """Get the database directory path based on robot_model parameter.
        Always uses the source directory for database storage.
        """
        robot_model = self.get_parameter('robot_model').get_parameter_value().string_value
        if not robot_model:
            raise ValueError("robot_model parameter is required but not set")

        package_name = f"{robot_model}_pkg"

        try:
            # Get the package share directory from ament_index (points to install)
            pkg_share = get_package_share_directory(package_name)

            # Navigate to source directory: workspace/install/<package>/share -> workspace/src/<package>
            src_maps_dir = os.path.abspath(os.path.join(pkg_share, '..', '..', '..', '..', 'src', package_name, 'maps'))

            if not os.path.exists(src_maps_dir):
                raise ValueError(f"Source maps directory does not exist: {src_maps_dir}")

            if not os.path.isdir(src_maps_dir):
                raise ValueError(f"Source maps path is not a directory: {src_maps_dir}")

            self.get_logger().info(f"Using source maps directory: {src_maps_dir}")
            return src_maps_dir

        except PackageNotFoundError:
            raise ValueError(f"Package '{package_name}' not found. Make sure it is installed and sourced.")
    
    def _construct_full_path(self, filename: str) -> str:
        """Construct full database path from filename using the dynamic database directory."""
        database_dir = self._get_database_directory()
        return os.path.join(database_dir, filename)
    
    def _validate_database_path(self, db_path: str, allow_create: bool = False) -> tuple[bool, str]:
        """Validate database path exists and has proper extension.
        
        Args:
            db_path: Path to database file
            allow_create: If True, allows non-existing paths (for creating new databases)
        """
        if not db_path:
            return False, "Database path cannot be empty"
        
        if not os.path.exists(db_path):
            if allow_create:
                # Check if the parent directory exists for creating new database
                parent_dir = os.path.dirname(db_path)
                if parent_dir and not os.path.exists(parent_dir):
                    return False, f"Parent directory does not exist: {parent_dir}"
                self.get_logger().info(f"Database will be created at: {db_path}")
                return True, "Database will be created at specified path"
            else:
                return False, f"Database file does not exist: {db_path}"
        
        if not os.path.isfile(db_path):
            return False, f"Database path is not a file: {db_path}"
        
        if not db_path.lower().endswith('.db'):
            self.get_logger().warn(f"Database file does not have .db extension: {db_path}")
        
        return True, "Valid database path"

    def _srv_set_localization(self, request: SetLocalization.Request, response: SetLocalization.Response) -> SetLocalization.Response:
        self.get_logger().info("Request received: entering localization mode...")
        future = self.set_localization_mode()
        
        if future.done():
            try:
                future.result()
                response.success = True
                response.message = "Successfully switched RTAB-Map to localization mode."
                self.get_logger().info(response.message)
                # Hand /map back to the static map_server: stop the relay first so the
                # two never publish the latched topic at the same time. Guarded so a
                # /map problem never reports the (already done) mode switch as failed.
                try:
                    self.mapping_active = False
                    self.map_relay.stop()
                    if not self._activate_static_map(self.current_database_name):
                        self.get_logger().warn(
                            "[set_localization] no static map; keeping the rtabmap relay on /map.")
                        self.map_relay.start()
                except Exception as e:
                    self.get_logger().error(f"[set_localization] /map handover failed: {e}")
            except Exception as e:
                response.success = False
                response.message = f"Failed to call rtabmap service: {e}"
                self.get_logger().error(response.message)
        else:
            response.success = False
            response.message = "Call to 'rtabmap/set_mode_localization' timed out."
            self.get_logger().error(response.message)
            
        return response
    
    def _srv_set_mapping(self, request: SetMapping.Request, response: SetMapping.Response) -> SetMapping.Response:
        self.get_logger().info("Request received for 'set_mapping' service.")
        if request.database_path:
            # Continuing the SAME db without clearing: skip load_database. Reloading
            # re-initializes rtabmap, which resets the map->odom correction, so the
            # robot would jump to its raw odom pose and the new mapping session would
            # start unanchored until a loop closure. Just toggling to mapping mode
            # keeps the current localization and continues the map from the same pose.
            if request.database_path == self.current_database_name and not request.clear_db:
                self.get_logger().info(
                    f"Database '{request.database_path}' is already loaded and clear_db is false; "
                    f"skipping reload to preserve the current localization.")
            else:
                # Construct full path from filename
                full_path = self._construct_full_path(request.database_path)

                # Validate database path first (allow creation for mapping)
                is_valid, validation_msg = self._validate_database_path(full_path, allow_create=True)
                if not is_valid:
                    response.success = False
                    response.message = f"Invalid database filename '{request.database_path}': {validation_msg}"
                    self.get_logger().error(response.message)
                    return response

                self.get_logger().info(f"Loading database from: {full_path} (filename: {request.database_path})")
                load_future = self.load_database(full_path, request.clear_db)

                if load_future.done():
                    try:
                        load_future.result()  # Check for exceptions
                        self.get_logger().info("Database loaded successfully.")
                        # Update the current database name tracker
                        self.current_database_name = request.database_path
                    except Exception as e:
                        response.success = False
                        response.message = f"Failed to load database: {e}"
                        self.get_logger().error(response.message)
                        return response
                else:
                    response.success = False
                    response.message = "Call to 'rtabmap/load_database' timed out."
                    self.get_logger().error(response.message)
                    return response

        self.get_logger().info("Switching to mapping mode...")
        map_future = self.set_mapping_mode()

        if map_future.done():
            try:
                map_future.result()  # Check for exceptions
                response.success = True
                response.message = "Successfully set mapping mode."
                if request.database_path:
                    response.message = f"Successfully loaded database '{request.database_path}' and set mapping mode."
                self.get_logger().info(response.message)
                # rtabmap owns /map while mapping: deactivate map_server BEFORE starting
                # the relay, so /map never has two latched publishers at once. Guarded so
                # a /map problem never reports the (already done) mode switch as failed.
                try:
                    self.mapping_active = True
                    self._deactivate_static_map()
                    self.map_relay.start()
                except Exception as e:
                    self.get_logger().error(f"[set_mapping] /map handover failed: {e}")
            except Exception as e:
                response.success = False
                response.message = f"Failed to set mapping mode: {e}"
                self.get_logger().error(response.message)
        else:
            response.success = False
            response.message = "Call to 'rtabmap/set_mode_mapping' timed out."
            self.get_logger().error(response.message)
            
        return response

    def _srv_load_database(self, request: LoadDB.Request, response: LoadDB.Response) -> LoadDB.Response:
        """
        Callback for the '~/load_database' service. Calls the downstream rtabmap service
        with the filename provided in the request (constructs full path internally).
        """
        self.get_logger().info("Request received for 'load_database' service.")

        # Construct full path from filename
        full_path = self._construct_full_path(request.database_path)

        # Validate database path (must exist for loading)
        is_valid, validation_msg = self._validate_database_path(full_path, allow_create=False)
        if not is_valid:
            response.success = False
            response.message = f"Invalid database filename '{request.database_path}': {validation_msg}"
            self.get_logger().error(response.message)
            return response

        self.get_logger().info(f"Calling downstream load_database service for file: '{request.database_path}' (full path: {full_path})")
        future = self.load_database(full_path, request.clear_db)

        if future.done():
            try:
                future.result()
                response.success = True
                response.message = f"Successfully loaded database '{request.database_path}'."
                self.get_logger().info(response.message)
                # Update the current database name tracker
                self.current_database_name = request.database_path
                # In localization the static map_server must follow the new database,
                # otherwise /map keeps serving the previous map while rtabmap already
                # localizes in the new one — a silent mismatch against the map->odom TF.
                if not self.mapping_active:
                    try:
                        if not self._activate_static_map(self.current_database_name):
                            self.get_logger().error(
                                f"[map_server] still serving the PREVIOUS map: no .yaml for "
                                f"'{self.current_database_name}'. /map and the map->odom TF disagree "
                                f"until generate_local_map runs.")
                    except Exception as e:
                        self.get_logger().error(f"[load_database] /map handover failed: {e}")
            except Exception as e:
                response.success = False
                response.message = f"Failed to load database: {e}"
                self.get_logger().error(response.message)
        else:
            response.success = False
            response.message = "Call to 'rtabmap/load_database' timed out."
            self.get_logger().error(response.message)

        return response

    def _srv_save_database(self, request: SaveDatabase.Request, response: SaveDatabase.Response) -> SaveDatabase.Response:
        """
        Callback for the 'save_database' service. Switches RTAB-Map to localization mode
        and logs that the map was saved. Future enhancement will upload to cloud.
        """
        self.get_logger().info("Request received for 'save_database' service.")

        # The map being recorded is the one currently loaded, not the (never set)
        # 'mapping.database_path' parameter — the .pgm/.yaml must land beside that .db.
        db_filename = self.current_database_name
        try:
            db_full_path = self._construct_full_path(db_filename)
        except Exception as e:
            self.get_logger().warn(f"Could not determine database path: {e}")
            db_full_path = "unknown"

        # Switch to localization mode (this stops mapping and saves the current session)
        self.get_logger().info("Switching to localization mode to save current mapping session...")
        future = self.set_localization_mode()

        if future.done():
            try:
                future.result()  # Check for exceptions
                response.success = True
                response.message = f"Maps was saved successfully to: {db_full_path}. Switched to localization mode."
                self.get_logger().info(f"✓ Maps was saved successfully to: {db_full_path}")

                # Dump the grid to .pgm/.yaml while the relay is still up, then hand /map
                # back to map_server. The .yaml MUST exist before _activate_static_map,
                # otherwise it bails on the missing file and /map is left without a publisher.
                # Guarded on its own: the database is already saved at this point, so a
                # failure here must not turn a successful save into a failed response.
                try:
                    ok, msg = self._generate_local_map_files(db_filename)
                    if not ok:
                        self.get_logger().warn(f"[save_database] {msg}")

                    self.mapping_active = False
                    self.map_relay.stop()
                    if not self._activate_static_map(db_filename):
                        # Nothing to serve statically — keep rtabmap on /map rather than
                        # leaving navigation without a map.
                        self.get_logger().warn(
                            "[save_database] static map unavailable; keeping the rtabmap relay on /map.")
                        self.map_relay.start()
                except Exception as e:
                    self.get_logger().error(f"[save_database] /map handover failed: {e}")
            except Exception as e:
                response.success = False
                response.message = f"Failed to save maps: {e}"
                self.get_logger().error(response.message)
        else:
            response.success = False
            response.message = "Failed to save maps: timeout switching to localization mode."
            self.get_logger().error(response.message)

        return response

    def _srv_list_db_files(self, request: ListDbFiles.Request, response: ListDbFiles.Response) -> ListDbFiles.Response:
        """
        Callback for the '~/list_db_files' service. Lists all .db files in the dynamic database directory.
        """
        try:
            database_dir = self._get_database_directory()
            self.get_logger().info(f"Request received for 'list_db_files' service, searching in: '{database_dir}'")
            
            # Validate that the database directory exists
            if not os.path.exists(database_dir):
                response.success = False
                response.message = f"Database directory does not exist: {database_dir}"
                self.get_logger().error(response.message)
                return response
            
            if not os.path.isdir(database_dir):
                response.success = False
                response.message = f"Database path is not a directory: {database_dir}"
                self.get_logger().error(response.message)
                return response
            
            # List all .db files in the directory
            db_files = []
            try:
                for filename in os.listdir(database_dir):
                    # dummy.db is rtabmap's boot placeholder, not a user map
                    if filename.lower().endswith('.db') and filename.lower() != 'dummy.db':
                        db_files.append(filename)
                
                db_files.sort()  # Sort alphabetically for consistent output
                
                response.success = True
                response.db_files = db_files
                response.message = f"Found {len(db_files)} .db file(s) in database directory"
                self.get_logger().info(f"Found {len(db_files)} .db file(s): {db_files}")
                
            except PermissionError:
                response.success = False
                response.message = f"Permission denied accessing database directory: {database_dir}"
                self.get_logger().error(response.message)
                
        except Exception as e:
            response.success = False
            response.message = f"Unexpected error: {str(e)}"
            self.get_logger().error(response.message)
            
        return response

    def _srv_delete_database(self, request: DeleteDB.Request, response: DeleteDB.Response) -> DeleteDB.Response:
        """
        Callback for the '~/delete_database' service. Deletes a .db file from the dynamic database directory.
        """
        try:
            database_dir = self._get_database_directory()
            self.get_logger().info(f"Request received for 'delete_database' service, filename: '{request.database_path}'")
            
            # Construct full path from filename
            full_path = self._construct_full_path(request.database_path)
            
            # Validate that the database directory exists
            if not os.path.exists(database_dir):
                response.success = False
                response.message = f"Database directory does not exist: {database_dir}"
                self.get_logger().error(response.message)
                return response
            
            if not os.path.isdir(database_dir):
                response.success = False
                response.message = f"Database path is not a directory: {database_dir}"
                self.get_logger().error(response.message)
                return response
            
            # Validate the database file exists
            if not os.path.exists(full_path):
                response.success = False
                response.message = f"Database file does not exist: {request.database_path}"
                self.get_logger().error(response.message)
                return response
            
            if not os.path.isfile(full_path):
                response.success = False
                response.message = f"Database path is not a file: {request.database_path}"
                self.get_logger().error(response.message)
                return response
            
            # Safety check: ensure the file has .db extension
            if not request.database_path.lower().endswith('.db'):
                response.success = False
                response.message = f"Only .db files can be deleted, got: {request.database_path}"
                self.get_logger().error(response.message)
                return response
            
            # Delete the file
            try:
                os.remove(full_path)
                response.success = True
                response.message = f"Successfully deleted database file: {request.database_path}"
                self.get_logger().info(response.message)
                
            except PermissionError:
                response.success = False
                response.message = f"Permission denied deleting database file: {request.database_path}"
                self.get_logger().error(response.message)
            except OSError as e:
                response.success = False
                response.message = f"OS error deleting database file '{request.database_path}': {str(e)}"
                self.get_logger().error(response.message)
                
        except Exception as e:
            response.success = False
            response.message = f"Unexpected error: {str(e)}"
            self.get_logger().error(response.message)
            
        return response

    def _srv_get_current_database(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """
        Callback for the '~/get_current_database' service. Returns the currently loaded database name.
        """
        self.get_logger().info("Request received for 'get_current_database' service.")

        response.success = True
        response.message = self.current_database_name
        self.get_logger().info(f"Current database: {self.current_database_name}")

        return response

    def _srv_get_default_map(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """
        Callback for the '~/get_default_map' service. Returns the default_map value from robot_config.yaml.
        """
        self.get_logger().info("Request received for 'get_default_map' service.")

        try:
            config_file = self._get_config_file_path()

            with open(config_file, 'r') as f:
                config = yaml.safe_load(f)

            default_map = config.get('robot_configuration', {}).get('default_map', '')

            if not default_map:
                response.success = False
                response.message = "default_map not found in robot_config.yaml"
                self.get_logger().warn(response.message)
            else:
                response.success = True
                response.message = default_map
                self.get_logger().info(f"Default map: {default_map}")

        except FileNotFoundError:
            response.success = False
            response.message = f"Config file not found: {config_file}"
            self.get_logger().error(response.message)
        except Exception as e:
            response.success = False
            response.message = f"Failed to read config file: {str(e)}"
            self.get_logger().error(response.message)

        return response

    def _get_config_file_path(self) -> str:
        """Get the path to robot_config.yaml."""
        pkg_share = get_package_share_directory(f"{self.get_parameter('robot_model').get_parameter_value().string_value}_pkg")
        workspace_dir = os.path.abspath(os.path.join(pkg_share, '..', '..', '..', '..'))
        return os.path.join(workspace_dir, 'robot_config.yaml')

    def _srv_set_default_map(self, request: SetDefaultMap.Request, response: SetDefaultMap.Response) -> SetDefaultMap.Response:
        """
        Callback for the '~/set_default_map' service. Updates the default_map field in robot_config.yaml.
        """
        self.get_logger().info(f"Request received for 'set_default_map' service: '{request.map_name}'")

        map_name = request.map_name

        # Validate the map name
        if not map_name:
            response.success = False
            response.message = "Map name cannot be empty"
            self.get_logger().error(response.message)
            return response

        if not map_name.lower().endswith('.db'):
            response.success = False
            response.message = f"Map name must have .db extension, got: {map_name}"
            self.get_logger().error(response.message)
            return response

        # Check if the database file exists
        full_path = self._construct_full_path(map_name)
        if not os.path.exists(full_path):
            response.success = False
            response.message = f"Database file does not exist: {map_name}"
            self.get_logger().error(response.message)
            return response

        try:
            config_file = self._get_config_file_path()

            # Read the current config
            with open(config_file, 'r') as f:
                config = yaml.safe_load(f)

            # Update the default_map field
            config['robot_configuration']['default_map'] = map_name

            # Write the updated config
            with open(config_file, 'w') as f:
                yaml.dump(config, f, default_flow_style=False, sort_keys=False)

            response.success = True
            response.message = f"Successfully set default map to: {map_name}"
            self.get_logger().info(response.message)

        except FileNotFoundError:
            response.success = False
            response.message = f"Config file not found: {config_file}"
            self.get_logger().error(response.message)
        except PermissionError:
            response.success = False
            response.message = f"Permission denied writing to config file: {config_file}"
            self.get_logger().error(response.message)
        except Exception as e:
            response.success = False
            response.message = f"Failed to update config file: {str(e)}"
            self.get_logger().error(response.message)

        return response

    def _srv_analyze_map(self, request: AnalyzeMap.Request, response: AnalyzeMap.Response) -> AnalyzeMap.Response:
        """
        Callback for the '~/analyze_map' service.

        Reports graph size, link/loop-closure counts, trajectory extent and a
        quality heuristic for an RTAB-Map .db. Read-only — safe to call while the
        .db is loaded. Takes a filename only; the full path is constructed
        internally, mirroring load_database.

        The heavy lifting lives in utils.map_analysis; this callback only resolves
        the path and returns the full analysis as a JSON document in 'data'.
        """
        self.get_logger().info(f"Request received for 'analyze_map' service: '{request.database_path}'")

        full_path = self._construct_full_path(request.database_path)
        is_valid, validation_msg = self._validate_database_path(full_path, allow_create=False)
        if not is_valid:
            response.success = False
            response.message = f"Invalid database filename '{request.database_path}': {validation_msg}"
            self.get_logger().error(response.message)
            return response

        try:
            info = analyze_db(full_path)
        except Exception as e:
            response.success = False
            response.message = f"Failed to analyze '{request.database_path}': {e}"
            self.get_logger().error(response.message)
            return response

        response.success = True
        response.data = to_json(info)
        response.message = f"Analyzed '{request.database_path}' ({info['nodes']} nodes, quality {info['quality_score']}/{info['quality_max']})."

        self.get_logger().info(f"\n{format_report(info)}")
        return response

    def set_localization_mode(self):
        """Calls the downstream rtabmap service to enable localization mode."""
        rtabmap_request = Empty.Request()
        future = self.cli_set_loc.call_async(rtabmap_request)
        timeout_sec = self.get_parameter('service_timeout_sec').get_parameter_value().double_value
        
        # Wait for completion without blocking the executor
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout_sec:
            time.sleep(0.01)  # Small sleep to prevent busy waiting
            
        return future
    
    def set_mapping_mode(self):
        """Calls the downstream rtabmap service to enable mapping mode."""
        rtabmap_request = Empty.Request()
        future = self.cli_set_map.call_async(rtabmap_request)
        timeout_sec = self.get_parameter('service_timeout_sec').get_parameter_value().double_value
        
        # Wait for completion without blocking the executor
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout_sec:
            time.sleep(0.01)  # Small sleep to prevent busy waiting
            
        return future

    def load_database(self, db_path: str, clear: bool):
        """Calls the downstream rtabmap service to load a database."""
        rtabmap_request = LoadDatabase.Request()
        rtabmap_request.database_path = db_path
        rtabmap_request.clear = clear
        future = self.cli_load_db.call_async(rtabmap_request)
        timeout_sec = self.get_parameter('service_timeout_sec').get_parameter_value().double_value

        # Wait for completion without blocking the executor
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout_sec:
            time.sleep(0.01)  # Small sleep to prevent busy waiting

        return future

    def save_map(self, map_url: str, map_topic: str, image_format: str = 'pgm',
                 map_mode: str = 'trinary', free_thresh: float = 0.1,
                 occupied_thresh: float = 0.65):
        """Calls the nav2 map_saver '/map_saver/save_map' service to dump the published OccupancyGrid."""
        # free_thresh MUST stay below the unknown-gray probability so map_server keeps
        # unknown as -1 on reload. nav2 writes unknown as pixel 205 -> prob (255-205)/255
        # = 0.196; with the old 0.25 default, 205 was reread as FREE (unknown lost). 0.1
        # cleanly separates free (254 -> 0.004) from unknown (205 -> 0.196).
        req = SaveMap.Request()
        req.map_topic       = map_topic
        req.map_url         = map_url
        req.image_format    = image_format
        req.map_mode        = map_mode
        req.free_thresh     = free_thresh
        req.occupied_thresh = occupied_thresh

        future = self.cli_save_map.call_async(req)
        timeout_sec = self.get_parameter('service_timeout_sec').get_parameter_value().double_value

        # Wait for completion without blocking the executor
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout_sec:
            time.sleep(0.01)  # Small sleep to prevent busy waiting

        return future

    def _generate_local_map_files(self, db_filename: str) -> tuple[bool, str]:
        """
        Dump rtabmap's OccupancyGrid to <maps_dir>/<stem>.pgm + .yaml via the nav2
        map_saver. Shared by the 'generate_local_map' service and by save_database
        (so a finished map has its .pgm/.yaml ready for map_server to serve).

        Reads rtabmap's own grid topic (/rtabmap/map), NOT /map: during localization
        /map is the static map_server, and saving that back would re-rasterize and
        overwrite the .pgm with a degraded copy — destroying any manual edits.
        rtabmap publishes /rtabmap/map in both modes, so this always captures the
        true grid.
        """
        full_path = self._construct_full_path(db_filename)
        is_valid, validation_msg = self._validate_database_path(full_path, allow_create=False)
        if not is_valid:
            return False, f"Current database '{db_filename}' not found: {validation_msg}"

        map_topic = self.get_parameter('rtabmap_map_topic').get_parameter_value().string_value or '/rtabmap/map'
        map_url   = os.path.splitext(full_path)[0]

        if not self.cli_save_map.wait_for_service(timeout_sec=10.0):
            return False, "map_saver 'save_map' service not available (is map_saver_server active?)."

        self.get_logger().info(f"[generate_local_map] Saving '{map_topic}' -> {map_url}.pgm/.yaml")
        future = self.save_map(map_url, map_topic)

        if not future.done():
            return False, "Call to 'save_map' timed out."

        try:
            result = future.result()
        except Exception as e:
            return False, f"save_map call failed: {e}"

        if result is not None and result.result:
            return True, f"Saved {os.path.basename(map_url)}.pgm + .yaml from '{map_topic}'."
        return False, (
            f"map_saver failed to save '{map_url}'. Check that '{map_topic}' is being "
            f"published and the output directory is writable."
        )

    def _srv_generate_local_map(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.get_logger().info(f"Request received for 'generate_local_map' service (current db: '{self.current_database_name}')")
        response.success, response.message = self._generate_local_map_files(self.current_database_name)
        if response.success:
            self.get_logger().info(response.message)
            # A map that had no .yaml before was being served by the relay; now that the
            # files exist, hand /map over to map_server.
            if not self.mapping_active and self.map_relay is not None and self.map_relay.running:
                if self._activate_static_map(self.current_database_name):
                    self.map_relay.stop()
        else:
            self.get_logger().error(response.message)
        return response

    def _srv_update_map_server(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """
        Reload the CURRENT db's map into the live map_server so it republishes /map
        straight from disk — this is what picks up edits made by the frontend map
        editor, and what a late-joining rosbridge client uses to receive the latched
        /map. No args: uses current_database_name and the <stem>.yaml beside it.
        """
        db = self.current_database_name
        self.get_logger().info(
            f"Request received for 'update_map_server' (current db: '{db}', mapping_active={self.mapping_active})")

        if self.mapping_active:
            response.success = False
            response.message = "Refusing: mapping mode — rtabmap owns /map, map_server is deactivated."
            self.get_logger().warn(response.message)
            return response
        if self.map_server is None or not self.map_server.available:
            response.success = False
            response.message = "map_server unavailable."
            self.get_logger().error(response.message)
            return response

        ok = self._activate_static_map(db)
        response.success = bool(ok)
        if ok:
            response.message = f"map_server updated: reloaded '{db}' .yaml; /map republished from disk."
            self.get_logger().info(response.message)
            # If the relay was covering for a missing .yaml, it is no longer needed.
            if self.map_relay is not None and self.map_relay.running:
                self.map_relay.stop()
        else:
            response.message = f"Failed to update map_server for '{db}' (yaml missing or load_map failed)."
            self.get_logger().error(response.message)
        return response

    # ---------------------------
    # /map source management (map_server in localization, rtabmap relay while mapping)
    # ---------------------------

    def _yaml_for_db(self, db_filename: str) -> str:
        """Map .yaml path that sits beside the DB: maps/<stem>.yaml."""
        full_path = self._construct_full_path(db_filename)
        return os.path.splitext(full_path)[0] + '.yaml'

    def _activate_static_map(self, db_filename: str) -> bool:
        """Have map_server publish the static /map for db_filename's saved .yaml."""
        if self.map_server is None:
            self.get_logger().warn("[map_server] controller is None (on_configure ran?); skipping static map.")
            return False
        yaml_path = self._yaml_for_db(db_filename)
        self.get_logger().info(
            f"[map_server] _activate_static_map(db='{db_filename}') -> yaml='{yaml_path}' "
            f"(exists={os.path.exists(yaml_path)}, available={self.map_server.available})")
        return self.map_server.activate_with_map(yaml_path)

    def _deactivate_static_map(self) -> None:
        """Stop map_server publishing /map (so rtabmap can own it while mapping)."""
        if self.map_server is not None:
            self.map_server.deactivate()


def main(args=None):
    rclpy.init(args=args)
    
    node = RtabmapManagerLifecycle()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        # MapRelay.stop()/start() destroy and recreate a subscription and a publisher
        # from service callbacks while this executor's other threads build their wait
        # set. rclpy (Humble) guards subscriptions and timers against that, but not
        # their QoS event handlers, so InvalidHandle escapes spin() and the node dies
        # (e.g. right after a successful map save). The entity is gone by the next
        # iteration, so carry on.
        while rclpy.ok():
            try:
                executor.spin_once()
            except InvalidHandle:
                node.get_logger().warn('Executor skipped an entity destroyed mid-wait (map relay); continuing.')
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
    