#!/usr/bin/env python3
import os, sys, json, threading, time, uuid, cv2

import rclpy
from cv_bridge import CvBridge
from std_msgs.msg import String
from sensor_msgs.msg import Image, CompressedImage
from bot_custom_interfaces.srv import SetYoloFilter
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# lib/ is installed alongside this script (lib/bot_yolo/lib/) and lives at
# scripts/lib/ in the source tree — both are the script's own directory.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from BotBrain.botbrain_ws.src.bot_yolo.scripts.lib.yolo_model import YoloModel
from BotBrain.botbrain_ws.src.bot_yolo.scripts.lib.update import Update

# SetYoloFilter.command: what to edit (must match the .srv doc)
CMD_CONF = 1      # set confidence (model + upload filter)
CMD_CLASSES = 2   # class filter for the upload (uses request.classes)
CMD_ENABLE = 3    # enable/disable inference (uses request.value)
CMD_TRACKING = 4  # enable/disable tracking (uses request.value)
CMD_UPLOAD = 5    # enable/disable uploader (uses request.value)

# while tracking is on (heavier on CPU) inference is throttled to this interval (~3 Hz);
# tracking off runs at the full timer rate (~10 Hz).
INFER_INTERVAL_TRACKING = 0.333

class YoloLifecycleNode(LifecycleNode):
    def __init__(self):
        super().__init__('yolo_node')

        # ---- Model paths ----
        # Injected by the launch file (models_dir + model.pt_name/engine_name from config).
        # Empty by default: if the node is run without the launch, configure will fail.
        self.declare_parameter('pt_path', '')
        self.declare_parameter('engine_path', '')

        # ---- Topics ----
        self.declare_parameter('topics.camera', 'front_camera/color/image_raw')
        self.declare_parameter('topics.image_compressed', 'yolo/image_compressed')
        self.declare_parameter('topics.detections', 'yolo/detections')

        # ---- YoloModel: model ----
        self.declare_parameter('model.imgsz', [480, 640])
        self.declare_parameter('model.conf',  0.50)
        self.declare_parameter('model.device', '0') # load/inference device
        self.declare_parameter('model.export_device', 'dla:0')  # engine build device

        # ---- YoloModel: tracking ----
        self.declare_parameter('tracking.use_tracking', True)
        self.declare_parameter('tracking.tracker_cfg', 'botsort.yaml')

        # ---- YoloModel: draw ----
        self.declare_parameter('draw.draw_labels', True)
        self.declare_parameter('draw.label_every_n', 1)
        self.declare_parameter('draw.line_thickness', 2)
        self.declare_parameter('draw.font_scale', 0.5)
        self.declare_parameter('draw.font_thickness', 1)

        # ---- Node ----
        self.declare_parameter('jpeg_quality', 50)

        # ---- Upload parameters ----
        self.declare_parameter('upload.session_id', '')
        self.declare_parameter('upload.object_filter', '0')
        self.declare_parameter('upload.track_cooldown_sec', 2.0)
        self.declare_parameter('upload.track_cache_max', 512)
        self.declare_parameter('upload.track_dedupe_once', True)
        self.declare_parameter('upload.require_tracked', True)
        self.declare_parameter('upload.upload_image', True)
        self.declare_parameter('upload.upload_jpeg_quality', 85)

        # ---- Handles / runtime state ----
        self.bridge: CvBridge | None = None
        # cv_image slot guarded by _lock: image_callback writes the latest frame,
        # the timer takes-and-clears it. Newest frame wins.
        self._lock = threading.Lock()
        self.cv_image = None
        self._enabled = True  # command=3 toggles this; when False the loop skips inference
        self._last_infer_ts = 0.0  # throttle: timestamp of the last processed frame

        self.yolo = None

        # uploader: inference stores the latest (frame, dets) here; the upload timer
        # consumes them. _upload_lock keeps frame+dets read/written as one consistent
        # pair (same tick). Disabled by default (command=5 toggles it on).
        self.update = None
        self._upload_enabled = False
        self._upload_lock = threading.Lock()
        self._last_frame = None
        self._last_dets = None

        # pubs/subs/timer/service
        self.image_compressed_pub = None
        self.detection_pub = None
        self.sub = None
        self._timer = None
        self._upload_timer = None
        self._filter_srv = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Configuring YOLO node…')
        try:
            self._load_params()

            # model paths must be provided by the launch file — refuse to configure otherwise
            if not self.pt_path or not self.engine_path:
                self.get_logger().error(
                    'pt_path/engine_path are empty. Run this node via yolo.launch.py '
                    '(it injects the paths from src/bot_yolo/models/yolo/). Staying unconfigured.')
                return TransitionCallbackReturn.FAILURE

            self._configure_yolo()
            self._configure_uploader()
            self.bridge = CvBridge()

            # lifecycle publishers
            self.image_compressed_pub = self.create_lifecycle_publisher(CompressedImage, self.image_compressed_topic, 10)
            self.detection_pub  = self.create_lifecycle_publisher(String, self.detections_topic, 10)

            # runtime filter service: adjust conf / class filter without restarting
            self._filter_srv = self.create_service(
                SetYoloFilter, 'yolo/set_filter', self._set_filter_callback)

            self.get_logger().info("YOLO configured.")
            
            return TransitionCallbackReturn.SUCCESS
        
        except Exception as e:
            self.get_logger().error(f'on_configure() failed: {e}')
            self._cleanup_resources()
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Activating YOLO node…')

        # activate the lifecycle publishers (base class handles them)
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret

        # camera subscriber — only consume images while active
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.sub = self.create_subscription(Image, self.camera_topic, self.image_callback, qos)

        # inference timer (10 Hz). MutuallyExclusive so two inferences never overlap.
        self._timer = self.create_timer(
            0.1, self.inference_loop_callback, callback_group=MutuallyExclusiveCallbackGroup())

        # upload timer — same rate as inference, own callback group so a slow upload
        # never blocks inference. Consumes the latest (frame, dets) buffer.
        self._upload_timer = self.create_timer(
            0.1, self.upload_loop_callback, callback_group=MutuallyExclusiveCallbackGroup())

        self.get_logger().info("YOLO active.")

        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Deactivating YOLO node…')

        # tear down the timers and subscriber created in on_activate
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None

        if self._upload_timer is not None:
            self.destroy_timer(self._upload_timer)
            self._upload_timer = None

        if self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None

        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Cleaning up YOLO node…')

        # destroy the lifecycle publishers created in on_configure
        if self.image_compressed_pub is not None:
            self.destroy_publisher(self.image_compressed_pub)
            self.image_compressed_pub = None

        if self.detection_pub is not None:
            self.destroy_publisher(self.detection_pub)
            self.detection_pub = None

        if self._filter_srv is not None:
            self.destroy_service(self._filter_srv)
            self._filter_srv = None

        self._cleanup_resources()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Shutting down YOLO node…')

        # shutdown can be entered from any state, so tear down everything:
        # timers + subscriber (from on_activate) and publishers (from on_configure)
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None

        if self._upload_timer is not None:
            self.destroy_timer(self._upload_timer)
            self._upload_timer = None

        if self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None

        if self.image_compressed_pub is not None:
            self.destroy_publisher(self.image_compressed_pub)
            self.image_compressed_pub = None

        if self.detection_pub is not None:
            self.destroy_publisher(self.detection_pub)
            self.detection_pub = None

        if self._filter_srv is not None:
            self.destroy_service(self._filter_srv)
            self._filter_srv = None

        self._cleanup_resources()
        return TransitionCallbackReturn.SUCCESS

    def inference_loop_callback(self):
        # skip the whole tick if inference is disabled (command=3) or model not ready
        if not self._enabled or self.yolo is None or self.yolo.model is None:
            return

        # throttle only when tracking is on (heavier on CPU): cap inference at ~3 Hz.
        # Tracking off runs at the full timer rate (~10 Hz).
        if self.yolo.get_tracking() and (time.time() - self._last_infer_ts) < INFER_INTERVAL_TRACKING:
            return
        self._last_infer_ts = time.time()

        # take-and-clear the latest frame; skip this tick if none arrived
        with self._lock:
            frame = self.cv_image
            self.cv_image = None

        if frame is None:
            return

        try:
            dets_list, annotated = self.yolo.infer(frame)
        except Exception as e:
            self.get_logger().warn(f"Inference error: {e}")
            return

        # annotated is RGB; convert to BGR once here so the published JPEG has correct colors
        ok, jpeg = cv2.imencode(
            '.jpg', cv2.cvtColor(annotated, cv2.COLOR_RGB2BGR),
            [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
        )
        if ok:
            comp = CompressedImage()
            comp.format = 'jpeg'
            comp.data = jpeg.tobytes()
            self.image_compressed_pub.publish(comp)

        payload = {"detections_num": str(len(dets_list)), "detected_objects": dets_list}
        msg_json = String()
        msg_json.data = json.dumps(payload, separators=(',', ':'))
        self.detection_pub.publish(msg_json)

        # hand the latest annotated frame + detections to the upload timer (if enabled)
        if self._upload_enabled and dets_list:
            with self._upload_lock:
                self._last_frame = annotated
                self._last_dets = dets_list

    def upload_loop_callback(self):
        # skip if uploader disabled/unavailable
        if not self._upload_enabled or self.update is None or not self.update.available():
            return

        # take-and-clear the latest (frame, dets) pair as a unit
        with self._upload_lock:
            frame = self._last_frame
            dets = self._last_dets
            self._last_frame = None
            self._last_dets = None

        if frame is None or not dets:
            return

        try:
            if self.yolo.get_tracking():
                # tracking on: continuous upload with per-track dedupe/cooldown
                self.update.upload(frame, dets)
            else:
                # tracking off: no track ids for dedupe, so upload this one frame
                # (conf/class filter only) and disable the uploader again
                self.update.upload_snapshot(frame, dets)
                self._upload_enabled = False
                self.get_logger().info('upload snapshot done (tracking off); uploader disabled.')
        except Exception as e:
            self.get_logger().warn(f"Upload error: {e}")

    def _load_params(self):
        """Read all ROS parameters into instance attributes."""
        self.pt_path = self.get_parameter('pt_path').value
        self.engine_path = self.get_parameter('engine_path').value
        # ---- topics ----
        self.camera_topic          = str(self.get_parameter('topics.camera').value)
        self.image_compressed_topic = str(self.get_parameter('topics.image_compressed').value)
        self.detections_topic      = str(self.get_parameter('topics.detections').value)

        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)

        # ---- model ----
        self.conf = float(self.get_parameter('model.conf').value)
        # device: load/inference device — "0" (GPU) or "cpu". A DLA engine is loaded
        # with the GPU index, not "dla:0" (that is only valid at export time).
        self.device = str(self.get_parameter('model.device').value)
        # export_device: device the engine is BUILT for — "dla:0" (DLA + GPU fallback) or "0".
        self.export_device = str(self.get_parameter('model.export_device').value)

        imgsz_param = self.get_parameter('model.imgsz').value
        self.imgsz = tuple(imgsz_param) if isinstance(imgsz_param, list) else (imgsz_param, imgsz_param)

        # ---- tracking ----
        self.use_tracking = bool(self.get_parameter('tracking.use_tracking').value)
        self.tracker_cfg  = self.get_parameter('tracking.tracker_cfg').value

        # ---- draw ----
        self.draw_labels    = bool(self.get_parameter('draw.draw_labels').value)
        self.label_every_n  = int(self.get_parameter('draw.label_every_n').value)
        self.line_thickness = int(self.get_parameter('draw.line_thickness').value)
        self.font_scale     = float(self.get_parameter('draw.font_scale').value)
        self.font_thickness = int(self.get_parameter('draw.font_thickness').value)

    def _configure_yolo(self):
        """Build the YoloModel and load its engine (heavy, one-time setup)."""
        self.yolo = YoloModel(
            pt_path=self.pt_path,
            engine_path=self.engine_path,
            imgsz=self.imgsz,
            device=self.device,
            export_device=self.export_device,
            conf=self.conf,
            use_tracking=self.use_tracking,
            tracker_cfg=self.tracker_cfg,
            draw_labels=self.draw_labels,
            label_every_n=self.label_every_n,
            line_thickness=self.line_thickness,
            font_scale=self.font_scale,
            font_thickness=self.font_thickness,
            log_info=self.get_logger().info,
            log_warn=self.get_logger().warn,
        )
        self.yolo.load()

    def _configure_uploader(self):
        """Build the Update (Supabase uploader) from the upload parameters."""
        session_id = str(self.get_parameter('upload.session_id').value).strip() or str(uuid.uuid4())
        self.update = Update(
            session_id=session_id,
            min_confidence=self.conf,  # shared with the model (updated together via command=1)
            object_filter=str(self.get_parameter('upload.object_filter').value),
            track_cooldown_sec=float(self.get_parameter('upload.track_cooldown_sec').value),
            track_cache_max=int(self.get_parameter('upload.track_cache_max').value),
            track_dedupe_once=bool(self.get_parameter('upload.track_dedupe_once').value),
            require_tracked=bool(self.get_parameter('upload.require_tracked').value),
            upload_image=bool(self.get_parameter('upload.upload_image').value),
            upload_jpeg_quality=int(self.get_parameter('upload.upload_jpeg_quality').value),
            log_info=self.get_logger().info,
            log_warn=self.get_logger().warn,
            log_error=self.get_logger().error,
            ros_logger=self.get_logger(),  # so SupabaseUploader logs the real storage path
        )
        # connect to Supabase (leaves uploader unavailable if it fails; upload no-ops)
        self.update.init_uploader()

    def _set_filter_callback(self, request, response):
        """Service: adjust detection/upload at runtime.

        command:
          CMD_CONF=1     -> set confidence (model + upload filter; applied even if upload off)
          CMD_CLASSES=2  -> upload class filter (applied even if upload off)
          CMD_ENABLE=3   -> enable/disable inference (request.value)
          CMD_TRACKING=4 -> enable/disable tracking (request.value)
          CMD_UPLOAD=5   -> enable/disable uploader (request.value)
        The model always detects all classes; class filtering belongs to the uploader.
        conf/classes edit the uploader even while it is disabled, so it is ready when enabled.
        """
        if self.yolo is None:
            response.success = False
            response.message = 'detection model not configured'
            response.applied_classes = []
            return response

        response.applied_classes = []

        if request.command == CMD_CONF:
            # confidence is shared: model + upload filter. Applied even if upload is off.
            self.yolo.set_conf(request.conf)
            if self.update is not None:
                self.update.set_config(min_confidence=request.conf)
            response.success = True
            response.message = f'conf={request.conf:.2f}'

        elif request.command == CMD_CLASSES:
            # class filter is upload-only (model always detects all). Applied even if off.
            object_filter = ','.join(str(c) for c in request.classes)
            if self.update is not None:
                self.update.set_config(object_filter=object_filter)
            response.success = True
            response.message = f'upload classes={object_filter or "all"}'

        elif request.command == CMD_ENABLE:
            self._enabled = bool(request.value)
            response.success = True
            response.message = f'inference {"enabled" if self._enabled else "disabled"}'

        elif request.command == CMD_TRACKING:
            self.yolo.set_tracking(request.value)
            if request.value and self.update is not None:
                # track ids restart from 1 when tracking is re-enabled; drop the
                # dedupe/cooldown caches so reused ids are not skipped as already seen
                self.update.clear_cache()
            # drop the pre-toggle (frame, dets) pair so the upload timer never
            # consumes detections from the other tracking mode (e.g. a snapshot
            # inheriting stale track ids and landing in a track folder)
            with self._upload_lock:
                self._last_frame = None
                self._last_dets = None
            response.success = True
            response.message = f'tracking {"enabled" if request.value else "disabled"}'

        elif request.command == CMD_UPLOAD:
            self._upload_enabled = bool(request.value)
            response.success = True
            response.message = f'uploader {"enabled" if self._upload_enabled else "disabled"}'

        else:
            response.success = False
            response.message = (f'invalid command {request.command} '
                                '(use 1=conf, 2=classes, 3=enable, 4=tracking, 5=upload)')

        self.get_logger().info(f'set_filter: {response.message}')
        return response

    def _cleanup_resources(self):
        self.yolo = None
        self.update = None
        self.bridge = None
        with self._lock:
            self.cv_image = None
        with self._upload_lock:
            self._last_frame = None
            self._last_dets = None

    def image_callback(self, msg: Image):
        try:
            if self.bridge is None:
                return
            with self._lock:
                self.cv_image = self.bridge.imgmsg_to_cv2(msg, 'passthrough')  # native RGB8, no BGR swap
        except Exception as e:
            self.get_logger().warn(f"cv_bridge error: {e}")
            return

def main(args=None):
    rclpy.init(args=args)
    node = YoloLifecycleNode()
    exec_ = MultiThreadedExecutor()
    exec_.add_node(node)
    try:
        exec_.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
