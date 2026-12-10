import os
import cv2
import numpy as np
from ultralytics import YOLO

class YoloModel:
    def __init__(
        self,
        pt_path,
        engine_path,
        imgsz,
        device="0",              # load/inference device (e.g. "0" for GPU, "cpu")
        export_device="dla:0",   # build device: "dla:0" (DLA+GPU fallback) or "0" (GPU)
        conf=0.50,
        use_tracking=True,
        tracker_cfg="bytetrack.yaml",
        workspace=4,
        # drawing style
        draw_labels=True,
        label_every_n=1,
        line_thickness=2,
        font_scale=0.5,
        font_thickness=1,
        # logging: callables (msg:str)->None; default to print
        log_info=None,
        log_warn=None,
    ):
        self.pt_path = pt_path
        self.engine_path = engine_path
        self.imgsz = tuple(imgsz) if isinstance(imgsz, (list, tuple)) else (imgsz, imgsz)
        self.img_h, self.img_w = self.imgsz
        self.device = device
        self.export_device = export_device
        # conf/use_tracking can change at runtime via set_* (atomic attr writes).
        # The model always detects ALL classes; class filtering belongs to the uploader.
        self.conf = conf
        self.use_tracking = use_tracking
        self.tracker_cfg = tracker_cfg
        self.workspace = workspace

        self.draw_labels = draw_labels
        self.label_every_n = label_every_n
        self.line_thickness = line_thickness
        self.font_scale = font_scale
        self.font_thickness = font_thickness
        self.font = cv2.FONT_HERSHEY_SIMPLEX

        self._log_info = log_info or (lambda m: print(m))
        self._log_warn = log_warn or (lambda m: print(m))

        self.model = None
        self.class_names = {}
        self._frame_idx = 0

    # ---------------- runtime config ---------------- #
    # conf/use_tracking are simple attributes read directly during infer();
    # Python attribute get/set is atomic, so no lock is needed.

    def set_conf(self, conf: float):
        """Update the confidence threshold at runtime."""
        self.conf = float(conf)

    def set_tracking(self, enabled: bool):
        """Enable/disable tracking at runtime.

        True  -> model.track() (keeps track ids across frames).
        False -> model.predict() (detection only, lighter on CPU).
        """
        enabled = bool(enabled)
        if not enabled and self.use_tracking:
            self._teardown_tracker()
        self.use_tracking = enabled

    def _teardown_tracker(self):
        """Detach the tracker so predict() is really tracker-free.

        ultralytics' track() registers on_predict_start/on_predict_postprocess_end
        callbacks that never check the mode and are never unregistered, so once
        tracking has run they keep executing BoTSORT (GMC optical flow included)
        on every predict() call and keep the old track ids alive. Removing them
        here (model.callbacks is shared with the predictor) stops that; the next
        track() call re-registers and builds fresh trackers, so ids restart.
        """
        if self.model is None:
            return
        for event in ("on_predict_start", "on_predict_postprocess_end"):
            self.model.callbacks[event] = [
                cb for cb in self.model.callbacks.get(event, [])
                if getattr(cb, "func", cb).__module__ != "ultralytics.trackers.track"
            ]
        predictor = getattr(self.model, "predictor", None)
        if predictor is None:
            return
        # forward pre-hook installed for ReID feature extraction (with_reid: true)
        hook = getattr(predictor, "_hook", None)
        if hook is not None:
            hook.remove()
            del predictor._hook
        if hasattr(predictor, "trackers"):
            del predictor.trackers

    def get_tracking(self) -> bool:
        return self.use_tracking

    # ---------------- engine build / load ---------------- #

    def _export_engine(self):
        """Build the FP16 TensorRT engine from the .pt weights.

        FP16 needs no calibration dataset; the engine is written to engine_path and
        can be committed so identical boards skip the build.
        """
        self._log_info(
            f"Building TensorRT engine: imgsz={self.imgsz}, FP16, export_device={self.export_device}")
        model_tmp = YOLO(self.pt_path)
        exported = model_tmp.export(
            format="engine",
            imgsz=self.imgsz,
            half=True,
            device=self.export_device,  # "0" (GPU) or "dla:0" (DLA + GPU fallback)
            dynamic=False,
            workspace=self.workspace,
        )
        if exported and os.path.abspath(str(exported)) != os.path.abspath(self.engine_path):
            os.replace(str(exported), self.engine_path)

    def _load_engine(self):
        """Load the engine and warm it up (first inference allocates CUDA buffers)."""
        self.model = YOLO(self.engine_path)
        self.model.overrides['imgsz'] = self.imgsz
        self.model.overrides['conf'] = self.conf
        self.model.overrides['device'] = self.device
        self.model.overrides['verbose'] = False

        dummy = np.zeros((self.img_h, self.img_w, 3), dtype=np.uint8)
        _ = self.model.predict(dummy, imgsz=self.imgsz, conf=self.conf,
                               device=self.device, verbose=False)

        # names only AFTER the warmup: for a TRT engine, Model.names is a property
        # that builds (and discards) a throwaway predictor — a full engine load —
        # on every access while no predictor exists yet. hasattr() triggers it too.
        self.class_names = self.model.names if hasattr(self.model, "names") else {}

    def load(self):
        """Load a committed engine if present; rebuild from .pt if missing/incompatible."""
        if os.path.exists(self.engine_path):
            self._log_info("Found existing engine, loading.")
            try:
                self._load_engine()
                return
            except Exception as e:
                self._log_warn(f"Existing engine failed to load ({e}); rebuilding from .pt.")
        self._export_engine()
        self._load_engine()

    # ---------------- inference ---------------- #

    def infer(self, frame):
        """Run detection/tracking on an RGB frame.

        Returns (dets_list, annotated_rgb). dets_list is a list of dicts with
        object_id/object/confidence/track_id. annotated_rgb is the frame with boxes
        drawn (same array when there are no detections).
        """
        if self.model is None:
            return [], frame

        # conf/use_tracking are read directly (atomic). The model always detects all
        # classes; class filtering is done later by the uploader, not here.
        if self.use_tracking:
            results = self.model.track(
                frame, persist=True, tracker=self.tracker_cfg,
                imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False
            )[0]
        else:
            results = self.model.predict(
                frame, imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False
            )[0]

        dets_list = []
        boxes = getattr(results, 'boxes', None)
        if boxes is None or len(boxes) == 0:
            return dets_list, frame

        confs = boxes.conf.view(-1).detach().cpu().numpy() if getattr(boxes, "conf", None) is not None else []
        clses = boxes.cls.view(-1).detach().cpu().numpy() if getattr(boxes, "cls", None) is not None else []
        tids = (boxes.id.view(-1).detach().cpu().numpy()
                if self.use_tracking and getattr(boxes, "id", None) is not None else [])
        xyxy = boxes.xyxy.detach().cpu().numpy()

        for i in range(len(xyxy)):
            cls_id = int(clses[i]) if i < len(clses) else -1
            label = self.class_names.get(cls_id, str(cls_id)) if cls_id >= 0 else "unknown"
            conf = float(confs[i]) if i < len(confs) else 0.0
            tid = int(tids[i]) if (self.use_tracking and i < len(tids)
                                   and tids[i] is not None and int(tids[i]) >= 0) else None
            dets_list.append({
                "object_id": str(cls_id if cls_id >= 0 else -1),
                "object": label,
                "confidence": f"{conf:.3f}",
                "track_id": tid,
            })

        annotated = self._draw(frame, xyxy, clses, confs, tids)
        return dets_list, annotated

    def _draw(self, frame_rgb, xyxy, clses, confs, tids):
        img = frame_rgb
        H, W = img.shape[:2]
        lt = self.line_thickness
        # draw text every label_every_n frames (counter advances each call)
        self._frame_idx += 1
        draw_text = self.draw_labels and (self._frame_idx % self.label_every_n == 0)
        color = (130, 29, 183)  # RGB: magenta/purple

        for i in range(len(xyxy)):
            x1, y1, x2, y2 = xyxy[i]
            x1 = int(x1); y1 = int(y1); x2 = int(x2); y2 = int(y2)
            x1 = 0 if x1 < 0 else (W - 1 if x1 >= W else x1)
            y1 = 0 if y1 < 0 else (H - 1 if y1 >= H else y1)
            x2 = 0 if x2 < 0 else (W - 1 if x2 >= W else x2)
            y2 = 0 if y2 < 0 else (H - 1 if y2 >= H else y2)

            cv2.rectangle(img, (x1, y1), (x2, y2), color, lt)

            if draw_text:
                conf = confs[i] if i < len(confs) else 0.0
                tid = int(tids[i]) if (self.use_tracking and i < len(tids)
                                       and tids[i] is not None and int(tids[i]) >= 0) else -1
                cls_id = int(clses[i]) if i < len(clses) else 0
                label = self.class_names.get(cls_id, str(cls_id))
                s = f"{label} {conf:.2f}" if tid < 0 else f"{label} {conf:.2f} id:{tid}"

                (tw, th), baseline = cv2.getTextSize(s, self.font, self.font_scale, self.font_thickness)
                x2bg = min(x1 + tw + 4, W - 1)
                y2bg = min(y1 + th + baseline + 4, H - 1)
                cv2.rectangle(img, (x1, y1), (x2bg, y2bg), color, thickness=-1)
                cv2.putText(img, s, (x1 + 2, y1 + th + 1), self.font, self.font_scale,
                            (255, 255, 255), self.font_thickness, cv2.LINE_AA)
        return img
