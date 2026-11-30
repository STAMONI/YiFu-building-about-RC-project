"""Pure-vision lane detector supporting TensorRT 10, ONNX Runtime, and OpenCV backends."""
from pathlib import Path
import time
import cv2
import numpy as np


class LaneDetector:
    INPUT_W = 512
    INPUT_H = 256

    def __init__(self, backend: str = "auto",
                 model_path: str | None = None,
                 engine_path: str | None = None):
        base = Path(__file__).resolve().parent / "models"
        self.model_path = Path(model_path) if model_path else (base / "tiny_lane_net.onnx")
        self.engine_path = Path(engine_path) if engine_path else (base / "tiny_lane_net_fp16.engine")

        self.backend = "opencv"
        self.ort_session = None
        self.ort_input_name = None
        self.trt_context = None
        self.trt_engine = None
        self.trt_in = None
        self.trt_out = None
        self.trt_in_name = None
        self.trt_out_name = None
        self.torch = None

        self.roi_top_ratio = 0.56
        self.mask_thresh = 0.45
        self._init_backend(backend.lower())

    def _init_backend(self, requested: str):
        order = ["trt", "onnx", "opencv"] if requested == "auto" else [requested]
        for b in order:
            if b == "trt" and self._try_init_trt():
                self.backend = "tensorrt-fp16"
                return
            if b == "onnx" and self._try_init_onnx():
                return
            if b == "opencv":
                self.backend = "opencv"
                return
        self.backend = "opencv"

    def _try_init_trt(self) -> bool:
        if not self.engine_path.is_file():
            return False
        try:
            import tensorrt as trt
            import torch
            if not torch.cuda.is_available():
                return False
            logger = trt.Logger(trt.Logger.WARNING)
            runtime = trt.Runtime(logger)
            engine = runtime.deserialize_cuda_engine(self.engine_path.read_bytes())
            if engine is None:
                return False
            context = engine.create_execution_context()
            in_name = engine.get_tensor_name(0)
            out_name = engine.get_tensor_name(1)
            self.torch = torch
            self.trt_engine = engine
            self.trt_context = context
            self.trt_in_name = in_name
            self.trt_out_name = out_name
            self.trt_in = torch.empty((1, 3, self.INPUT_H, self.INPUT_W), dtype=torch.float32, device="cuda")
            self.trt_out = torch.empty((1, 1, self.INPUT_H, self.INPUT_W), dtype=torch.float32, device="cuda")
            context.set_tensor_address(in_name, int(self.trt_in.data_ptr()))
            context.set_tensor_address(out_name, int(self.trt_out.data_ptr()))
            return True
        except Exception:
            return False

    def _try_init_onnx(self) -> bool:
        if not self.model_path.is_file():
            return False
        try:
            import onnxruntime as ort
            avail = ort.get_available_providers()
            providers = [p for p in ("CUDAExecutionProvider", "CPUExecutionProvider") if p in avail]
            if not providers:
                providers = ["CPUExecutionProvider"]
            self.ort_session = ort.InferenceSession(str(self.model_path), providers=providers)
            self.ort_input_name = self.ort_session.get_inputs()[0].name
            active = self.ort_session.get_providers()[0]
            self.backend = "onnx-cuda" if "CUDA" in active else "onnx-cpu"
            return True
        except Exception:
            return False

    def _infer_mask(self, frame_bgr: np.ndarray) -> np.ndarray:
        small = cv2.resize(frame_bgr, (self.INPUT_W, self.INPUT_H), interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        nchw = np.transpose(rgb, (2, 0, 1))[None, ...]

        if self.trt_context is not None:
            self.trt_in.copy_(self.torch.from_numpy(nchw), non_blocking=False)
            stream = self.torch.cuda.current_stream().cuda_stream
            self.trt_context.execute_async_v3(stream)
            self.torch.cuda.synchronize()
            prob = self.trt_out[0, 0].detach().cpu().numpy()
            return (prob > self.mask_thresh).astype(np.uint8) * 255

        if self.ort_session is not None:
            prob = self.ort_session.run(None, {self.ort_input_name: nchw})[0][0, 0]
            return (prob > self.mask_thresh).astype(np.uint8) * 255

        # OpenCV fallback
        hls = cv2.cvtColor(small, cv2.COLOR_BGR2HLS)
        white = cv2.inRange(hls, (0, 185, 0), (180, 255, 80))
        yellow = cv2.inRange(hls, (15, 80, 90), (38, 220, 255))
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        sobel = np.abs(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3))
        edge = (sobel > 45).astype(np.uint8) * 255
        return cv2.bitwise_or(cv2.bitwise_or(white, yellow), edge)

    def _fit_sliding_window(self, warped: np.ndarray):
        h, w = warped.shape
        hist = np.sum(warped[h // 2 :, :], axis=0)
        mid = w // 2
        left_base = int(np.argmax(hist[:mid]))
        right_base = int(np.argmax(hist[mid:])) + mid

        n_win = 8
        win_h = h // n_win
        margin = max(28, w // 12)
        minpix = 25

        nz_y, nz_x = warped.nonzero()
        lx_cur, rx_cur = left_base, right_base
        left_inds, right_inds = [], []

        for win in range(n_win):
            y_low = h - (win + 1) * win_h
            y_high = h - win * win_h
            g_l = ((nz_y >= y_low) & (nz_y < y_high) & (nz_x >= lx_cur - margin) & (nz_x < lx_cur + margin)).nonzero()[0]
            g_r = ((nz_y >= y_low) & (nz_y < y_high) & (nz_x >= rx_cur - margin) & (nz_x < rx_cur + margin)).nonzero()[0]
            left_inds.append(g_l)
            right_inds.append(g_r)
            if len(g_l) > minpix:
                lx_cur = int(np.mean(nz_x[g_l]))
            if len(g_r) > minpix:
                rx_cur = int(np.mean(nz_x[g_r]))

        left_inds = np.concatenate(left_inds) if left_inds else np.array([], dtype=int)
        right_inds = np.concatenate(right_inds) if right_inds else np.array([], dtype=int)

        left_fit = np.polyfit(nz_y[left_inds], nz_x[left_inds], 2) if len(left_inds) > 120 else None
        right_fit = np.polyfit(nz_y[right_inds], nz_x[right_inds], 2) if len(right_inds) > 120 else None
        return left_fit, right_fit

    def process(self, frame_bgr: np.ndarray):
        t0 = time.perf_counter()
        h, w = frame_bgr.shape[:2]
        mask_small = self._infer_mask(frame_bgr)
        mask = cv2.resize(mask_small, (w, h), interpolation=cv2.INTER_NEAREST)

        # Trapezoid ROI in lower half
        roi_pts = np.array([[
            (int(w * 0.08), h),
            (int(w * 0.38), int(h * self.roi_top_ratio)),
            (int(w * 0.62), int(h * self.roi_top_ratio)),
            (int(w * 0.92), h),
        ]], dtype=np.int32)
        roi_mask = np.zeros_like(mask)
        cv2.fillPoly(roi_mask, roi_pts, 255)
        masked = cv2.bitwise_and(mask, roi_mask)

        src = np.float32([
            [w * 0.38, h * min(0.85, self.roi_top_ratio + 0.02)], [w * 0.62, h * min(0.85, self.roi_top_ratio + 0.02)],
            [w * 0.92, h * 0.98], [w * 0.08, h * 0.98],
        ])
        dst = np.float32([
            [w * 0.22, 0], [w * 0.78, 0],
            [w * 0.78, h], [w * 0.22, h],
        ])
        M = cv2.getPerspectiveTransform(src, dst)
        Minv = cv2.getPerspectiveTransform(dst, src)
        warped = cv2.warpPerspective(masked, M, (w, h))

        left_fit, right_fit = self._fit_sliding_window(warped)
        ploty = np.linspace(0, h - 1, 60)

        overlay = np.zeros_like(frame_bgr)
        left_detected = left_fit is not None
        right_detected = right_fit is not None
        offset_px = 0.0

        if left_detected and right_detected:
            lx = np.clip(left_fit[0] * ploty**2 + left_fit[1] * ploty + left_fit[2], 0, w - 1)
            rx = np.clip(right_fit[0] * ploty**2 + right_fit[1] * ploty + right_fit[2], 0, w - 1)
            pts_l = np.array([np.transpose(np.vstack([lx, ploty]))], dtype=np.int32)
            pts_r = np.array([np.flipud(np.transpose(np.vstack([rx, ploty])))], dtype=np.int32)
            pts = np.hstack((pts_l, pts_r))
            cv2.fillPoly(overlay, pts, (34, 197, 94))
            cv2.polylines(overlay, pts_l, False, (56, 189, 248), 8)
            cv2.polylines(overlay, pts_r, False, (250, 204, 21), 8)
            lane_center = 0.5 * (lx[-1] + rx[-1])
            offset_px = float(lane_center - w * 0.5)
        elif left_detected:
            lx = np.clip(left_fit[0] * ploty**2 + left_fit[1] * ploty + left_fit[2], 0, w - 1)
            pts_l = np.array([np.transpose(np.vstack([lx, ploty]))], dtype=np.int32)
            cv2.polylines(overlay, pts_l, False, (56, 189, 248), 8)
            offset_px = float((lx[-1] + w * 0.28) - w * 0.5)
        elif right_detected:
            rx = np.clip(right_fit[0] * ploty**2 + right_fit[1] * ploty + right_fit[2], 0, w - 1)
            pts_r = np.array([np.transpose(np.vstack([rx, ploty]))], dtype=np.int32)
            cv2.polylines(overlay, pts_r, False, (250, 204, 21), 8)
            offset_px = float((rx[-1] - w * 0.28) - w * 0.5)

        unwarped = cv2.warpPerspective(overlay, Minv, (w, h))
        vis = cv2.addWeighted(frame_bgr, 1.0, unwarped, 0.45, 0)
        cv2.polylines(vis, roi_pts, True, (148, 163, 184), 1, cv2.LINE_AA)

        dt = max(1e-4, time.perf_counter() - t0)
        fps = round(1.0 / dt, 1)
        offset_norm = round(offset_px / max(1.0, w * 0.5), 3)

        # HUD
        cv2.rectangle(vis, (12, 12), (430, 92), (15, 23, 42), -1)
        cv2.putText(vis, f"Backend: {self.backend} | FPS: {fps:.1f}", (22, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (56, 189, 248), 2, cv2.LINE_AA)
        status_txt = f"L:{'OK' if left_detected else '--'} R:{'OK' if right_detected else '--'} | Offset: {offset_px:+.1f}px"
        cv2.putText(vis, status_txt, (22, 74),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (226, 232, 240), 2, cv2.LINE_AA)

        info = {
            "fps": fps,
            "backend": self.backend,
            "width": w,
            "height": h,
            "offset_px": round(offset_px, 1),
            "offset_norm": offset_norm,
            "left_detected": left_detected,
            "right_detected": right_detected,
            "timestamp": round(time.time(), 3),
        }
        return vis, info
