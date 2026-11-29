"""YOLOv8 segmentation and calibrated grasp candidate selection."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .vision import cam2base, pixel_to_plane


@dataclass(frozen=True)
class Observation:
    view: str
    center: tuple
    score: float
    complete: bool
    width_mm: float
    pixel: tuple
    contour: np.ndarray


class Segmenter:
    """Read a standard YOLOv8-seg ONNX export with NMS outside the graph."""

    def __init__(self, model, classes, target_class, confidence, threads,
                 single_view_confidence=0.5):
        import onnxruntime as ort

        if not 0 <= target_class < classes:
            raise ValueError('目标类别超出模型类别范围')
        options = ort.SessionOptions()
        options.intra_op_num_threads = int(threads)
        self.session = ort.InferenceSession(
            model, sess_options=options, providers=['CPUExecutionProvider'])
        inp = self.session.get_inputs()[0]
        if inp.type != 'tensor(float)' or len(inp.shape) != 4:
            raise ValueError('需要 float32 NCHW YOLOv8-seg 模型')
        _, channels, self.height, self.width = inp.shape
        if channels != 3 or not all(isinstance(n, int) and n > 0
                                  for n in (self.height, self.width)):
            raise ValueError('模型输入需要固定的 3×H×W')
        self.input_name = inp.name
        self.classes = classes
        self.target_class = target_class
        self.confidence = confidence
        self.single_view_confidence = single_view_confidence
        self.low_light_curve = np.asarray(
            255.0 * (np.arange(256, dtype=np.float32) / 255.0) ** 0.55, dtype=np.uint8)

    @staticmethod
    def _box_iou(first, second):
        x1, y1, w1, h1 = cv2.boundingRect(first)
        x2, y2, w2, h2 = cv2.boundingRect(second)
        overlap_w = max(0, min(x1 + w1, x2 + w2) - max(x1, x2))
        overlap_h = max(0, min(y1 + h1, y2 + h2) - max(y1, y2))
        overlap = overlap_w * overlap_h
        return overlap / (w1 * h1 + w2 * h2 - overlap)

    def infer(self, frame):
        detections = self._infer(frame)
        weak = [i for i, (_, score, complete) in enumerate(detections)
                if complete and score < self.single_view_confidence]
        if not weak or cv2.mean(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))[0] >= 80:
            return detections
        confirmations = self._infer(cv2.LUT(frame, self.low_light_curve))
        for index in weak:
            contour, score, complete = detections[index]
            matching = [candidate_score for other, candidate_score, full in confirmations
                        if full and candidate_score >= self.single_view_confidence
                        and self._box_iou(contour, other) >= 0.65]
            if matching:
                detections[index] = (contour, max(matching), complete)
        return detections

    def _infer(self, frame):
        source_h, source_w = frame.shape[:2]
        scale = min(self.width / source_w, self.height / source_h)
        w, h = round(source_w * scale), round(source_h * scale)
        left, top = (self.width - w) // 2, (self.height - h) // 2
        image = np.full((self.height, self.width, 3), 114, dtype=np.uint8)
        image[top:top + h, left:left + w] = cv2.resize(frame, (w, h))
        rgb = image[:, :, ::-1].transpose(2, 0, 1)
        tensor = np.ascontiguousarray(rgb[None], dtype=np.float32) / 255.0
        outputs = self.session.run(None, {self.input_name: tensor})
        prediction = next((a[0] for a in outputs if a.ndim == 3), None)
        proto = next((a[0] for a in outputs if a.ndim == 4), None)
        if prediction is None or proto is None:
            raise ValueError('缺少 YOLOv8-seg 检测或掩膜输出')
        channels = 4 + self.classes + proto.shape[0]
        if prediction.shape[0] == channels:
            prediction = prediction.T
        elif prediction.shape[1] != channels:
            raise ValueError('模型输出和类别数不匹配')
        scores = prediction[:, 4:4 + self.classes]
        best = np.argmax(scores, axis=1)
        indexes = np.flatnonzero(
            (best == self.target_class) &
            (scores[:, self.target_class] >= self.confidence))
        if not len(indexes):
            return []
        rows = prediction[indexes]
        confidence = scores[indexes, self.target_class]
        boxes = rows[:, :4].copy()
        boxes[:, :2] -= boxes[:, 2:] / 2
        chosen = cv2.dnn.NMSBoxes(
            boxes.tolist(), confidence.tolist(), self.confidence, 0.45)
        results = []
        for i in np.asarray(chosen, dtype=int).reshape(-1)[:8]:
            x, y, bw, bh = boxes[i]
            x0, y0 = max(0, int((x - left) / scale)), max(0, int((y - top) / scale))
            x1 = min(source_w, math.ceil((x + bw - left) / scale))
            y1 = min(source_h, math.ceil((y + bh - top) / scale))
            if x1 <= x0 or y1 <= y0:
                continue
            logits = np.einsum('c,chw->hw', rows[i, 4 + self.classes:], proto)
            mask = cv2.resize(logits, (self.width, self.height))[top:top + h, left:left + w]
            mask = cv2.resize(mask, (source_w, source_h))
            crop = (mask[y0:y1, x0:x1] > 0).astype(np.uint8)
            contours, _ = cv2.findContours(crop, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            contour = max(contours, key=cv2.contourArea) + np.array([x0, y0], dtype=np.int32)
            complete = (x0 > 5 and y0 > 5 and x1 < source_w - 5 and y1 < source_h - 5)
            results.append((contour, float(confidence[i]), complete))
        return results


def observe(view, frame, pose, model, robot, handeye, k, dist, height, min_area):
    rotation, translation = cam2base(robot, handeye, pose)
    observations = []
    for contour, score, complete in model.infer(frame):
        if cv2.contourArea(contour) < min_area * (1.0 if complete else 0.25):
            continue
        (_, _), (box_w, box_h), _ = cv2.minAreaRect(contour)
        area = box_w * box_h
        complete = bool(complete and area and cv2.contourArea(contour) / area >= 0.62)
        m = cv2.moments(contour)
        if not m['m00']:
            continue
        uv = (m['m10'] / m['m00'], m['m01'] / m['m00'])
        center = pixel_to_plane(*uv, k, dist, rotation, translation, height)
        if center is None or not np.isfinite(center).all():
            continue
        # Fit dimensions after perspective correction, so a pixel-aligned box
        # does not add width to the physical contour.
        outline = cv2.approxPolyDP(contour, 1.0, True).reshape(-1, 2)
        points = [pixel_to_plane(*point, k, dist, rotation, translation, height)
                  for point in outline]
        width = math.inf
        if len(points) >= 3 and all(point is not None and np.isfinite(point).all() for point in points):
            (_, _), (short_side, long_side), _ = cv2.minAreaRect(
                np.asarray(points, dtype=np.float32)[:, :2].copy())
            if min(short_side, long_side) < 18.0:
                complete = False
            # Use the largest possible width until wrist roll is calibrated.
            width = math.hypot(short_side, long_side)
        observations.append(Observation(
            view, tuple(float(v) for v in center[:2]), score, complete,
            float(width), uv, contour))
    return observations


def select(observations, max_distance, jaw_width, reachable, single_view_confidence=0.5):
    """Return a grasp or the reason to reconsider the viewpoint."""
    if not observations:
        return 'missing', None
    clusters = []
    for obs in sorted(observations, key=lambda item: -item.score):
        matches = [group for group in clusters
                   if all(math.dist(obs.center, item.center) <= max_distance for item in group)]
        if matches:
            group = min(matches, key=lambda items: math.dist(obs.center, items[0].center))
            if all(item.view != obs.view for item in group):
                group.append(obs)
        else:
            clusters.append([obs])
    complete = [
        [item for item in group if item.complete]
        for group in clusters if any(item.complete for item in group)
    ]
    if not complete:
        return 'incomplete', max(observations, key=lambda item: item.score).center
    if len(complete) > 1:
        return 'ambiguous', None
    good = [item for item in complete[0] if 0 < item.width_mm <= jaw_width]
    if not good:
        return 'too_wide', min(item.width_mm for item in complete[0])
    if len(good) == 1 and good[0].score < single_view_confidence:
        return 'weak', None
    weights = [item.score for item in good]
    center = tuple(np.average([item.center for item in good], axis=0, weights=weights))
    candidates = [center, *(item.center for item in good)]
    for candidate in candidates:
        elbow = reachable(*candidate)
        if elbow:
            return 'grasp', (candidate, elbow, max(good, key=lambda item: item.score))
    return 'unreachable', center
