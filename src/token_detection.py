"""OpenCV wall-token candidates and first-pass Erebus token classification."""

import math

try:
    import cv2
    import numpy as np
except ImportError:  # Keep the drive controller usable without optional CV libs.
    cv2 = None
    np = None


RING_COLORS = {
    "K": (0, 0, 0), "R": (0, 0, 255), "Y": (0, 255, 255),
    "G": (0, 255, 0), "B": (255, 0, 0),
}
RING_VALUES = {"K": -2, "R": -1, "Y": 0, "G": 1, "B": 2}
RING_CODES = {0: "F", 1: "P", 2: "C", 3: "O"}
VICTIM_CODES = {"sad": "H", "neutral": "S", "happy": "U"}


def _bgr(frame, width, height):
    """Convert Webots BGRA byte buffer to a BGR ndarray."""
    if cv2 is None or np is None or not frame:
        return None
    try:
        image = np.frombuffer(frame, dtype=np.uint8).reshape((height, width, 4))
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    except (ValueError, TypeError):
        return None


def _circle_candidates(image):
    """Find round/elliptic targets; Hough detects partial arcs at image edges."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (7, 7), 1.5)
    height, width = gray.shape
    minimum = max(8, min(width, height) // 18)
    circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1.2,
                               minDist=max(12, minimum), param1=90,
                               param2=27, minRadius=minimum,
                               maxRadius=max(minimum + 1, min(width, height)))
    result = []
    if circles is not None:
        result.extend((float(x), float(y), float(r), "circle")
                      for x, y, r in np.round(circles[0]).astype(int))

    # Token face cards are square. Contours allow candidates even when more
    # than half of a close token is cropped and Hough cannot close the circle.
    edges = cv2.Canny(gray, 45, 130)
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < minimum * minimum:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        ratio = w / float(max(1, h))
        if 0.62 <= ratio <= 1.6 and min(w, h) >= minimum:
            result.append((x + w / 2.0, y + h / 2.0,
                           max(w, h) / 2.0, "square"))

    # Merge near-identical circle/contour candidates by keeping the larger.
    result.sort(key=lambda item: item[2], reverse=True)
    unique = []
    for candidate in result:
        x, y, radius, _ = candidate
        if not any(math.hypot(x - ux, y - uy) < max(8, radius * 0.35)
                   for ux, uy, _, _ in unique):
            unique.append(candidate)
    return unique[:12]


def _sample_ring_code(image, cx, cy, radius):
    """Read five concentric bands and apply the official sum-to-code table."""
    height, width = image.shape[:2]
    rings = []
    confidences = []
    for fraction in (0.0, 0.3, 0.5, 0.7, 0.9):
        x, y = int(round(cx + fraction * radius)), int(round(cy))
        if not (0 <= x < width and 0 <= y < height):
            return None, None, 0.0
        pixel = image[y, x].astype(float)
        distances = {key: np.linalg.norm(np.asarray(value, dtype=float) - pixel)
                     for key, value in RING_COLORS.items()}
        ordered = sorted(distances.values())
        color = min(distances, key=distances.get)
        # Confidence is based on the gap between the closest and second
        # closest palette color; uncertain lighting stays out of the map.
        confidences.append(min(1.0, max(0.0, (ordered[1] - ordered[0]) / 220.0)))
        rings.append(color)
    total = sum(RING_VALUES[color] for color in rings)
    return RING_CODES.get(total), rings, sum(confidences) / len(confidences)


def _face_classification(image, cx, cy, radius):
    """Estimate sad/neutral/happy from eye and mouth landmarks in a white card."""
    height, width = image.shape[:2]
    x0, x1 = max(0, int(cx - radius)), min(width, int(cx + radius))
    y0, y1 = max(0, int(cy - radius)), min(height, int(cy + radius))
    card = image[y0:y1, x0:x1]
    if card.size == 0 or min(card.shape[:2]) < 18:
        return None, 0.0
    gray = cv2.cvtColor(card, cv2.COLOR_BGR2GRAY)
    # Dark printed face features on a light square. Ignore the outer 20% so
    # borders and cropped background do not dominate the face shape.
    h, w = gray.shape
    roi = gray[int(h * 0.2):max(int(h * 0.8), int(h * 0.2) + 1),
               int(w * 0.2):max(int(w * 0.8), int(w * 0.2) + 1)]
    _, ink = cv2.threshold(roi, 95, 255, cv2.THRESH_BINARY_INV)
    contours, _ = cv2.findContours(ink, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    components = []
    for contour in contours:
        x, y, cw, ch = cv2.boundingRect(contour)
        if cv2.contourArea(contour) >= max(2, roi.size * 0.001):
            components.append((x + cw / 2.0, y + ch / 2.0, cw, ch, contour))
    if len(components) < 3:
        return None, 0.0
    # Eyes are the two small dark components in the upper half, separated in x.
    upper = [item for item in components if item[1] < roi.shape[0] * 0.58]
    if len(upper) < 2:
        return None, 0.0
    upper.sort(key=lambda item: item[0])
    eyes = upper[:2]
    if eyes[1][0] - eyes[0][0] < roi.shape[1] * 0.12:
        return None, 0.0
    eye_y = (eyes[0][1] + eyes[1][1]) / 2.0
    mouth_candidates = [item for item in components
                        if item[1] > eye_y + roi.shape[0] * 0.08]
    if not mouth_candidates:
        return None, 0.0
    mouth = max(mouth_candidates, key=lambda item: item[2] * item[3])
    contour = mouth[4]
    mx = contour[:, 0, 0].astype(float)
    my = contour[:, 0, 1].astype(float)
    if len(mx) < 5:
        return None, 0.0
    # A smile has a lower centre, a frown a higher centre; near-flat is neutral.
    left_y = float(np.mean(my[mx <= np.quantile(mx, 0.25)]))
    right_y = float(np.mean(my[mx >= np.quantile(mx, 0.75)]))
    center_y = float(np.mean(my[(mx >= np.quantile(mx, 0.4)) &
                                (mx <= np.quantile(mx, 0.6))]))
    curve = (center_y - (left_y + right_y) / 2.0) / max(1.0, roi.shape[0])
    if curve > 0.035:
        return "happy", min(0.75, 0.45 + curve)
    if curve < -0.035:
        return "sad", min(0.75, 0.45 - curve)
    return "neutral", 0.45


def detect_tokens(frames):
    """Return deduplicated low-confidence token hypotheses from camera frames."""
    if cv2 is None or np is None:
        return [], "OpenCV/NumPy unavailable"
    hypotheses = []
    for camera_name, frame, width, height in frames:
        image = _bgr(frame, width, height)
        if image is None:
            continue
        for cx, cy, radius, shape in _circle_candidates(image):
            code, rings, ring_confidence = _sample_ring_code(image, cx, cy, radius)
            face, face_confidence = _face_classification(image, cx, cy, radius)
            if code:
                hypotheses.append({"camera": camera_name, "kind": "cognitive_target",
                                   "code": code, "rings": rings,
                                   "center": [round(cx, 1), round(cy, 1)],
                                   "radius": round(radius, 1), "shape": shape,
                                   "confidence": ring_confidence})
            elif face:
                hypotheses.append({"camera": camera_name, "kind": "face_candidate",
                                   "face": face, "code": VICTIM_CODES[face],
                                   "center": [round(cx, 1), round(cy, 1)],
                                   "radius": round(radius, 1), "shape": shape,
                                   "confidence": face_confidence})
    return hypotheses, None
