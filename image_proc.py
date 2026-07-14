"""
image_proc.py — Image processing pipeline: ROI, Otsu threshold, midline extraction

Algorithm flow:
  1. Crop ROI (lower 60% of frame — road area)
  2. Convert to grayscale
  3. Adaptive Otsu threshold with shadow protection
  4. Morphological open (erode + dilate) to remove noise
  5. Extract midline: for each row, find midpoint of black pixels
  6. Near-field / far-field weighted fusion
"""

import image
import math
from collections import namedtuple

# Result of image processing
ProcResult = namedtuple('ProcResult', [
    'midline_offset',      # -100..100, 0 = centered
    'line_detected',       # True if any line pixels found
    'red_block_detected',  # True if finish line (red) detected
    'junction_type',       # 'none', 't_junction', 'cross', 'roundabout'
    'obstacle_warning',    # True if STM32 sent OA signal
    'debug_image',         # Image reference for overlay
])

RoiRect = namedtuple('RoiRect', ['x', 'y', 'w', 'h'])


class ImageProcessor:
    """Processes captured frames to extract line position & road features."""

    # ROI: lower portion of frame where the track appears
    ROI_Y_START  = 0.40    # 40% from top
    ROI_Y_END    = 1.00    # bottom

    # Otsu shadow protection: if global mean is below this, use higher threshold floor
    SHADOW_MEAN_THRESHOLD = 60
    OTSU_FLOOR_NORMAL     = 40
    OTSU_FLOOR_SHADOW     = 25

    # Near-field / far-field split
    FAR_RATIO  = 0.6       # upper 60% of ROI = far field
    FAR_WEIGHT = 0.3       # far field weight (less reliable)
    NEAR_WEIGHT = 0.7      # near field weight

    def __init__(self, img_width, img_height):
        self.width  = img_width
        self.height = img_height
        self.roi = RoiRect(
            x=0,
            y=int(img_height * self.ROI_Y_START),
            w=img_width,
            h=int(img_height * (self.ROI_Y_END - self.ROI_Y_START))
        )

    def process(self, img: image.Image) -> ProcResult:
        """Full processing pipeline. Returns ProcResult."""

        # ── Crop to ROI ─────────────────────────────────────────────
        roi_img = img.copy(roi=(self.roi.x, self.roi.y,
                                self.roi.w, self.roi.h))

        # ── Grayscale ───────────────────────────────────────────────
        gray = roi_img.to_grayscale()

        # ── Global mean for shadow detection ────────────────────────
        stats = gray.get_statistics()
        global_mean = stats.mean()

        # ── Adaptive Otsu threshold ─────────────────────────────────
        if global_mean < self.SHADOW_MEAN_THRESHOLD:
            # Shadow region: use lower floor to capture faint line
            floor = self.OTSU_FLOOR_SHADOW
        else:
            floor = self.OTSU_FLOOR_NORMAL

        threshold = max(gray.get_threshold(), floor)
        binary = gray.binary([(0, threshold)], invert=False)

        # ── Morphological open (remove salt noise) ──────────────────
        binary.erode(1)
        binary.dilate(1)

        # ── Extract midline ─────────────────────────────────────────
        far_section_h   = int(self.roi.h * self.FAR_RATIO)
        near_section_h   = self.roi.h - far_section_h

        far_offset   = self._find_midline(binary, 0, far_section_h)
        near_offset  = self._find_midline(binary, far_section_h, self.roi.h)

        # Weighted fusion
        if far_offset is not None and near_offset is not None:
            offset = (near_offset * self.NEAR_WEIGHT
                      + far_offset * self.FAR_WEIGHT)
            line_detected = True
        elif near_offset is not None:
            offset = near_offset
            line_detected = True
        elif far_offset is not None:
            offset = far_offset
            line_detected = True
        else:
            offset = 0.0
            line_detected = False

        # ── Junction detection ──────────────────────────────────────
        junction = self._detect_junction(binary)

        # ── Red block detection (finish line) ───────────────────────
        red_detected = self._detect_red_block(img)

        return ProcResult(
            midline_offset=offset,
            line_detected=line_detected,
            red_block_detected=red_detected,
            junction_type=junction,
            obstacle_warning=False,   # set by FSM from STM32 message
            debug_image=img
        )

    def _find_midline(self, binary, y_start, y_end):
        """
        Scan each row in [y_start, y_end], find black pixel midpoint.
        Returns average offset from image center (-100..100) or None.
        """
        cx = self.roi.w // 2
        row_offsets = []

        for y in range(y_start, y_end, 2):   # every 2 rows for speed
            row_pixels = 0
            row_sum_x  = 0

            for x in range(self.roi.w):
                if binary.get_pixel(x, y) == 0:   # black = line
                    row_pixels += 1
                    row_sum_x  += x

            if row_pixels >= 3:    # minimum cluster size
                midpoint = row_sum_x / row_pixels
                row_offsets.append((midpoint - cx) / cx)   # normalised

        if not row_offsets:
            return None

        return (sum(row_offsets) / len(row_offsets)) * 100.0

    def _detect_junction(self, binary):
        """
        Detect T-junction / crossroads / roundabout by analysing
        horizontal black pixel spread across rows.

        A junction has significantly more black pixels in the far field
        (wider line → splitting path).
        """
        far_h   = int(self.roi.h * self.FAR_RATIO)
        far_row_pixels = 0
        near_row_pixels = 0

        # Count black pixels in middle row of far and near sections
        far_y  = far_h // 2
        near_y = far_h + (self.roi.h - far_h) // 2

        for x in range(self.roi.w):
            if binary.get_pixel(x, far_y) == 0:
                far_row_pixels += 1
        for x in range(self.roi.w):
            if binary.get_pixel(x, near_y) == 0:
                near_row_pixels += 1

        if near_row_pixels == 0:
            return 'none'

        ratio = far_row_pixels / near_row_pixels

        if ratio > 4.0:
            return 't_junction'     # line suddenly widens → T-junction
        elif ratio > 3.0:
            return 'cross'          # medium spread → crossroad
        elif ratio > 1.8:
            return 'roundabout'     # moderate spread → roundabout entry
        else:
            return 'none'

    def _detect_red_block(self, img):
        """
        Detect large red region (finish line marker).
        Scans ROI for pixels with dominant red channel.
        """
        red_count = 0
        threshold = 150  # red channel must exceed green+blue by this much

        # Sample every 4th pixel for speed
        for y in range(self.roi.y, self.roi.y + self.roi.h, 4):
            for x in range(0, self.roi.w, 4):
                r = img.get_pixel(x, y, False)[0]
                g = img.get_pixel(x, y, False)[1]
                b = img.get_pixel(x, y, False)[2]
                if r > g + threshold and r > b + threshold:
                    red_count += 1

        # >5% of sampled pixels are red → finish line detected
        total_samples = (self.roi.h // 4) * (self.roi.w // 4)
        return red_count > (total_samples * 0.05)
