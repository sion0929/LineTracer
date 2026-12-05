"""Rule-based perception: OpenCV threshold on the BEV image (original user algorithm).

Owner: rule-based teammate. Change freely; keep the PerceptionOutput contract.
"""
import numpy as np

from .. import vision
from . import board
from .base import Perception, PerceptionOutput


class RulePerception(Perception):
    def process(self, bgr, gray, pitch, x_max):
        # near_scale (node parameter, dual resolution): 0.5 = threshold the 320x240 image
        scale = self.node.get_parameter('near_scale').value if self.node.has_parameter('near_scale') else 1.0
        gp = lambda n, d: self.node.get_parameter(n).value if self.node.has_parameter(n) else d  # noqa: E731
        if gp('rule.method', 'threshold') == 'blackhat':
            # local contrast: robust to exposure / gamma changes, ignores wide shadow blobs
            line, valid = vision.line_mask_blackhat(gray, pitch, x_max, scale=scale,
                                                    kernel=gp('rule.bh_kernel', 9),
                                                    min_diff=gp('rule.bh_min', 30.0), rel=gp('rule.bh_rel', 0.25),
                                                    kernel2=gp('rule.bh_kernel2', 0),
                                                    edge_fill=gp('rule.bh_edge_fill', 0))
        else:
            line, valid = vision.line_mask(gray, pitch, x_max, scale=scale)
        # rule.max_width_m: drop broad shadow/dark blobs (0 = off, legacy bit-identical)
        max_width = (float(self.node.get_parameter('rule.max_width_m').value)
                     if self.node.has_parameter('rule.max_width_m') else 0.0)
        if max_width > 0.0:
            line = vision.remove_wide(line, max_width)
        # rule.thick_cut_m: cut only the parts wider than this (shadow bands), keep thin pieces
        thick = (float(self.node.get_parameter('rule.thick_cut_m').value)
                 if self.node.has_parameter('rule.thick_cut_m') else 0.0)
        if thick > 0.0:
            line = vision.cut_thick(line, thick)
        # rule.shade_ratio: drop line cells as coloured as the shaded mat (shadows), 0 = off
        shade = gp('rule.shade_ratio', 0.0)
        if shade > 0.0:
            line = vision.reject_shaded(line, valid, bgr, pitch, x_max, scale, ratio=shade)
        # From here on work on the ROI crop only (rows r0..end). The margin cells outside the
        # written view are kept so the filters at the ROI edge see the same neighbourhood as the
        # old full-frame path. Paste back into the full BEV to keep the output contract.
        r0 = vision.roi_row0(x_max)
        line, valid = line[r0:], valid[r0:]
        # rule.thin_open: drop marks thinner than this many cells (tile seams), 0 = off
        thin = int(gp('rule.thin_open', 0))
        if thin > 1:
            line = vision.remove_thin(line, thin)
        # real-board filters (perception/board.py), both off by default
        # rule.fast: the exact fast paths (same masks; board.*_fast), False = the original functions
        fast = gp('rule.fast', False)
        labels = None     # fast path: the comp_filter labels, reused by the board filter (same components)
        if gp('rule.comp_filter', False):
            if fast:
                line, labels = board.component_filter_fast(line, return_labels=True)
            else:
                line = board.component_filter(line)
        if gp('rule.board_mask', False):
            bev_bgr, _, _ = vision.bev_roi(bgr, pitch, x_max, scale=1.0)
            if fast:
                line = board.board_filter_fast(line, bev_bgr, valid, margin_cm=gp('rule.board_margin_cm', 2.5),
                                               min_inside=gp('rule.board_min_inside', 0.25), labels=labels)
            else:
                keep, _ = board.board_keep(bev_bgr, valid, margin_cm=gp('rule.board_margin_cm', 2.5))
                line = board.component_board_filter(line, keep, min_inside=gp('rule.board_min_inside', 0.25))
        full_line = np.zeros((vision.BH, vision.BW), np.uint8)
        full_valid = np.zeros((vision.BH, vision.BW), np.uint8)
        full_line[r0:] = line
        full_valid[r0:] = valid
        return PerceptionOutput(line=full_line, valid=full_valid, obstacle=None)
