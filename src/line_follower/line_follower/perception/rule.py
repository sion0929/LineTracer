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
        # rule.roi_crop: run the filters below only on the seen view (+ margin), off by default
        box = board.roi_box(valid) if gp('rule.roi_crop', False) else None
        full_line = line
        if box is not None:
            line, valid_c = line[box], valid[box]
        else:
            valid_c = valid
        # rule.thin_open: drop marks thinner than this many cells (tile seams), 0 = off
        thin = int(gp('rule.thin_open', 0))
        if thin > 1:
            line = vision.remove_thin(line, thin)
        # real-board filters (perception/board.py), both off by default
        if gp('rule.comp_filter', False):
            line = board.component_filter(line)
        if gp('rule.board_mask', False):
            line = self._board_filter(line, valid_c, bgr, pitch, x_max, box, gp)
        if box is not None:
            full_line = np.zeros_like(full_line)
            full_line[box] = line
            line = full_line
        return PerceptionOutput(line=line, valid=valid, obstacle=None)

    def _board_filter(self, line, valid, bgr, pitch, x_max, box, gp):
        """rule.board_mask; rule.board_every N > 1 reuses the board area of the last computed
        frame for N - 1 frames (lighter; the board area moves a few cm in that time)."""
        node = self.node
        every = max(1, int(gp('rule.board_every', 1)))
        n = getattr(node, 'board_frame', 0)
        node.board_frame = n + 1
        keep = getattr(node, 'board_keep', None)
        if (every == 1 or keep is None or n % every == 0 or keep.shape != line.shape
                or getattr(node, 'board_box', None) != box):
            bev_bgr, _ = vision.bev_warp(bgr, pitch, x_max)
            if box is not None:
                bev_bgr = bev_bgr[box]
            keep, _ = board.board_keep(bev_bgr, valid, margin_cm=gp('rule.board_margin_cm', 2.5))
            node.board_keep = keep
            node.board_box = box
        return board.component_board_filter(line, keep, min_inside=gp('rule.board_min_inside', 0.25))
