"""Perception map relay and drawing: grid conversion, panel transform, throttling, launch defaults."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from types import SimpleNamespace as N
import numpy as np
import pytest
from PyQt5.QtGui import QImage
from PyQt5.QtWidgets import QApplication
from line_follower_gcs.map_image import FREE, OCCUPIED, UNKNOWN, grid_extent, grid_to_rgba
from line_follower_gcs.model import RateGate
from line_follower_gcs.window import GcsWindow


def test_grid_values_map_to_colours():
    rgba = grid_to_rgba([100, 0, -1, 100], 2, 2)
    # data row 0 (low y) = [100, 0] ends up in the bottom image row
    assert tuple(rgba[1, 0]) == OCCUPIED and tuple(rgba[1, 1]) == FREE
    assert tuple(rgba[0, 0]) == UNKNOWN and tuple(rgba[0, 1]) == OCCUPIED
    assert rgba.dtype == np.uint8 and rgba.flags['C_CONTIGUOUS'] and UNKNOWN[3] == 0 and FREE[3] < OCCUPIED[3]


def test_extent_uses_origin_and_resolution():
    info = N(origin=N(position=N(x=-1.8, y=-2.0)), width=400, height=300, resolution=.01)
    assert grid_extent(info) == pytest.approx((-1.8, -2.0, 2.2, 1.0))


def grid_window(cell_x, cell_y):
    """A 100x100 grid at 0.01 m from origin (1, 2) with one 10x10 occupied block at that cell."""
    data = np.full((100, 100), -1, np.int8)
    data[cell_y:cell_y+10, cell_x:cell_x+10] = 100
    rgba = grid_to_rgba(data.ravel(), 100, 100)
    image = QImage(rgba.data, 100, 100, rgba.strides[0], QImage.Format_RGBA8888).copy()
    return {'image': image, 'extent': (1., 2., 2., 3.)}


def bright_centre(panel):
    image = panel.grab().toImage()
    pts = [(x, y) for x in range(image.width()) for y in range(image.height())
           if image.pixelColor(x, y).blue() >= 250 and image.pixelColor(x, y).green() >= 235]
    assert pts
    return np.mean([p[0] for p in pts]), np.mean([p[1] for p in pts])


def test_panel_draws_grid_in_odom_coordinates():
    app = QApplication.instance() or QApplication([])
    window = GcsWindow()
    window.resize(1000, 800)
    window.show()
    panel = window.map_panel
    panel.follow, panel.scale = False, 60.           # odom origin at the panel centre
    ox, oy = panel.width()/2, panel.height()/2
    # block at columns 20..29, rows 40..49: x = 1.20..1.30, y = 2.40..2.50 (row 0 = lowest y, +x right)
    window.on_map(grid_window(20, 40))
    x, y = bright_centre(panel)
    assert abs(x - (ox + 1.25*60)) < 3 and abs(y - (oy - 2.45*60)) < 3
    # larger x moves right, larger y moves up (smaller screen y)
    window.on_map(grid_window(60, 70))
    x2, y2 = bright_centre(panel)
    assert abs(x2 - (ox + 1.65*60)) < 3 and abs(y2 - (oy - 2.75*60)) < 3
    window.on_link({'state': 'OK', 'rate': 3., 'age': .1})
    assert 'MAP' in window.link_label.text() and 'age' in window.link_label.text()
    window.begin_replay()
    assert panel.grid is None
    window.close()


def test_map_is_cleared_and_marked_lost_when_it_stops():
    import time
    app = QApplication.instance() or QApplication([])
    window = GcsWindow()
    window.on_map(grid_window(20, 40))
    window.on_link({'state': 'OK', 'rate': 3., 'age': .1})
    assert window.map_panel.grid is not None and 'LOST' not in window.link_label.text()
    window.map_times[-1] = time.monotonic() - 3.          # last /gcs/map 3 s ago
    window.refresh_map()                                  # what the window timer calls
    assert window.map_panel.grid is None
    assert 'MAP  LOST' in window.link_label.text() and 'age 3.' in window.link_label.text()
    window.on_map(grid_window(20, 40))                    # map is back
    window.refresh_map()
    assert window.map_panel.grid is not None and 'LOST' not in window.link_label.text()
    window.close()


def test_rate_gate_throttles_to_rate():
    gate = RateGate(3.)
    allowed = [t for t in np.arange(0, 3, .02) if gate.allow(t)]
    assert 8 <= len(allowed) <= 10                          # ~3 Hz out of 50 Hz in
    assert RateGate(0).allow(0.) and RateGate(0).period == 0.


def test_launch_defaults():
    import importlib.util
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('line_follower_gcs'))/'launch/lf_gcs.launch.py'
    spec = importlib.util.spec_from_file_location('lf_gcs_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    defaults = {e.name: ''.join(t.text for t in e.default_value) for e in description.entities
                if type(e).__name__ == 'DeclareLaunchArgument'}
    assert defaults == {'use_sim_time': 'true', 'camera': 'raw', 'record_on_start': 'false',
                        'ui': 'true', 'rate_hz': '3.0', 'odom_fallback': 'false'}
    text = path.read_text()
    assert "'map_topic': '/lf/map'" in text and "'mission_commands': False" in text
