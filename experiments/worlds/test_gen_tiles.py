"""Ramp geometry must leave the neighbouring lane traversable."""
import xml.etree.ElementTree as ET

from gen_cases import run_program, write_track
from gen_tiles import T, hill_width


def test_tile_ramp_clearance_preserves_height_and_matches_metadata(tmp_path):
    approach = [(x, 5) for x in range(1, 11)]
    adjacent = [(10, 6)] + [(x, 7) for x in range(10, 0, -1)]
    heading = [0] * len(approach)
    assert hill_width(approach, heading, 2) == 0.66
    width = hill_width(approach + adjacent, heading, 2)
    assert width == 0.44
    assert 2 * T - 0.153 - width / 2 > 0.06
    center, ramps, _ = run_program([('S', .44), ('RAMP', .44, .44, .44, .088), ('S', .44)],
                                   x=.33, y=1.21)
    ramps[0]['width'] = width
    meta = write_track(tmp_path, 'clearance', center, [], ramps, [],
                       {'group': 'tiles'}, 0, mat=(3.3, 3.3))
    assert meta['ramps'][0]['width'] == width
    assert meta['ramps'][0]['height_m'] == .088
    root = ET.parse(tmp_path / 'clearance.sdf')
    pieces = root.findall('.//link[@name="surface"]/*')
    sizes = [child.findtext('./geometry/box/size') for child in pieces
             if child.get('name', '').startswith('ramp_')]
    assert len(sizes) == 6
    assert all(float(size.split()[1]) == width for size in sizes)
