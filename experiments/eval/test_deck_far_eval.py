import json

import numpy as np

from deck_far_eval import BANDS, FIELDS, compare, score_run


def test_replay_uses_logged_grid_and_counts_only_activated_line(tmp_path):
    world = tmp_path / 'track.json'
    world.write_text(json.dumps({
        'ramps': [dict(x0=-.7, y0=0, heading=0, up=.44, deck=.44, down=.44, width=.44)],
        'centerline': [[1.39, 0], [1.41, 0]],
    }))
    run = tmp_path / 'run'
    folder = run / 'perception_log'
    folder.mkdir(parents=True)
    (run / 'result.json').write_text(json.dumps({'map': str(world)}))
    grid = dict(res_m=.005, x_far_m=1.6, y_half_m=.4, shape=[258, 160])
    (folder / 'meta.json').write_text(json.dumps({'grid': grid, 'settings': {}}))
    mask = np.zeros((4, 258, 160), dtype=bool)
    mask[:, 40, 80] = True
    valid = np.ones_like(mask)
    pack = lambda image: np.packbits(image.reshape(4, -1), axis=1)
    np.savez(folder / 'chunk_0000.npz', t=np.arange(4), pose=np.zeros((4, 3)),
             pitch=np.zeros(4), travel=np.zeros(4), used=np.ones(4, dtype=bool),
             line=pack(mask), valid=pack(valid), far=pack(np.zeros_like(mask)),
             slope=np.full(4, 2), elev=np.full(4, .06))

    run_score = score_run((run, {}, 'world', 1.2, .02))
    assert run_score['deck_frames'] == 4
    assert run_score['counts'][3] == [1, 1, 20, 20, 5, 5]
    assert sum(row[0] for row in run_score['counts']) == 1


def test_pose_matching_does_not_overweight_a_stopped_candidate():
    counts = np.ones((len(BANDS), len(FIELDS)), dtype=int).tolist()
    base_frame = dict(pose=[0.0, 0.0, -3.14], counts=counts)
    near_frame = dict(pose=[0.01, 0.0, 3.14], counts=counts)
    turned_frame = dict(pose=[0.0, 0.0, 1.5], counts=counts)
    base = dict(map='track', stations={'0:1': [base_frame], '0:2': [base_frame]})
    candidate = dict(map='track', stations={'0:1': [near_frame] * 4, '0:2': [turned_frame]})
    paired = compare([base], [candidate])
    assert paired['frame_pairs'] == paired['stations'] == 1
    assert paired['baseline'] == paired['candidate'] == counts
