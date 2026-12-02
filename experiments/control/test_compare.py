from importlib import util
from pathlib import Path

spec = util.spec_from_file_location('compare', Path(__file__).with_name('compare.py'))
compare = util.module_from_spec(spec)
spec.loader.exec_module(compare)


def test_mcnemar_and_fisher():
    assert abs(compare.mcnemar(0, 5) - 0.0625) < 1e-12
    assert compare.mcnemar(0, 0) == 1.0
    assert abs(compare.fisher(10, 10, 0, 10) - 1.0825e-5) < 1e-8
    assert compare.fisher(5, 10, 5, 10) == 1.0


def test_wilcoxon_signed_rank():
    assert abs(compare.wilcoxon([1, 2, 3, 4, 5]) - 0.0625) < 1e-12
    assert abs(compare.wilcoxon([-1, 2, 3, 4, 5, 6]) - 0.0625) < 1e-12
    assert abs(compare.wilcoxon([1, 1, -1, 2]) - 0.5) < 1e-12           # ties: mean ranks, exact
    assert abs(compare.wilcoxon([0.5, -0.2, 1.3, 2.0, -0.1, 0.7, 0.9, 1.1, -0.4, 0.3]) - 0.037109375) < 1e-12
    assert compare.wilcoxon([0.0, 0.0]) == 1.0                           # equal progress: no evidence


def test_pairs_from_results_csv(tmp_path):
    head = 'name,map,profile,complete,progress_m,sim_sec,lap_sec,lat_mean\n'
    rows = ['01_01,m,judge_py,True,15.7,80,65,0.01', '01_02,m,judge_cpp,True,15.7,70,55,0.012',
            '02_01,m,judge_py,False,6.0,40,,0.02', '02_02,m,judge_cpp,True,15.7,72,57,0.011']
    (tmp_path / 'results.csv').write_text(head + '\n'.join(rows) + '\n')
    runs = compare.load([str(tmp_path)])
    assert len(runs) == 2 and set(runs[(str(tmp_path), '02')]) == {'judge_py', 'judge_cpp'}
