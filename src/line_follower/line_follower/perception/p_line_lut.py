"""Calibrated per-cell line probability lookup for the optional ``p_line`` map layer.

The 36 entries (hits x write band x hill) are model A from
``experiments/p_line/models.json`` / ``models.md``, fitted on the V9 tuning logs
(``lead/map_logs_100_v9``, 74 maps) as described in ``experiments/p_line/CALIB_REPORT.md``
(section 5).  They are reproduced here as a constant so the perception package has no
dependency on the experiment folder.

Refit pending: the tuning logs are V9 BEV output and the fit used one train/test split,
so the values are a first calibration, not a confirmed one.
"""
import numpy as np

# hits bins: 1 | 2 | 3 | 4-7 | 8-15 | 16+
HITS_EDGES = (2, 3, 4, 8, 16)
# write band from the axle: near < 0.6 m | mid 0.6-1.0 m | far > 1.0 m
BAND_EDGES = (0.6, 1.0)
NEAR, MID, FAR = 0, 1, 2

# table[hit_bin][band][hill] with hill = write made while slope state != flat
TABLE = np.array([
    [[0.9985532052241463, 0.9495949389226812],
     [0.9444632473337010, 0.4568311207952980],
     [0.8818305793256892, 0.13658273953578498]],
    [[0.9975603007433603, 0.9997022756016506],
     [0.9497055701844345, 0.9060438504832564],
     [0.8790893959684053, 0.11950129587982079]],
    [[0.9947304608606704, 0.9997337123393645],
     [0.9460501085659054, 0.9535750361231651],
     [0.9188735756930690, 0.15659313993446264]],
    [[0.9963526280798490, 0.9999310980678106],
     [0.9664952351844013, 0.9177916138133373],
     [0.9672806374787939, 0.16095529165347905]],
    [[0.9982704571473650, 0.9999603319810567],
     [0.9855472455644889, 0.9063266115804072],
     [0.9680300308792030, 0.20415702444671982]],
    [[0.9999506694852439, 0.9999976167042196],
     [0.9985622547864160, 0.9498406917188582],
     [0.9843868596909865, 0.4102808633105725]],
], dtype=np.float64)

TABLE_U8 = np.rint(TABLE * 255.0).astype(np.uint8)


def hits_bin(hits):
    """0..5 bin index for a hit count (1 -> 0, 2 -> 1, ... 16+ -> 5)."""
    return int(np.searchsorted(HITS_EDGES, hits, side='right'))


def probability(hits, band, hill):
    """Probability in [0, 1] for a hit count, band (NEAR/MID/FAR) and hill flag."""
    return float(TABLE[hits_bin(hits), int(band), 1 if hill else 0])


def probability_u8(hits, band, hill):
    """uint8 (probability * 255) for a hit count, band and hill flag."""
    return int(TABLE_U8[hits_bin(hits), int(band), 1 if hill else 0])


def probabilities_u8(hits, band, hill):
    """Vectorised uint8 lookup: hits / band arrays, one frame-wide hill flag."""
    bins = np.searchsorted(HITS_EDGES, np.asarray(hits), side='right')
    bands = np.clip(np.asarray(band, dtype=np.intp), NEAR, FAR)
    return TABLE_U8[bins, bands, 1 if hill else 0]
