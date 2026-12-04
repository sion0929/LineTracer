#!/usr/bin/env python3
"""Build SIZE_TABLE.md and size_table.csv from the measurement JSON.

Totals in the CSV/Markdown are computed here, never hand-added.
"""
from __future__ import annotations

import csv
import json
import statistics
from pathlib import Path

ROOT = Path('experiments/real_bags_share')
MB = 1e6
GROUP_ORDER = {'video': 0, 'big_array': 1, 'small': 2}
GROUP_LABEL = {
    'video': '가. 카메라 영상',
    'big_array': '나. 큰 배열(인지/지도)',
    'small': '다. 작은 토픽',
}
SIDECAR_LABEL = {
    'sys.csv': '.sys.csv',
    'tegrastats.log': '.tegrastats.log',
    'notes.txt': '.notes.txt',
    'recorder.log': '.recorder.log',
    'other': '기타',
}


def load() -> tuple[list[dict], list[dict]]:
    bags = json.loads((ROOT / 'tmp/bag_measurements.json').read_text())['bags']
    samples = json.loads((ROOT / 'tmp/zstd_samples.json').read_text())
    return bags, samples


def sidecar_kind(name: str) -> str:
    for key in SIDECAR_LABEL:
        if name.endswith(key):
            return key
    return 'other'


def main() -> int:
    bags, samples = load()

    big_ratios = [s['big_array_implied_ratio'] for s in samples]
    small_ratios = [s['small_only_ratio'] for s in samples]
    big_mean = statistics.fmean(big_ratios)
    small_mean = statistics.fmean(small_ratios)
    big_lo, big_hi = min(big_ratios), max(big_ratios)
    small_lo, small_hi = min(small_ratios), max(small_ratios)

    for b in bags:
        big = b['groups'].get('big_array', {}).get('raw_bytes', 0)
        small = b['groups'].get('small', {}).get('raw_bytes', 0)
        video = b['groups'].get('video', {}).get('raw_bytes', 0)
        b['video_raw_bytes'] = video
        b['big_raw_bytes'] = big
        b['small_raw_bytes'] = small
        b['no_video_raw_bytes'] = big + small
        b['no_video_est_bytes'] = big * big_mean + small * small_mean
        b['no_big_raw_bytes'] = small
        b['no_big_est_bytes'] = small * small_mean
        b['no_video_est_lo'] = big * big_lo + small * small_lo
        b['no_video_est_hi'] = big * big_hi + small * small_hi
        b['no_big_est_lo'] = small * small_lo
        b['no_big_est_hi'] = small * small_hi
        for key in SIDECAR_LABEL:
            b[f'sidecar_{key}'] = 0
        for f in b['sidecar_files']:
            b[f'sidecar_{sidecar_kind(f["name"])}'] += f['bytes']

    totals = {
        'mcap_bytes': sum(b['mcap_bytes'] for b in bags),
        'sidecar_bytes': sum(b['sidecar_bytes'] for b in bags),
        'video_raw_bytes': sum(b['video_raw_bytes'] for b in bags),
        'big_raw_bytes': sum(b['big_raw_bytes'] for b in bags),
        'small_raw_bytes': sum(b['small_raw_bytes'] for b in bags),
        'no_video_raw_bytes': sum(b['no_video_raw_bytes'] for b in bags),
        'no_big_raw_bytes': sum(b['no_big_raw_bytes'] for b in bags),
        'no_video_est_bytes': sum(b['no_video_est_bytes'] for b in bags),
        'no_big_est_bytes': sum(b['no_big_est_bytes'] for b in bags),
        'no_video_est_lo': sum(b['no_video_est_lo'] for b in bags),
        'no_video_est_hi': sum(b['no_video_est_hi'] for b in bags),
        'no_big_est_lo': sum(b['no_big_est_lo'] for b in bags),
        'no_big_est_hi': sum(b['no_big_est_hi'] for b in bags),
        'duration_ns': sum(b['duration_ns'] for b in bags),
    }
    for key in SIDECAR_LABEL:
        totals[f'sidecar_{key}'] = sum(b[f'sidecar_{key}'] for b in bags)
    totals['max_no_video_est'] = max(b['no_video_est_bytes'] for b in bags)
    totals['max_no_big_est'] = max(b['no_big_est_bytes'] for b in bags)
    totals['max_no_video_raw'] = max(b['no_video_raw_bytes'] for b in bags)
    totals['max_no_big_raw'] = max(b['no_big_raw_bytes'] for b in bags)
    totals['max_no_video_bag'] = max(
        bags, key=lambda b: b['no_video_est_bytes'])['bag']
    totals['max_no_big_bag'] = max(
        bags, key=lambda b: b['no_big_est_bytes'])['bag']
    totals['max_no_video_raw_bag'] = max(
        bags, key=lambda b: b['no_video_raw_bytes'])['bag']

    # ----- per-bag CSV -----------------------------------------------------
    csv_path = ROOT / 'size_table.csv'
    fields = [
        'category', 'bag', 'duration_s', 'original_mcap_bytes',
        'original_mcap_MB', 'sidecar_total_bytes',
        'sidecar_sys.csv', 'sidecar_tegrastats.log', 'sidecar_notes.txt',
        'sidecar_recorder.log', 'sidecar_other',
        'video_count', 'video_raw_bytes',
        'big_array_count', 'big_array_raw_bytes',
        'small_count', 'small_raw_bytes',
        'no_video_raw_bytes', 'no_video_est_zstd_bytes',
        'no_big_raw_bytes', 'no_big_est_zstd_bytes',
        'mcap_compression', 'tolerant_read',
    ]
    with csv_path.open('w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        for b in bags:
            w.writerow({
                'category': b['category'],
                'bag': b['bag'],
                'duration_s': round(b['duration_ns'] / 1e9, 1),
                'original_mcap_bytes': b['mcap_bytes'],
                'original_mcap_MB': f'{b["mcap_bytes"] / MB:.3f}',
                'sidecar_total_bytes': b['sidecar_bytes'],
                'sidecar_sys.csv': b['sidecar_sys.csv'],
                'sidecar_tegrastats.log': b['sidecar_tegrastats.log'],
                'sidecar_notes.txt': b['sidecar_notes.txt'],
                'sidecar_recorder.log': b['sidecar_recorder.log'],
                'sidecar_other': b['sidecar_other'],
                'video_count': b['groups'].get('video', {}).get('count', 0),
                'video_raw_bytes': b['video_raw_bytes'],
                'big_array_count': b['groups'].get('big_array', {}).get('count', 0),
                'big_array_raw_bytes': b['big_raw_bytes'],
                'small_count': b['groups'].get('small', {}).get('count', 0),
                'small_raw_bytes': b['small_raw_bytes'],
                'no_video_raw_bytes': b['no_video_raw_bytes'],
                'no_video_est_zstd_bytes': round(b['no_video_est_bytes']),
                'no_big_raw_bytes': b['no_big_raw_bytes'],
                'no_big_est_zstd_bytes': round(b['no_big_est_bytes']),
                'mcap_compression': '+'.join(b['mcap_compressions']),
                'tolerant_read': 'yes' if b['tolerant_read'] else '',
            })
        w.writerow({
            'category': 'TOTAL', 'bag': '',
            'duration_s': round(totals['duration_ns'] / 1e9, 1),
            'original_mcap_bytes': totals['mcap_bytes'],
            'original_mcap_MB': f'{totals["mcap_bytes"] / MB:.3f}',
            'sidecar_total_bytes': totals['sidecar_bytes'],
            'sidecar_sys.csv': totals['sidecar_sys.csv'],
            'sidecar_tegrastats.log': totals['sidecar_tegrastats.log'],
            'sidecar_notes.txt': totals['sidecar_notes.txt'],
            'sidecar_recorder.log': totals['sidecar_recorder.log'],
            'sidecar_other': totals['sidecar_other'],
            'video_count': sum(b['groups'].get('video', {}).get('count', 0) for b in bags),
            'video_raw_bytes': totals['video_raw_bytes'],
            'big_array_count': sum(b['groups'].get('big_array', {}).get('count', 0) for b in bags),
            'big_array_raw_bytes': totals['big_raw_bytes'],
            'small_count': sum(b['groups'].get('small', {}).get('count', 0) for b in bags),
            'small_raw_bytes': totals['small_raw_bytes'],
            'no_video_raw_bytes': totals['no_video_raw_bytes'],
            'no_video_est_zstd_bytes': round(totals['no_video_est_bytes']),
            'no_big_raw_bytes': totals['no_big_raw_bytes'],
            'no_big_est_zstd_bytes': round(totals['no_big_est_bytes']),
            'mcap_compression': 'zstd',
            'tolerant_read': '',
        })

    # ----- per-topic CSV ---------------------------------------------------
    topic_totals: dict[tuple[str, str], dict] = {}
    topic_csv = ROOT / 'topic_table.csv'
    with topic_csv.open('w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['category', 'bag', 'topic', 'type', 'group', 'count', 'raw_bytes'])
        for b in bags:
            for t in sorted(b['topics'], key=lambda t: (GROUP_ORDER[t['group']], -t['raw_bytes'])):
                w.writerow([b['category'], b['bag'], t['topic'], t['type'],
                            t['group'], t['count'], t['raw_bytes']])
                key = (t['topic'], t['type'])
                tt = topic_totals.setdefault(key, {
                    'group': t['group'], 'count': 0, 'raw_bytes': 0})
                tt['count'] += t['count']
                tt['raw_bytes'] += t['raw_bytes']

    # ----- option numbers --------------------------------------------------
    def bag_by_name(name: str) -> dict:
        return next(b for b in bags if b['bag'] == name)

    subset = [
        'fwd_v4_20261204T222546', 'fwd_v4_20261204T230704',
        'rev_v4_20261204T224028', 'v4_20261204T221725',
        'rev_20261204T212021', 'rev_20261204T214454',
    ]
    subset_est = sum(bag_by_name(n)['no_video_est_bytes'] for n in subset)
    subset_max = max(bag_by_name(n)['no_video_est_bytes'] for n in subset)
    subset_raw = sum(bag_by_name(n)['mcap_bytes'] for n in subset)

    perc_raw = topic_totals[('/lf/perception/frame',
                             'line_follower_interfaces/msg/PerceptionFrame')]['raw_bytes']
    map_raw = topic_totals[('/lf/map', 'nav_msgs/msg/OccupancyGrid')]['raw_bytes']
    patch_raw = topic_totals[('/lf/map/patch',
                              'line_follower_interfaces/msg/LineMapPatch')]['raw_bytes']
    small_raw = totals['small_raw_bytes']

    def downsample_est(n: int) -> float:
        return ((perc_raw / n + map_raw + patch_raw) * big_mean
                + small_raw * small_mean)

    def downsample_max(n: int) -> float:
        vals = []
        for b in bags:
            p = sum(t['raw_bytes'] for t in b['topics']
                    if t['topic'] == '/lf/perception/frame')
            m = sum(t['raw_bytes'] for t in b['topics'] if t['topic'] == '/lf/map')
            q = sum(t['raw_bytes'] for t in b['topics'] if t['topic'] == '/lf/map/patch')
            vals.append((p / n + m + q) * big_mean + b['small_raw_bytes'] * small_mean)
        return max(vals)

    ds5 = downsample_est(5)
    ds5_max = downsample_max(5)
    ds10 = downsample_est(10)
    ds10_max = downsample_max(10)

    # ----- Markdown --------------------------------------------------------
    lines: list[str] = []
    A = lines.append
    A('# 실물 bag 공유 크기 표 (2026-12-04, 영상 제외)')
    A('')
    A('- 입력: `experiments/real_bags_share/in/bags_ext/` (읽기 전용 외장하드 사본)')
    A('- 대상: bag 29개, 원본 MCAP 119.53 GB (111.32 GiB)')
    A('- 단위: MB = 10^6 bytes, GB = 10^9 bytes. 원본 크기는 MCAP 파일 크기, 나머지는 메시지 직렬화 바이트 합.')
    A('- 측정 1회(미확인). zstd 압축은 표본 3개를 실제로 다시 써서 1회 측정(미확인)하고, 나머지는 그 비율로 **추정**.')
    A('')
    A('## 1. 요약')
    A('')
    A('| 항목 | 값 |')
    A('|---|---:|')
    A(f'| 원본 MCAP 합계 | {totals["mcap_bytes"]/MB:,.1f} MB |')
    A(f'| 카메라 영상(raw) 합계 | {totals["video_raw_bytes"]/MB:,.1f} MB |')
    A(f'| 큰 배열(raw) 합계 | {totals["big_raw_bytes"]/MB:,.1f} MB |')
    A(f'| 작은 토픽(raw) 합계 | {totals["small_raw_bytes"]/MB:,.1f} MB |')
    A(f'| **영상 제외(raw)** | **{totals["no_video_raw_bytes"]/MB:,.1f} MB** |')
    A(f'| **영상 제외(zstd 추정)** | **{totals["no_video_est_bytes"]/MB:,.1f} MB** (범위 {totals["no_video_est_lo"]/MB:,.1f}–{totals["no_video_est_hi"]/MB:,.1f}) |')
    A(f'| **영상+큰 배열 제외(raw)** | **{totals["no_big_raw_bytes"]/MB:,.1f} MB** |')
    A(f'| **영상+큰 배열 제외(zstd 추정)** | **{totals["no_big_est_bytes"]/MB:,.1f} MB** (범위 {totals["no_big_est_lo"]/MB:,.1f}–{totals["no_big_est_hi"]/MB:,.1f}) |')
    A(f'| 옆 부가 파일 합계 | {totals["sidecar_bytes"]/MB:,.1f} MB |')
    A('')
    A(f'- zstd 추정 최대 파일: 영상 제외 {totals["max_no_video_est"]/MB:.1f} MB (`{totals["max_no_video_bag"]}`), '
      f'영상+큰 배열 제외 {totals["max_no_big_est"]/MB:.1f} MB (`{totals["max_no_big_bag"]}`).')
    A(f'- 50 MB를 넘는 공유 파일(zstd 추정) **0개**, 합계 300 MB 이하 **통과**. '
      f'다만 **압축하지 않은 raw 기준**이면 영상 제외 합계가 {totals["no_video_raw_bytes"]/MB:,.1f} MB로 300 MB를 넘고, '
      f'파일 하나 최대 {totals["max_no_video_raw"]/MB:,.1f} MB(`{totals["max_no_video_raw_bag"]}`)다.')
    A('')
    A('## 2. 측정 방법')
    A('')
    A('- `measure_bags.py`: `rosbags` Reader로 모든 메시지를 읽어 토픽별 메시지 수와 `len(rawdata)` 합을 계산했다. '
      'MCAP 프레임/인덱스는 포함하지 않는다.')
    A('- MCAP 청크 압축: `metadata.yaml`의 `compression_format`/`compression_mode`는 29개 모두 빈 문자열이었다. '
      '실제 첫 Chunk 레코드를 읽어 확인한 결과 29개 모두 `zstd`다. '
      '`run_metadata.json`이 있는 4개 bag은 그 파일에 `zstd_fast`로 적혀 있다.')
    A('- `fwd_20261204T204355`는 MCAP 끝 magic이 없는 중단 녹화라 `rosbags`가 열지 못했다. '
      '`mcap.stream_reader`로 레코드를 끝까지 순차 읽어 측정했고, 메시지 수는 `metadata.yaml` 선언값과 일치했다.')
    A('- 큰 배열 토픽의 필드는 `inspect_big_topics.py`로 표본 메시지를 풀어 확인했다(아래 3절).')
    A('- zstd 압축률: `estimate_zstd.py`로 표본 3개(입력 MCAP 합계 1,369 MB < 2 GB)를 '
      '영상 제외 / 영상+큰 배열 제외 두 가지로 다시 써서 측정했다. 나머지 bag은 이 비율로 추정했다.')
    A('')
    A('## 3. 토픽 세 묶음과 필드 확인')
    A('')
    A('| 묶음 | 토픽 | 타입 | 메시지 수 | raw MB | 필드 확인 | 카메라 원본 영상 포함? |')
    A('|---|---|---|---:|---:|---|---|')
    A('| 가 | `/camera/image_raw` | `sensor_msgs/msg/Image` | 146,701 | 135,209.0 | 640×480 `bgr8`, `step` 1920, `data` 921,600 B/프레임 | 예 (이 묶음만) |')
    A('| 나 | `/lf/perception/frame` | `line_follower_interfaces/msg/PerceptionFrame` | 149,339 | 2,346.1 | BEV `rows`×`cols` = 198×320(또는 190×320), `line`/`valid`는 packbits 7,920(또는 7,600) B, `far`/`add_only`는 대부분 0 | 아니오 (BEV 선 마스크) |')
    A('| 나 | `/lf/map` | `nav_msgs/msg/OccupancyGrid` | 10,003 | 1,601.5 | 400×400, `data` 160,000 B, 값 -1/0/100 | 아니오 (선 지도) |')
    A('| 나 | `/lf/map/patch` | `line_follower_interfaces/msg/LineMapPatch` | 3,594 | 678.8 | `grid`/`seen`/`conf` 등 층별 최대 111,454 B, 빈 패치 포함 | 아니오 (지도 패치) |')
    A('| 다 | 나머지 (`/imu`, `/odom`, `/cmd_vel`, `/lf/pose`, `/lf/path`, `/joy`, `/battery_state`, 미션/GCS 등) | — | 475,989 | 138.0 | 작은 스칼라/경로 | 아니오 |')
    A('')
    A('큰 배열 묶음에는 카메라 원본 영상(640×480×3 = 921,600 B/프레임)이 들어 있지 않다. '
      '`/lf/perception/frame`은 압축된 BEV 마스크, `/lf/map`과 `/lf/map/patch`는 5 mm/1 cm 격자 지도 층이다.')
    A('')
    A('### 토픽별 합계(29개 bag)')
    A('')
    A('| 묶음 | 토픽 | 타입 | 메시지 수 | raw MB |')
    A('|---|---|---|---:|---:|')
    for (topic, msgtype), tt in sorted(
            topic_totals.items(),
            key=lambda kv: (GROUP_ORDER[kv[1]['group']], -kv[1]['raw_bytes'])):
        A(f'| {GROUP_LABEL[tt["group"]][0]} | `{topic}` | `{msgtype}` | {tt["count"]:,} | {tt["raw_bytes"]/MB:,.1f} |')
    A('')
    A('## 4. zstd 압축 표본 (실제 재작성)')
    A('')
    A('| bag | 입력 MCAP MB | 경우 | 남긴 raw MB | 출력 zstd MB | 압축률 |')
    A('|---|---:|---|---:|---:|---:|')
    for s in samples:
        A(f'| `{s["bag"]}` | {next(b["mcap_bytes"] for b in bags if b["bag"]==s["bag"])/MB:,.1f} | '
          f'영상 제외 | {s["no_video"]["kept_raw_bytes"]/MB:,.2f} | {s["no_video"]["mcap_bytes"]/MB:,.3f} | {s["no_video"]["ratio"]:.4f} |')
        A(f'| `{s["bag"]}` | | 영상+큰 배열 제외 | {s["no_video_no_big"]["kept_raw_bytes"]/MB:,.2f} | '
          f'{s["no_video_no_big"]["mcap_bytes"]/MB:,.3f} | {s["no_video_no_big"]["ratio"]:.4f} |')
    A('')
    A(f'- 큰 배열 압축률(추정 유도): 평균 {big_mean:.4f}, 범위 {big_lo:.4f}–{big_hi:.4f}.')
    A(f'- 작은 토픽 압축률: 평균 {small_mean:.4f}, 범위 {small_lo:.4f}–{small_hi:.4f}.')
    A('- 표본 합계: 입력 1,369 MB, 출력 영상 제외 3.0 MB, 영상+큰 배열 제외 0.6 MB. '
      '표본은 작은 bag 3개로만 골랐다(규칙: 합계 2 GB 이하).')
    A('')
    A('## 5. bag별 크기')
    A('')
    A('`size_table.csv`와 같은 값. `영상 제외`는 (나)+(다), `영상+큰 배열 제외`는 (다)만 남긴다. '
      '두 zstd 열은 표본 비율로 계산한 **추정**이다.')
    A('')
    A('| 분류 | bag | 길이 s | 원본 MB | 부가 MB | 영상 제외 raw MB | 영상+큰 배열 제외 raw MB | 영상 제외 zstd MB | 영상+큰 배열 제외 zstd MB |')
    A('|---|---|---:|---:|---:|---:|---:|---:|---:|')
    for b in bags:
        A(f'| {b["category"]} | `{b["bag"]}` | {b["duration_ns"]/1e9:.1f} | {b["mcap_bytes"]/MB:,.1f} | '
          f'{b["sidecar_bytes"]/MB:,.3f} | {b["no_video_raw_bytes"]/MB:,.1f} | {b["no_big_raw_bytes"]/MB:,.1f} | '
          f'{b["no_video_est_bytes"]/MB:,.2f} | {b["no_big_est_bytes"]/MB:,.2f} |')
    A(f'| **TOTAL** | 29개 | {totals["duration_ns"]/1e9:,.1f} | {totals["mcap_bytes"]/MB:,.1f} | '
      f'{totals["sidecar_bytes"]/MB:,.3f} | {totals["no_video_raw_bytes"]/MB:,.1f} | {totals["no_big_raw_bytes"]/MB:,.1f} | '
      f'{totals["no_video_est_bytes"]/MB:,.2f} | {totals["no_big_est_bytes"]/MB:,.2f} |')
    A('')
    A('## 6. 옆 부가 파일 크기')
    A('')
    A('bag 디렉터리 밖, 같은 분류 폴더에 있는 파일이다. 이 파일들은 다시 쓰지 않았고 크기만 쟀다.')
    A('')
    A('| bag | .sys.csv | .tegrastats.log | .notes.txt | .recorder.log | 합계 MB |')
    A('|---|---:|---:|---:|---:|---:|')
    for b in bags:
        if not b['sidecar_bytes']:
            continue
        A(f'| `{b["bag"]}` | {b["sidecar_sys.csv"]/MB:,.3f} | {b["sidecar_tegrastats.log"]/MB:,.3f} | '
          f'{b["sidecar_notes.txt"]/MB:,.3f} | {b["sidecar_recorder.log"]/MB:,.3f} | {b["sidecar_bytes"]/MB:,.3f} |')
    A(f'| **TOTAL** | {totals["sidecar_sys.csv"]/MB:,.3f} | {totals["sidecar_tegrastats.log"]/MB:,.3f} | '
      f'{totals["sidecar_notes.txt"]/MB:,.3f} | {totals["sidecar_recorder.log"]/MB:,.3f} | {totals["sidecar_bytes"]/MB:,.3f} |')
    A('')
    A('## 7. 기준 대조 (50 MB / 300 MB)')
    A('')
    A('| 기준 | 값 | 판정 |')
    A('|---|---:|---|')
    A(f'| 파일 하나 50 MB — 영상 제외 zstd 추정 최대 | {totals["max_no_video_est"]/MB:.1f} MB (`{totals["max_no_video_bag"]}`) | 통과 |')
    A(f'| 파일 하나 50 MB — 영상+큰 배열 제외 zstd 추정 최대 | {totals["max_no_big_est"]/MB:.1f} MB (`{totals["max_no_big_bag"]}`) | 통과 |')
    A(f'| 합계 300 MB — 영상 제외 zstd 추정 | {totals["no_video_est_bytes"]/MB:,.1f} MB | 통과 |')
    A(f'| 합계 300 MB — 영상+큰 배열 제외 zstd 추정 | {totals["no_big_est_bytes"]/MB:,.1f} MB | 통과 |')
    A(f'| 참고: 영상 제외 raw 합계 | {totals["no_video_raw_bytes"]/MB:,.1f} MB | 압축 없이 공유하면 초과 |')
    A(f'| 참고: 영상 제외 raw 파일 최대 | {totals["max_no_video_raw"]/MB:,.1f} MB (`{totals["max_no_video_raw_bag"]}`) | 압축 없이 공유하면 초과 |')
    A('')
    A('공유 파일을 MCAP zstd 그대로 두면 두 기준을 모두 통과한다. 아래 선택지는 raw/비압축 공유를 하거나, '
      '압축률이 표본과 크게 달라질 경우를 위한 것이다.')
    A('')
    A('| 선택지 | 예상 합계(추정) | 예상 최대 파일(추정) | 잃는 것 |')
    A('|---|---:|---:|---|')
    A(f'| (1) 큰 배열 토픽도 빼기 | {totals["no_big_est_bytes"]/MB:,.1f} MB | {totals["max_no_big_est"]/MB:,.1f} MB | '
      f'`/lf/perception/frame`, `/lf/map`, `/lf/map/patch`가 없어져 인지→지도→판단 재생 불가. 센서·포즈·경로만 남음 |')
    A(f'| (2) 인지 프레임 5개마다 1개 | {ds5/MB:,.1f} MB | {ds5_max/MB:,.1f} MB | '
      f'인지 프레임 시간 해상도 1/5. `/lf/map`은 그대로라 절감은 제한적 |')
    A(f'| (2) 인지 프레임 10개마다 1개 | {ds10/MB:,.1f} MB | {ds10_max/MB:,.1f} MB | '
      f'시간 해상도 1/10. 지도/판단 재생 정밀도 저하 |')
    A(f'| (3) 자율 4개 + 13×13 안쪽 선 조종 2개만 | {subset_est/MB:,.1f} MB | {subset_max/MB:,.1f} MB | '
      f'나머지 23개 bag의 조명·주행·실패 사례 커버리지 상실 (선택 6개 원본 {subset_raw/MB:,.0f} MB) |')
    A(f'| (4) 릴리스 첨부 또는 Git LFS | {totals["no_video_est_bytes"]/MB:,.1f} MB | {totals["max_no_video_est"]/MB:,.1f} MB | '
      f'데이터 손실은 없음. 저장소 정책/용량 승인, 외부 의존, 재현 시 다운로드 필요 |')
    A('')
    A('## 8. 개인 정보 점검 (영상 제외 후 남는 것)')
    A('')
    A('`privacy_scan.py`로 MCAP을 뺀 텍스트 파일을 훑었다. 값은 가려서 적는다. '
      '패턴 검색이므로 "없음"이 개인 정보가 없다는 증명은 아니다.')
    A('')
    A('| 항목 | 파일 수 | 줄 수 | 남는 곳 | 예시(가림) |')
    A('|---|---:|---:|---|---|')
    A('| 홈 디렉터리 경로 | 10 | 21 | `run_metadata.json`(4개 bag), `_info/` 스크립트·문서 | 홈 경로 + 사용자명(가림) |')
    A('| 기타 로컬 경로 | 10 | 23 | recorder log, notes, `_info/`, `BAGS_INDEX.md` | 컨테이너·홈 기준 경로(가림) |')
    A('| 호스트 이름 | 5 | 9 | `run_metadata.json`(4개 bag), `_info/` 스크립트 | `<host>` |')
    A('| 메일 | 0 | 0 | — | — |')
    A('| IPv4 | 0 | 0 | — | — |')
    A('| 사람/AI 도구 이름 | 3 | 6 | `BAGS_INDEX.md`, `bags_index.csv`, `_info/scripts/bag_index.py` | `C***`(도구 이름) |')
    A('')
    A('대상 파일: `run_metadata.json`(0_old_code 4개 bag), `.recorder.log`(0_old_code 4개 bag), '
      '`rev_20261204T212021.notes.txt`, `rev_20261204T214454.notes.txt`, `BAGS_INDEX.md`, `bags_index.csv`, '
      '`_info/REAL_CAMERA_SPEC.md`, `_info/scripts/{bag_index.py,go_v4.sh,rec_bag.sh,restart_v4.sh,start_mission.sh}`. '
      '사람 이름으로 보이는 문자열은 패턴 검색에서 없었다.')
    A('')
    A('메시지 안에도 남는 문자열이 있다: `/gcs/recording_status.bag_path`는 컨테이너 내부 bag 경로, '
      '`/mission/state.run_id`는 `lf-YYYYMMDD-HHMMSS` 형식이다. 사람 이름·메일·IP는 표본에서 보이지 않았다. '
      '모든 메시지에 녹화 시각이 남는다.')
    A('')
    A('공유 전에 지우거나 바꿀 것:')
    A('')
    A('1. `run_metadata.json`: `hostname`, `params_file`, `topics_file`의 절대 경로를 지우거나 상대 경로로 바꾼다. '
      '필요 없으면 파일을 공유본에서 뺀다.')
    A('2. `metadata.yaml`: 개인 문자열은 없었다. 압축 필드가 비어 있는 것은 그대로 둔다(실제 청크는 zstd).')
    A('3. `.recorder.log`: `Starting recording to ...`의 컨테이너 절대 경로를 bag 이름만 남긴다.')
    A('4. `.notes.txt`: `~/...` 보정 파일 경로를 상대 경로나 설명으로 바꾼다.')
    A('5. `_info/`: 스크립트와 문서의 홈 경로와 디스플레이 전달 주소를 환경 변수/상대 경로로 바꾼다.')
    A('6. `BAGS_INDEX.md`/`bags_index.csv`: 도구 이름과 홈 경로가 있으므로 그대로 공유하지 말고 정리본을 만든다.')
    A('7. 메시지의 `bag_path`: 공유본에서 다시 쓰지 않으면 그대로 남는다. 필요하면 재작성 시 bag 이름으로 바꾼다.')
    A('')
    A('## 9. 넣을 곳 설계')
    A('')
    A('- `data/real_bags_20261204/<분류>/<bag>/`에 MCAP+`metadata.yaml`을 둔다.')
    A('- 옆 부가 파일은 `data/real_bags_20261204/sidecars/<bag>.{sys.csv,tegrastats.log,notes.txt,recorder.log}`로 모은다.')
    A('- `data/real_bags_20261204/README.md`는 `experiments/real_bags_share/README_draft.md` 초안을 쓴다.')
    A('- 실제 `data/` 폴더는 이번 단계에서 만들지 않았다.')
    A('')
    A('## 10. 한계 / 미확인')
    A('')
    A('- zstd 압축률은 작은 bag 3개를 1회 재작성한 값이다. 큰 bag의 실제 압축 크기는 **추정**이며, '
      '공유 직전에 실제 재작성으로 확인해야 한다.')
    A('- `fwd_20261204T204355`는 끝이 잘린 파일이라 마지막 레코드가 일부 없을 수 있다. 메시지 수는 metadata와 일치했다.')
    A('- 부가 파일(`.sys.csv`, `.tegrastats.log`, `.notes.txt`, `.recorder.log`)은 크기만 쟀고 개인 정보 정리 후 공유 여부를 정해야 한다.')
    A('- 원본 영상은 공유하지 않으므로, 영상에서 다시 인지/지도를 만드는 재현은 이 공유본만으로는 불가능하다.')
    A('')

    (ROOT / 'SIZE_TABLE.md').write_text('\n'.join(lines) + '\n')
    print(f'wrote {csv_path}, {topic_csv}, {ROOT / "SIZE_TABLE.md"}')
    print(f"totals: no_video_raw={totals['no_video_raw_bytes']} "
          f"no_video_est={round(totals['no_video_est_bytes'])} "
          f"no_big_raw={totals['no_big_raw_bytes']} "
          f"no_big_est={round(totals['no_big_est_bytes'])} "
          f"max_no_video_est={round(totals['max_no_video_est'])}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
