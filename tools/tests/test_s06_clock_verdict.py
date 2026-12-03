"""s06_clock_sync.verdict: cận delta_sync_isr_us ≤ 250 µs (spec S06 TS-1 sau khóa, 03/12; Liam ở THESIS "Duyệt, áp").

S06 02→03/12 run03 (T2b): phần dư lớn nhất 576,7 µs, delta_sync_isr 591,2 µs, nhưng clock mã 0 vì verdict không xét
phần dư. Bản cũ (ce39209) trả (0, '') cho mọi delta_sync_isr; bản mới trả (3, 'chua_ket_luan') khi vượt 250 µs."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import s06_clock_sync as cs  # noqa: E402


def _s(isr_us, esp_unmatched=0, delta_sync_us=700.0):
    return dict(problem='', n_pairs=200, esp_unmatched=esp_unmatched, pi_unmatched_in_span=0,
                delta_sync_isr_us=isr_us, delta_sync_us=delta_sync_us)


def test_run03_residual_is_inconclusive():
    assert cs.verdict(_s(591.2)) == (3, 'chua_ket_luan')


def test_at_bound_passes():
    assert cs.DELTA_SYNC_ISR_MAX_US == 250.0
    assert cs.verdict(_s(250.0)) == (0, '')
    assert cs.verdict(_s(250.1)) == (3, 'chua_ket_luan')


def test_unmatched_edge_still_fails_first():
    assert cs.verdict(_s(591.2, esp_unmatched=1)) == (1, '')


def test_missing_loop_cal_still_missing_evidence():
    assert cs.verdict(_s(591.2, delta_sync_us=None)) == (3, 'thieu_bang_chung')
