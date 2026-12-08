"""S06 4f (CODE_S06 p12, Liam 05/12 'Duyệt sửa'): the trajectory process leaves with os._exit(0) once the
publisher returned (run_hil._traj_process / _traj_exit), so the usual multiprocessing exit does not run while
the 1 kHz plant loop is still going; an error in the publisher still raises."""
import logging
import multiprocessing as mp
import os
import sys

import pytest

import run_hil


class _Exit(Exception):
    pass


def test_traj_process_runs_then_exits(monkeypatch):
    calls = []
    monkeypatch.setattr(run_hil, '_run_traj', lambda *a: calls.append(('run', a)))
    monkeypatch.setattr(run_hil, '_traj_exit', lambda: calls.append(('exit',)))
    run_hil._traj_process(1, 2, 3)
    assert calls == [('run', (1, 2, 3)), ('exit',)]


def test_traj_process_error_does_not_exit_zero(monkeypatch):
    calls = []

    def boom(*a):
        raise RuntimeError('publisher failed')

    monkeypatch.setattr(run_hil, '_run_traj', boom)
    monkeypatch.setattr(run_hil, '_traj_exit', lambda: calls.append('exit'))
    with pytest.raises(RuntimeError):
        run_hil._traj_process()
    assert calls == []


def test_traj_exit_flushes_then_exit_code_0(monkeypatch):
    order = []

    def fake_exit(code):
        order.append(('_exit', code))
        raise _Exit()

    monkeypatch.setattr(logging, 'shutdown', lambda: order.append('logging'))
    monkeypatch.setattr(os, '_exit', fake_exit)
    with pytest.raises(_Exit):
        run_hil._traj_exit()
    assert order == ['logging', ('_exit', 0)]


def test_traj_exit_survives_a_broken_stream(monkeypatch):
    class Broken:
        def flush(self):
            raise OSError('gone')

    monkeypatch.setattr(sys, 'stdout', Broken())
    monkeypatch.setattr(logging, 'shutdown', lambda: None)
    monkeypatch.setattr(os, '_exit', lambda code: (_ for _ in ()).throw(_Exit(code)))
    with pytest.raises(_Exit) as e:
        run_hil._traj_exit()
    assert e.value.args == (0,)


@pytest.mark.skipif(not hasattr(os, 'sched_setaffinity') or os.cpu_count() < 3,
                    reason='_run_traj pins itself to core 2 (Linux, >= 3 cores)')
def test_real_process_exit_code_0():
    """The real target in a real process: a short simulated trajectory, exit code 0 as the run owner expects."""
    from trajectory_pub import TrajectorySpec
    ref = mp.Array('d', 4)
    p = mp.Process(target=run_hil._traj_process,
                   args=(TrajectorySpec(kind='line', v=0.1, duration=0.1), '/dev/null', True, ref, False, None))
    p.start()
    p.join(10)
    assert p.exitcode == 0
    assert ref[3] > 0                                   # it did publish
