"""Ordered S03 process jobs. Spawned interpreters inherit the BLAS settings before imports."""
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack, contextmanager, redirect_stdout
from itertools import cycle, islice
import io
import multiprocessing
import os
import platform
import sys

THREAD_ENV = dict.fromkeys(('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
                            'NUMEXPR_NUM_THREADS'), '1')
DEFAULT_JOBS = 1


def machine_info(jobs):
    import numpy
    with redirect_stdout(io.StringIO()) as runtime:
        numpy.show_runtime()
    cpu = platform.processor() or platform.machine()
    if os.name == 'nt':
        import winreg
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                            r'HARDWARE\DESCRIPTION\System\CentralProcessor\0') as key:
            cpu = winreg.QueryValueEx(key, 'ProcessorNameString')[0].strip()
    return dict(cpu=cpu, logical_threads=os.cpu_count(), python=sys.version, numpy=numpy.__version__,
                numpy_runtime=runtime.getvalue(), NPY_DISABLE_CPU_FEATURES=os.getenv('NPY_DISABLE_CPU_FEATURES'),
                jobs=jobs)


@contextmanager
def pool(jobs, initializer=None, initargs=()):
    """Bound pending logs by the worker count. Windows limits each executor to 61 children."""
    saved = {k: os.getenv(k) for k in THREAD_ENV}
    os.environ.update(THREAD_ENV)
    try:
        with ExitStack() as stack:
            pools = []
            for offset in range(0, jobs, 61):
                pools.append(stack.enter_context(ProcessPoolExecutor(
                    max_workers=min(61, jobs - offset), mp_context=multiprocessing.get_context('spawn'),
                    initializer=initializer, initargs=initargs)))

            def ordered(fn, items, stats=None):
                work = iter(items)
                executors = cycle(pools)
                pending = deque(next(executors).submit(fn, item) for item in islice(work, jobs))
                try:
                    while pending:
                        yield pending.popleft().result()
                        for item in work:
                            pending.append(next(executors).submit(fn, item))
                            break
                finally:
                    # X5S-7 (S03 v8.10 4, 7): on a stop the tasks already handed to a worker are waited
                    # for and counted (they cost machine time), the others are cancelled
                    for future in pending:
                        if not future.cancel():
                            # X5V3-6: only a task that returned a result ran; a future that failed (e.g. a
                            # broken pool before the task started) is counted apart, never as a run
                            try:
                                future.result()
                                key = 'ran_not_received'
                            except Exception:       # noqa: BLE001 (only counted, never recorded)
                                key = 'failed_not_received'
                            if stats is not None:
                                stats[key] = stats.get(key, 0) + 1

            yield ordered
    finally:
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


def redirect_worker(diag):
    # This initializer runs once per child. sys.stdout holds the stream until process exit.
    stream = open(os.path.join(diag, f'worker-{os.getpid()}.log'), 'a', encoding='utf-8')
    for fd in (1, 2):
        os.dup2(stream.fileno(), fd)
    sys.stdout = sys.stderr = stream


def init_sim(dll, diag=None):
    if diag:
        redirect_worker(diag)
    import s03_doe as s3
    global firmware, path
    firmware, path = s3.fwsim.FirmwareSim(dll), s3.o1.Path8()


def simulate(task):
    import s03_doe as s3
    key, ctrl, gains, v, mu = task
    return key, s3.safe_run(firmware, path, ctrl, gains, v, mu)


def run_batch(tasks, jobs, dll, fw, path, diag=None, stats=None):
    """Sort by run identifier before evaluation and yield in that order for every worker count.
    stats (dict): ran_not_received counts the runs a worker made that were not taken when the caller
    stopped (X5S-7); close the generator (contextlib.closing) so the count is final before it is read."""
    import s03_doe as s3
    tasks = sorted(tasks, key=lambda task: task[0])
    if jobs == 1:
        for key, ctrl, gains, v, mu in tasks:
            yield key, s3.safe_run(fw, path, ctrl, gains, v, mu)
    else:
        with pool(jobs, init_sim, (dll, diag)) as ordered:
            yield from ordered(simulate, tasks, stats)
