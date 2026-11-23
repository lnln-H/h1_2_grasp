"""Persistent, independently cancellable selector worker."""
import multiprocessing
import os
import signal
import threading
from concurrent.futures import ThreadPoolExecutor


def _run_service(connection):
    # These settings belong only to this spawned process. Set them before
    # importing NumPy/SciPy so IK cannot create a full-machine BLAS pool.
    for name in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
                 'NUMEXPR_NUM_THREADS', 'BLIS_NUM_THREADS'):
        os.environ[name] = '1'
    if hasattr(os, 'nice'):
        os.nice(5)
    from sim_selector_real import warm_selector, close_selector, select_grasp

    executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='grasp-selector-ik')
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise SystemExit

    signal.signal(signal.SIGTERM, stop)
    try:
        # Resource creation, IK and cleanup stay on the same dedicated thread.
        # Waiting here blocks only the service process, never policy inference.
        executor.submit(warm_selector).result()
        connection.send(('ready', None))
        while True:
            request = connection.recv()
            if request is None:
                return
            try:
                connection.send(('result', executor.submit(select_grasp, *request).result()))
            except Exception as error:
                connection.send(('error', f'{type(error).__name__}: {error}'))
    except EOFError:
        pass
    except Exception as error:
        try:
            connection.send(('error', f'Selector initialization failed: {error}'))
        except (BrokenPipeError, OSError):
            pass
    finally:
        if not stopping:
            executor.submit(close_selector, force=True).result()
        # On cancellation the parent reaper kills a still-running service;
        # never wait for a long IK or destroy its model concurrently here.
        executor.shutdown(wait=False, cancel_futures=True)
        connection.close()


def _reap(process):
    process.join(timeout=1.0)
    if process.is_alive():
        process.kill()
        process.join()


class SelectorFuture:
    def __init__(self, pool):
        self.pool = pool
        self.value = None
        self.finished = False
        self.cancelled = False

    def done(self):
        if self.finished or self.cancelled:
            return True
        try:
            while self.pool.reader.poll():
                kind, value = self.pool.reader.recv()
                if kind == 'ready':
                    self.pool.ready = True
                    continue
                self.finished, self.value = True, (kind, value)
                return True
        except (EOFError, OSError):
            self.finished, self.value = True, ('error', 'Selector process closed unexpectedly')
            return True
        if not self.pool.process.is_alive():
            self.finished, self.value = True, ('error', 'Selector process exited without a result')
        return self.finished

    def result(self):
        if self.cancelled:
            raise RuntimeError('Grasp selection was cancelled')
        if not self.done():
            raise RuntimeError('Grasp selection is still running')
        kind, value = self.value
        if kind != 'result':
            raise RuntimeError(value)
        return value

    def cancel(self):
        if not self.cancelled:
            self.cancelled = True
            self.pool.close()


class SelectorPool:
    def __init__(self, *, _service=_run_service):
        self.process = None
        self.reader = None
        self.ready = False
        self.startup_error = None
        self._service = _service

    def start(self):
        if self.process is not None and self.process.is_alive():
            return
        context = multiprocessing.get_context('spawn')
        if self.reader is not None:
            self.reader.close()
        self.ready = False
        self.startup_error = None
        self.reader, child = context.Pipe()
        self.process = context.Process(target=self._service, args=(child,), daemon=True)
        self.process.start()
        child.close()

    def submit(self, function, *args):
        self.start()
        self.reader.send(args)
        return SelectorFuture(self)

    def poll_startup(self):
        """Poll only while there is no pending selection request."""
        if self.ready:
            return 'ready', None
        if self.startup_error is not None:
            return 'error', self.startup_error
        if self.reader is None:
            return 'idle', None
        try:
            if self.reader.poll():
                kind, value = self.reader.recv()
                if kind == 'ready':
                    self.ready = True
                    return 'ready', None
                self.startup_error = str(value)
                return 'error', self.startup_error
            if not self.process.is_alive():
                self.startup_error = 'Selector process exited during initialization'
                return 'error', self.startup_error
        except (EOFError, OSError):
            self.startup_error = 'Selector process closed during initialization'
            return 'error', self.startup_error
        return 'initializing', None

    def close(self):
        process, self.process = self.process, None
        reader, self.reader = self.reader, None
        self.ready = False
        self.startup_error = None
        if process is not None:
            if process.is_alive():
                process.terminate()
            if reader is not None:
                reader.close()
            threading.Thread(target=_reap, args=(process,), daemon=True).start()
