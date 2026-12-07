# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Complete rclpy futures from native TF notifications."""

import atexit
import threading
import weakref

from rclpy.task import Future

from . import _native


class TransformFuture(Future):
    """Serialize cancellation and completion from different Python threads."""

    def __init__(self):
        super().__init__()
        self._resolution_lock = threading.RLock()
        self._cleanup = None

    def _release_request(self):
        cleanup, self._cleanup = self._cleanup, None
        if cleanup is not None:
            cleanup()

    def cancel(self):
        with self._resolution_lock:
            self._release_request()
            return super().cancel()

    def set_result(self, result):
        with self._resolution_lock:
            if not self.done() and not self.cancelled():
                self._release_request()
                super().set_result(result)

    def set_exception(self, exception):
        with self._resolution_lock:
            if not self.done() and not self.cancelled():
                self._release_request()
                super().set_exception(exception)


class Dispatcher:
    def __init__(self):
        self.queue = _native.WaitQueue()
        self.pending = {}
        self.lock = threading.Lock()
        self.closed = False
        self.thread = threading.Thread(target=self.run, name='shared_tf_future', daemon=True)
        self.thread.start()

    def submit(self, future, native, args, full):
        # Keep the worker from consuming an immediate notification before registration.
        with self.lock:
            if self.closed:
                raise RuntimeError('TF future dispatcher has stopped')
            watch = self.queue.watch_full if full else self.queue.watch
            request = watch(native, *args)
            identifier = request.id
            reference = weakref.ref(future, lambda _: self.discard(identifier))
            self.pending[identifier] = (reference, request)
            # Native cleanup runs immediately even when rclpy queues user callbacks.
            future._cleanup = lambda: self.discard(identifier)

    def discard(self, identifier):
        with self.lock:
            entry = self.pending.pop(identifier, None)
        if entry is not None:
            entry[1].cancel()

    def complete(self, identifier):
        with self.lock:
            entry = self.pending.pop(identifier, None)
        if entry is None:
            return
        reference, request = entry
        try:
            future = reference()
            if future is not None and not future.cancelled():
                try:
                    result = request.result()
                except Exception as error:
                    future.set_exception(error)
                else:
                    future.set_result(result)
        finally:
            request.cancel()

    def run(self):
        while True:
            identifiers = self.queue.wait()
            with self.lock:
                if self.closed:
                    return
            for identifier in identifiers:
                self.complete(identifier)

    def close(self):
        with self.lock:
            self.closed = True
            entries = list(self.pending.values())
            self.pending.clear()
        self.queue.close()
        for reference, request in entries:
            request.cancel()
            future = reference()
            if future is not None:
                future.cancel()
        if self.thread is not threading.current_thread():
            self.thread.join()


_dispatcher = None
_lock = threading.Lock()
_finalizing = False


def submit(native, args, full=False):
    global _dispatcher
    future = TransformFuture()
    with _lock:
        if _finalizing:
            raise RuntimeError('Python is shutting down')
        if _dispatcher is None:
            _dispatcher = Dispatcher()
        _dispatcher.submit(future, native, args, full)
    return future


def _shutdown(final=False):
    global _dispatcher, _finalizing
    with _lock:
        dispatcher, _dispatcher = _dispatcher, None
        _finalizing = final
    if dispatcher is not None:
        dispatcher.close()


atexit.register(_shutdown, final=True)
