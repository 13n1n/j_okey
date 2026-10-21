"""PyMemoized with a lock: thread-safe memoized singletons."""
import threading

from pysingleton import PyMemoized


class PyMemoizedSafe(PyMemoized):
    """Concurrent first calls construct exactly one instance; everything
    else (memo key = first ctor arg, storage, weakref option) inherited."""

    _lock = threading.Lock()  # one lock for all PyMemoizedSafe classes

    def __call__(cls, memoized_key, *args, **kwargs):
        with PyMemoizedSafe._lock:
            return super().__call__(memoized_key, *args, **kwargs)
