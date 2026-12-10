import ctypes as C
import os
import sys
from _ctypes import dlclose
from threading import Lock


class StateShape:
    def __init__(self, value=14695981039346656037):
        self.value = value

    def _feed(self, data):
        h = self.value
        for byte in data:
            h = ((h ^ byte) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
        return StateShape(h)

    def _text(self, text):
        raw = text.encode("utf-8")
        return self.element(len(raw))._feed(raw)

    @classmethod
    def of(cls, name):
        return cls()._text(name)

    def element(self, shape):
        return self._feed(shape.to_bytes(8, "little"))

    count = element

    def field(self, name, shape):
        return self._text(name).element(shape)

    def finish(self):
        return self.value


class TimerPhase(C.Structure):
    _fields_ = [("period_ns", C.c_int64), ("until_next_ns", C.c_int64)]


_Capture = C.CFUNCTYPE(C.c_ssize_t, C.c_void_p, C.POINTER(C.c_uint8), C.c_size_t)
_Timers = C.CFUNCTYPE(C.c_ssize_t, C.c_void_p, C.POINTER(TimerPhase), C.c_size_t)
_Restore = C.CFUNCTYPE(C.c_bool, C.c_void_p, C.POINTER(C.c_uint8), C.c_size_t,
                       C.POINTER(TimerPhase), C.c_size_t)


class _Hooks(C.Structure):
    _fields_ = [("version", C.c_uint32), ("shape", C.c_uint64),
                ("context", C.c_void_p), ("capture", _Capture),
                ("restore", _Restore), ("timers", _Timers)]


_NAMES = ("librmw_cerulion.so", "librmw_cerulion.dylib")
_active = set()


def _candidates():
    yield from _NAMES
    if sys.platform.startswith("linux"):
        try:
            with open("/proc/self/maps", "rb") as mappings:
                seen = set()
                for row in mappings:
                    fields = row.rstrip(b"\n").split(None, 5)
                    if len(fields) == 6:
                        path = os.fsdecode(fields[5])
                        if os.path.basename(path) in _NAMES and path not in seen:
                            seen.add(path)
                            yield path
        except OSError:
            pass
    elif sys.platform == "darwin":
        dyld = C.CDLL(None)
        try:
            dyld._dyld_image_count.restype = C.c_uint32
            dyld._dyld_get_image_name.argtypes = [C.c_uint32]
            dyld._dyld_get_image_name.restype = C.c_char_p
            for index in range(dyld._dyld_image_count()):
                raw = dyld._dyld_get_image_name(index)
                if raw:
                    path = os.fsdecode(raw)
                    if os.path.basename(path) in _NAMES:
                        yield path
        finally:
            dlclose(dyld._handle)
    yield None


def _resolve():
    for path in _candidates():
        try:
            lib = C.CDLL(path, mode=os.RTLD_LAZY | os.RTLD_NOLOAD) if path else C.CDLL(None)
        except OSError:
            continue
        try:
            reg = lib.cerulion_rmw_register_state_hooks
            unreg = lib.cerulion_rmw_unregister_state_hooks
        except AttributeError:
            dlclose(lib._handle)
            continue
        reg.argtypes, reg.restype = [C.c_char_p, C.POINTER(_Hooks)], C.c_bool
        unreg.argtypes, unreg.restype = [C.c_char_p], C.c_bool
        return lib
    return None


class Registration:
    def __init__(self, node, shape, capture, restore, timers=lambda: ()):
        self.node = node.encode("utf-8")
        self._close_lock = Lock()
        self.library = _resolve()
        self.active = False
        if self.library is None:
            return

        @_Capture
        def read(_, out, capacity):
            try:
                data = bytes(capture())
                if out:
                    if len(data) != capacity:
                        return -1
                    C.memmove(out, data, capacity)
                return len(data)
            except BaseException:
                return -1

        @_Timers
        def phases(_, out, capacity):
            try:
                values = list(timers())
                if out:
                    if len(values) != capacity:
                        return -1
                    for i, value in enumerate(values):
                        out[i] = TimerPhase(*value)
                return len(values)
            except BaseException:
                return -1

        @_Restore
        def write(_, payload, size, phases, count):
            try:
                return bool(restore(C.string_at(payload, size),
                                    [(p.period_ns, p.until_next_ns) for p in phases[:count]]))
            except BaseException:
                return False

        self._hooks = _Hooks(1, shape, None, read, write, phases)
        self.active = self.library.cerulion_rmw_register_state_hooks(self.node, C.byref(self._hooks))
        if self.active:
            _active.add(self)
        else:
            self._release()

    def _release(self):
        self._hooks = None
        dlclose(self.library._handle)
        self.library = None

    def close(self):
        with self._close_lock:
            if self.active and self.library.cerulion_rmw_unregister_state_hooks(self.node):
                self.active = False
                _active.discard(self)
                self._release()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
