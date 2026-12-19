"""Python interface to HierarchyBuilder. Keep the native library beside this file."""

import ctypes as c
import sys
from pathlib import Path
from typing import NamedTuple


class Joint(NamedTuple):
    name: str
    parent: str
    child: str
    is_loop: bool


class Hierarchy(NamedTuple):
    root: str
    joints: tuple


class Result(NamedTuple):
    hierarchies: tuple
    disconnected: tuple


def _load():
    filename = "HierarchyBuilder.dll" if sys.platform == "win32" else "libHierarchyBuilder.so"
    dll = c.CDLL(str(Path(__file__).resolve().with_name(filename)))
    handle, string, index, status = c.c_void_p, c.c_char_p, c.c_uint32, c.c_int32

    def bind(name, result, *args):
        fn = getattr(dll, "hb_" + name)
        fn.restype = result
        fn.argtypes = args

    bind("create", handle)
    bind("release", None, handle)
    bind("reset", None, handle)
    bind("addRigidBody", status, handle, string)
    bind("addJoint", status, handle, string, string, string)
    bind("build", status, handle, c.POINTER(index))
    bind("getDisconnectedRigidBodyCount", index, handle)
    bind("getDisconnectedRigidBody", string, handle, index)
    bind("getHierarchyRoot", handle, handle, index)
    bind("linkBody", string, handle)
    bind("linkChildCount", index, handle)
    bind("linkChild", handle, handle, index)
    bind("linkJoint", string, handle, index, c.POINTER(string),
         c.POINTER(string), c.POINTER(status))
    return dll


_lib = _load()


def _encode(name):
    if not isinstance(name, str):
        raise TypeError("Expected a string")
    if "\x00" in name:
        raise ValueError("Names cannot contain an embedded null")
    return name.encode("utf-8")


def _hierarchy(root):
    joints = []
    stack = [(root, 0)]
    while stack:
        link, i = stack.pop()
        if i == _lib.hb_linkChildCount(link):
            continue
        parent, child, loop = c.c_char_p(), c.c_char_p(), c.c_int32()
        name = _lib.hb_linkJoint(link, i, c.byref(parent), c.byref(child), c.byref(loop))
        joints.append(Joint(name.decode(), parent.value.decode(), child.value.decode(), bool(loop)))
        stack.append((link, i + 1))
        if not loop.value:
            stack.append((_lib.hb_linkChild(link, i), 0))
    return Hierarchy(_lib.hb_linkBody(root).decode(), tuple(joints))


class HierarchyBuilder:
    """Use one builder per thread. Prefer a with block for deterministic release."""

    _handle = None

    def __init__(self):
        self._handle = _lib.hb_create()
        if not self._handle:
            raise MemoryError("Could not create HierarchyBuilder")

    def __enter__(self):
        self._open()
        return self

    def __exit__(self, *args):
        self.close()

    def __del__(self):
        self.close()

    def __reduce_ex__(self, protocol):
        raise TypeError("A native builder cannot be copied or pickled")

    def _open(self):
        if not self._handle:
            raise RuntimeError("HierarchyBuilder is closed")
        return self._handle

    def close(self):
        if self._handle:
            handle, self._handle = self._handle, None
            _lib.hb_release(handle)

    def reset(self):
        _lib.hb_reset(self._open())

    def _check(self, status):
        if status < 0:
            self.close()
            raise RuntimeError("Native operation failed, builder closed")
        return bool(status)

    def add_rigid_body(self, name):
        return self._check(_lib.hb_addRigidBody(self._open(), _encode(name)))

    def add_joint(self, name, body0, body1):
        return self._check(_lib.hb_addJoint(self._open(), _encode(name),
                                           _encode(body0), _encode(body1)))

    def build(self):
        """Return a snapshot independent of the lifetime of the native links."""
        handle = self._open()
        count = c.c_uint32()
        if not self._check(_lib.hb_build(handle, c.byref(count))):
            raise RuntimeError("Invalid builder")
        trees = tuple(_hierarchy(_lib.hb_getHierarchyRoot(handle, i))
                      for i in range(count.value))
        isolated = tuple(_lib.hb_getDisconnectedRigidBody(handle, i).decode()
                         for i in range(_lib.hb_getDisconnectedRigidBodyCount(handle)))
        return Result(trees, isolated)
