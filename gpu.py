# SPDX-License-Identifier: AGPL-3.0-or-later
"""Small synchronous OpenCL 1.2 wrapper. Uses the Windows graphics driver."""
import ctypes as c
from contextlib import ExitStack, contextmanager
from pathlib import Path
import numpy as np

P, I, U, S = c.c_void_p, c.c_int, c.c_uint, c.c_size_t
ref = c.byref


def check(code):
    if code:
        raise RuntimeError(f"OpenCL error {code}")


class GPU(ExitStack):
    def __init__(self):
        super().__init__()
        self.cl = c.WinDLL("OpenCL.dll")
        for name in ("Context", "CommandQueue", "ProgramWithSource", "Kernel", "Buffer"):
            getattr(self.cl, "clCreate" + name).restype = P

    def create(self, kind, *args):
        err = I()
        obj = P(getattr(self.cl, "clCreate" + kind)(*args, ref(err)))
        check(err.value)
        release = {"ProgramWithSource": "Program", "Buffer": "MemObject"}.get(kind, kind)
        self.callback(getattr(self.cl, "clRelease" + release), obj)
        return obj

    def setup(self, source_file="surface.cl"):
        cl = self.cl
        ids, count = (P * 32)(), U()
        check(cl.clGetPlatformIDs(32, ids, ref(count)))
        choices = []
        for platform in ids[:count.value]:
            devices = (P * 32)()
            if cl.clGetDeviceIDs(P(platform), c.c_uint64(4), 32, devices, ref(count)):
                continue
            for ptr in devices[:count.value]:
                buf = c.create_string_buffer(512)
                check(cl.clGetDeviceInfo(P(ptr), 0x102b, S(len(buf)), buf, None))
                choices.append((buf.value.decode(), P(ptr)))
        if not choices:
            raise RuntimeError("No OpenCL GPU available. Check the display driver.")
        self.name, device = max(choices, key=lambda x: 'B580' in x[0])
        self.ctx = self.create("Context", None, 1, ref(device), None, None)
        self.queue = self.create("CommandQueue", self.ctx, device, c.c_uint64(0))
        source = c.c_char_p(Path(__file__).with_name(source_file).read_bytes())
        self.program = self.create("ProgramWithSource", self.ctx, 1, ref(source), None)
        if cl.clBuildProgram(self.program, 1, ref(device), b"-cl-std=CL1.2", None, None):
            log = c.create_string_buffer(32768)
            cl.clGetProgramBuildInfo(self.program, device, 0x1183, S(len(log)), log, None)
            raise RuntimeError(log.value.decode(errors='replace'))
        self.kernels = {}

    def buffer(self, n, zero=False):
        obj = self.create("Buffer", self.ctx, c.c_uint64(1), S(n), None)
        if zero:
            check(self.cl.clEnqueueFillBuffer(self.queue, obj, ref(I(0)), S(4), S(0), S(n), 0, None, None))
        return obj

    @contextmanager
    def upload(self, array):
        """Make an immutable input for one synchronous kernel invocation."""
        if not array.flags.c_contiguous or not array.nbytes:
            raise ValueError("Upload needs a nonempty contiguous array")
        error = I()
        # CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, as in the desktop engine.
        obj = P(self.cl.clCreateBuffer(self.ctx, c.c_uint64(4 | 32), S(array.nbytes),
                                       P(array.ctypes.data), ref(error)))
        check(error.value)
        try:
            yield obj
        finally:
            check(self.cl.clReleaseMemObject(obj))

    def transfer(self, obj, array, read=False):
        assert array.flags.c_contiguous
        op = self.cl.clEnqueueReadBuffer if read else self.cl.clEnqueueWriteBuffer
        check(op(self.queue, obj, 1, S(0), S(array.nbytes), P(array.ctypes.data), 0, None, None))

    def run(self, name, n, *args):
        if name not in self.kernels:
            self.kernels[name] = self.create("Kernel", self.program, name.encode())
        kernel = self.kernels[name]
        for i, v in enumerate(args):
            if isinstance(v, np.ndarray):
                size, data = v.nbytes, P(v.ctypes.data)
            else:
                size, data = c.sizeof(v), ref(v)
            check(self.cl.clSetKernelArg(kernel, i, S(size), data))
        check(self.cl.clEnqueueNDRangeKernel(self.queue, kernel, 1, None, ref(S(n)), None, 0, None, None))
        check(self.cl.clFinish(self.queue))
