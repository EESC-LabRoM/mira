"""MLX90640 I²C driver shim — no Blinka/board required.

Provides:
    I2CBus   – busio.I2C-compatible adapter over /dev/i2c-N via ioctl
    find_bus – probe all /dev/i2c-* for the sensor at `addr` (default 0x33)
    read_frame – corrected two-subpage read with caller-supplied emissivity/Tr
"""
import ctypes
import fcntl
import glob

# ── kernel ioctl constants ────────────────────────────────────────────────────
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001


class _Msg(ctypes.Structure):
    _fields_ = [
        ("addr",  ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len",   ctypes.c_uint16),
        ("buf",   ctypes.POINTER(ctypes.c_uint8)),
    ]


class _Data(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(_Msg)), ("nmsgs", ctypes.c_uint32)]


# ── I2C bus adapter ───────────────────────────────────────────────────────────

class I2CBus:
    """Minimal busio.I2C-compatible adapter over /dev/i2c-N."""

    def __init__(self, dev: str = "/dev/i2c-7"):
        self._fd = open(dev, "r+b", buffering=0)

    # busio.I2C lock protocol – sensor driver calls these; always succeed
    def try_lock(self):  return True
    def unlock(self):    pass
    def deinit(self):    self._fd.close()

    def _xfer(self, msgs):
        arr = (_Msg * len(msgs))(*msgs)
        fcntl.ioctl(self._fd, I2C_RDWR, _Data(arr, len(msgs)))

    @staticmethod
    def _ptr(buf, start, end):
        mv  = memoryview(buf)[start:end]
        n   = len(mv)
        cb  = (ctypes.c_uint8 * n).from_buffer(mv) if n else (ctypes.c_uint8 * 1)()
        return cb, n, mv

    def writeto(self, addr, buffer, *, start=0, end=None):
        cb, n, _ = self._ptr(bytearray(buffer), start, end)
        if n == 0:
            return
        self._xfer([_Msg(addr, 0, n, cb)])

    def readfrom_into(self, addr, buffer, *, start=0, end=None):
        cb, n, mv = self._ptr(buffer, start, end)
        self._xfer([_Msg(addr, I2C_M_RD, n, cb)])
        mv[:] = bytes(cb)[:n]

    def writeto_then_readfrom(self, addr, out_buf, in_buf, *,
                              out_start=0, out_end=None,
                              in_start=0,  in_end=None):
        ob, on, _   = self._ptr(bytearray(out_buf), out_start, out_end)
        ib, inn, mv = self._ptr(in_buf, in_start, in_end)
        self._xfer([_Msg(addr, 0, on, ob), _Msg(addr, I2C_M_RD, inn, ib)])
        mv[:] = bytes(ib)[:inn]


# ── bus discovery ─────────────────────────────────────────────────────────────

def find_bus(addr: int = 0x33) -> str:
    """Return the first /dev/i2c-N that ACKs `addr`.

    Bus numbering varies by carrier board (Orin Nano devkit: i2c-7 @400 kHz;
    Leetop 603: i2c-1 @100 kHz); probing avoids hardcoding.
    """
    found = []
    for dev in sorted(glob.glob("/dev/i2c-*"),
                      key=lambda s: int(s.rsplit("-", 1)[1])):
        try:
            bus = I2CBus(dev)
        except OSError:
            continue
        try:
            bus.readfrom_into(addr, bytearray(1))
            found.append(dev)
        except OSError:
            pass
        finally:
            bus.deinit()
    if not found:
        raise RuntimeError(
            f"no MLX90640 found at {addr:#x} on any /dev/i2c-*; "
            "check wiring and `i2cdetect -y -r <bus>`"
        )
    return found[0]


# ── frame read ────────────────────────────────────────────────────────────────

def read_frame(mlx, framebuf: list, emissivity: float = 0.95,
               tr_offset: float = 8.0) -> float:
    """Read one full frame (two chess subpages) with caller-supplied emissivity.

    The upstream getFrame() hardcodes emissivity=0.95 and Tr=Ta-8, which is
    only valid for near-blackbody targets in open air.  Exposing both avoids
    silent errors on reflective or low-emissivity surfaces.

    Returns Ta (ambient temperature, °C).
    """
    raw = [0] * 834
    ta  = float("nan")
    for _ in range(2):
        if mlx._GetFrameData(raw) < 0:
            raise RuntimeError("MLX90640 frame data error")
        ta = mlx._GetTa(raw)
        mlx._CalculateTo(raw, emissivity, ta - tr_offset, framebuf)
    return ta
