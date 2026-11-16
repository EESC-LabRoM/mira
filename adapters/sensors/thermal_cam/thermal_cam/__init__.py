"""thermal_cam package.

Injects minimal stubs for adafruit_bus_device and busio into sys.modules before
the vendored _adafruit_mlx90640 submodule is imported, so no system pip install
is required for either Adafruit library.
"""
import sys
import types


class _I2CDevice:
    """Thin wrapper that delegates to the busio.I2C-compatible I2CBus shim."""
    def __init__(self, i2c, addr): self._i2c, self._addr = i2c, addr
    def __enter__(self): self._i2c.try_lock(); return self
    def __exit__(self, *a): self._i2c.unlock()
    def write(self, buf, **kw): self._i2c.writeto(self._addr, buf, **kw)
    def write_then_readinto(self, out_buf, in_buf, **kw):
        self._i2c.writeto_then_readfrom(self._addr, out_buf, in_buf, **kw)


if "adafruit_bus_device" not in sys.modules:
    _pkg = types.ModuleType("adafruit_bus_device")
    _dev = types.ModuleType("adafruit_bus_device.i2c_device")
    _dev.I2CDevice = _I2CDevice
    _pkg.i2c_device = _dev
    sys.modules["adafruit_bus_device"] = _pkg
    sys.modules["adafruit_bus_device.i2c_device"] = _dev

if "busio" not in sys.modules:
    # adafruit_mlx90640 does `try: from busio import I2C` for type annotations;
    # without this stub the name is undefined and class definition raises NameError.
    _busio = types.ModuleType("busio")
    _busio.I2C = type  # placeholder — only used in annotations, never at runtime
    sys.modules["busio"] = _busio
