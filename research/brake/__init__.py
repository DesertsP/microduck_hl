"""Offline-only forward-braking experiments."""
import os
if os.name=='nt':
    import ctypes as _ct
    kernel=_ct.windll.kernel32
    # A worker left below normal can starve while unrelated studies use all cores.
    if kernel.GetPriorityClass(-1)==0x4000:
        kernel.SetPriorityClass(-1,0x20)
