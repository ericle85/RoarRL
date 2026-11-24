import ctypes
import json
import struct
from ctypes import wintypes
from pathlib import Path

folder = Path(r'Z:\Users\ericle\reverseROAR\opus_work\friction_behavior')
capture = json.loads((folder / 'memory_capture.json').read_text(encoding='utf-8'))
kernel = ctypes.WinDLL('kernel32', use_last_error=True)
kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
kernel.OpenProcess.restype = wintypes.HANDLE
kernel.ReadProcessMemory.argtypes = [wintypes.HANDLE, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t)]
kernel.ReadProcessMemory.restype = wintypes.BOOL
handle = kernel.OpenProcess(0x410, False, capture['memory_read']['process_id_ephemeral'])
if not handle:
    raise OSError(ctypes.get_last_error())

def read(address, size):
    buffer = ctypes.create_string_buffer(size)
    count = ctypes.c_size_t()
    if not kernel.ReadProcessMemory(handle, ctypes.c_void_p(address), buffer, size, ctypes.byref(count)) or count.value != size:
        raise OSError(ctypes.get_last_error(), hex(address))
    return buffer.raw

vehicle = int(capture['memory_read']['vehicle_address_ephemeral'], 16)
dynamic = struct.unpack('<Q', read(vehicle + 112, 8))[0]
block = read(dynamic, 544)
if block != read(dynamic, 544):
    raise RuntimeError('Wheel dynamic state changed while paused')
result = {'frame': capture['tick']['snapshot_frame'], 'wheels4_dynamic_pointer_ephemeral': hex(dynamic),
          'cached_friction_multipliers': list(struct.unpack_from('<4f', block, 160)),
          'cached_hit_distances_cm': list(struct.unpack_from('<4f', block, 176)),
          'cached_hit_counts': list(struct.unpack_from('<4H', block, 192)),
          'cached_query_types': list(struct.unpack_from('<4H', block, 200)),
          'cached_hit_planes': [list(struct.unpack_from('<4f', block, 96 + i * 16)) for i in range(4)],
          'dynamic_offsets': 'mWheels4DynData vehicle+0x70; cached query data +96, friction +64, distances +80, counts +96',
          'dynamic_read_twice_identical': True}
(folder / 'cached_friction.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
print(json.dumps(result, indent=2), flush=True)
