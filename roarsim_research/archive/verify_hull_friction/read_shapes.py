import ctypes
import json
import struct
from ctypes import wintypes
from pathlib import Path

kernel = ctypes.WinDLL("kernel32", use_last_error=True)
kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
kernel.OpenProcess.restype = wintypes.HANDLE
kernel.ReadProcessMemory.argtypes = [wintypes.HANDLE, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t)]
kernel.ReadProcessMemory.restype = wintypes.BOOL
path = Path(r"Z:\Users\ericle\reverseROAR\opus_work\verify_hull_friction\memory_capture.json")
capture = json.loads(path.read_text())["memory_read"]
pid = capture["process_id_ephemeral"]
actor = int(capture["actor_pointer_ephemeral"], 16)
handle = kernel.OpenProcess(0x410, False, pid)
if not handle:
    raise OSError(ctypes.get_last_error())
def read(address, size):
    buffer = ctypes.create_string_buffer(size)
    count = ctypes.c_size_t()
    if not kernel.ReadProcessMemory(handle, ctypes.c_void_p(address), buffer, size, ctypes.byref(count)) or count.value != size:
        raise OSError(ctypes.get_last_error(), hex(address))
    return buffer.raw
manager_offset = 40
manager = read(actor + manager_offset, 40)
ptrtable, count, owns = struct.unpack_from("<QHB", manager)
if count < 1 or count > 64:
    raise RuntimeError((hex(ptrtable), count, owns))
if count == 1:
    shape_pointers = [ptrtable]
else:
    shape_pointers = list(struct.unpack("<" + "Q" * count, read(ptrtable, count * 8)))
shapes = []
for shape in shape_pointers:
    first = read(shape, 32)
    scb = read(shape + 40, 216)
    geometry_kind = struct.unpack_from("<I", scb, 112)[0]
    geometry_bytes = scb[112:216]
    geometry_convex_pointer = struct.unpack_from("<Q", scb, 144)[0]
    local_pose = struct.unpack_from("<7f", scb, 72)
    shapes.append({"shape_address": hex(shape), "vtable": hex(struct.unpack_from("<Q", first)[0]), "first_32_hex": first.hex(), "geometry_kind_at_shape_plus_152": geometry_kind, "geometry_union_hex": geometry_bytes.hex(), "convex_mesh_pointer_at_shape_plus_184": hex(geometry_convex_pointer), "local_pose_quaternion_xyzw_position_xyz": list(local_pose), "scb_raw_hex": scb.hex()})
result = {"pid_ephemeral": pid, "actor_address_ephemeral": hex(actor), "shape_manager_layout": "Host x64 UE-pinned PhysX source compile: NpRigidDynamic size 384, NpShapeManager offset 40, manager size 40; PtrTable has inline single-pointer storage when count is 1.", "shape_count": count, "ptrtable_word": hex(ptrtable), "shapes": shapes}
out = Path(r"Z:\Users\ericle\reverseROAR\opus_work\verify_hull_friction\shapes_raw.json")
out.write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
