import ctypes
import json
import struct
import time
from ctypes import wintypes
from pathlib import Path

kernel = ctypes.WinDLL("kernel32", use_last_error=True)


class ProcessEntry(ctypes.Structure):
    _fields_ = [("size", wintypes.DWORD), ("usage", wintypes.DWORD), ("pid", wintypes.DWORD), ("heap", ctypes.c_size_t), ("module", wintypes.DWORD), ("threads", wintypes.DWORD), ("parent", wintypes.DWORD), ("priority", wintypes.LONG), ("flags", wintypes.DWORD), ("name", wintypes.WCHAR * 260)]


class MemoryInfo(ctypes.Structure):
    _fields_ = [("base", ctypes.c_void_p), ("allocation", ctypes.c_void_p), ("allocation_protection", wintypes.DWORD), ("partition", wintypes.WORD), ("size", ctypes.c_size_t), ("state", wintypes.DWORD), ("protection", wintypes.DWORD), ("kind", wintypes.DWORD)]


kernel.CreateToolhelp32Snapshot.argtypes = [wintypes.DWORD, wintypes.DWORD]
kernel.CreateToolhelp32Snapshot.restype = wintypes.HANDLE
kernel.Process32FirstW.argtypes = [wintypes.HANDLE, ctypes.POINTER(ProcessEntry)]
kernel.Process32NextW.argtypes = [wintypes.HANDLE, ctypes.POINTER(ProcessEntry)]
kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
kernel.OpenProcess.restype = wintypes.HANDLE
kernel.ReadProcessMemory.argtypes = [wintypes.HANDLE, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t)]
kernel.ReadProcessMemory.restype = wintypes.BOOL
kernel.VirtualQueryEx.argtypes = [wintypes.HANDLE, ctypes.c_void_p, ctypes.POINTER(MemoryInfo), ctypes.c_size_t]
kernel.VirtualQueryEx.restype = ctypes.c_size_t

snapshot = kernel.CreateToolhelp32Snapshot(2, 0)
entry = ProcessEntry()
entry.size = ctypes.sizeof(entry)
pids = []
valid = kernel.Process32FirstW(snapshot, ctypes.byref(entry))
while valid:
    if entry.name.lower() == "carlaue4.exe":
        pids.append(entry.pid)
    valid = kernel.Process32NextW(snapshot, ctypes.byref(entry))
if len(pids) != 1:
    raise RuntimeError("Expected one isolated CarlaUE4 process, found %r" % pids)
pid = pids[0]
handle = kernel.OpenProcess(0x410, False, pid)
if not handle:
    raise OSError(ctypes.get_last_error())


def read(address, size):
    buffer = ctypes.create_string_buffer(size)
    count = ctypes.c_size_t()
    if not kernel.ReadProcessMemory(handle, ctypes.c_void_p(address), buffer, size, ctypes.byref(count)) or count.value != size:
        raise OSError(ctypes.get_last_error(), hex(address))
    return buffer.raw


needle = struct.pack("<Q", 0x1483704C0)
address = 0
hits = []
while address < 0x7FFFFFFFFFFF:
    info = MemoryInfo()
    if not kernel.VirtualQueryEx(handle, ctypes.c_void_p(address), ctypes.byref(info), ctypes.sizeof(info)):
        break
    base = info.base or 0
    size = info.size
    address = base + size
    if size == 0 or info.state != 0x1000 or info.protection & 0x100 or info.protection & 0xFF not in (4, 8, 0x40, 0x80) or size > 512 * 1024 * 1024:
        continue
    for offset in range(0, size, 4 * 1024 * 1024):
        length = min(4 * 1024 * 1024, size - offset)
        buffer = ctypes.create_string_buffer(length)
        count = ctypes.c_size_t()
        if kernel.ReadProcessMemory(handle, ctypes.c_void_p(base + offset), buffer, length, ctypes.byref(count)):
            raw = buffer.raw[:count.value]
            index = raw.find(needle)
            while index >= 0:
                candidate = base + offset + index
                if index + 180 < len(raw) and raw[index + 173] == 0 and struct.unpack_from("<Q", raw, index + 160)[0] != 0:
                    hits.append(candidate)
                index = raw.find(needle, index + 1)
if len(hits) != 1:
    raise RuntimeError("Expected one PDB-identified vehicle candidate, found %r" % [hex(value) for value in hits])

vehicle = hits[0]
vehicle_data = read(vehicle, 192)
actor_pointer = struct.unpack_from("<Q", vehicle_data, 160)[0]
wheel4 = struct.unpack("<Q", read(vehicle + 48, 8))[0]
memory_data = read(wheel4, 944)
if struct.unpack_from("<Q", vehicle_data)[0] != 0x1483704C0 or len(memory_data) != 944:
    raise RuntimeError("Vehicle candidate layout check failed")
wheel_names = ["front_left", "front_right", "rear_left", "rear_right"]
wheels = []
tires = []
centers = []
suspensions = []
for index, name in enumerate(wheel_names):
    suspension = struct.unpack_from("<12f", memory_data, index * 48)
    wheel = struct.unpack_from("<11f", memory_data, 192 + index * 48)
    tire = memory_data[384 + index * 64:384 + (index + 1) * 64]
    tire_values = struct.unpack_from("<4f", tire)
    center = struct.unpack_from("<3f", memory_data, 784 + index * 12)
    wheels.append({"wheel": name, "radius_cm": wheel[0], "width_cm": wheel[1], "mass_kg": wheel[2], "moi_kg_cm2": wheel[3], "damping_physx": wheel[4], "brake_torque_kg_cm2_s2": wheel[5], "handbrake_torque_kg_cm2_s2": wheel[6], "max_steer_rad": wheel[7]})
    tires.append({"wheel": name, "lat_stiff_max_load": tire_values[0], "lat_stiff_value": tire_values[1], "long_stiff_value": tire_values[2], "camber_stiff_value": tire_values[3], "friction_vs_slip_graph": [list(struct.unpack_from("<2f", tire, 16 + point * 8)) for point in range(3)], "tire_type": struct.unpack_from("<I", tire, 40)[0]})
    centers.append({"wheel": name, "offset_from_com_cm_xyz": list(center)})
    suspensions.append({"wheel": name, "spring_strength_kg_s2": suspension[0], "spring_damper_rate_kg_s": suspension[1], "max_compression_cm": suspension[2], "max_droop_cm": suspension[3], "sprung_mass_kg": suspension[4], "camber_at_rest_rad": suspension[5], "camber_at_max_compression_rad": suspension[6], "camber_at_max_droop_rad": suspension[7]})
read_again = read(wheel4, 944)
if memory_data != read_again:
    raise RuntimeError("Vehicle wheel simulation memory changed during the paused-tick capture")
body2world_pose = read(actor_pointer + 144, 28)
body2actor_pose = read(actor_pointer + 176, 28)
inverse_mass = struct.unpack("<f", read(actor_pointer + 268, 4))[0]
inverse_inertia = struct.unpack("<3f", read(actor_pointer + 256, 12))
if body2world_pose != read(actor_pointer + 144, 28) or body2actor_pose != read(actor_pointer + 176, 28):
    raise RuntimeError("Rigid-body pose changed during the paused-tick capture")
com_position = struct.unpack_from("<3f", body2actor_pose, 16)

capture_path = Path(r"Z:\Users\ericle\reverseROAR\opus_work\verify_hull_friction\api_capture.json")
api_capture = json.loads(capture_path.read_text(encoding="utf-8"))
result = {
    "tick": api_capture,
    "memory_read": {
        "process_id_ephemeral": pid,
        "vehicle_address_ephemeral": hex(vehicle),
        "actor_pointer_ephemeral": hex(actor_pointer),
        "pdb_vtable": hex(struct.unpack_from("<Q", vehicle_data)[0]),
        "candidate_type_byte": vehicle_data[173],
        "actor_core_source_layout": "PxVehicle::mActor at +160 is NpRigidDynamic; UE-pinned PhysX source layout from NpRigidBodyTemplate/ScbBody/ScBodyCore/PxvDynamics gives Scb::Body at actor +96, BodyCore at +32, PxsBodyCore at +16, and body2Actor PxTransform at PxsBodyCore +32. PxTransform stores quaternion then position.",
        "body2world_quaternion_xyzw": list(struct.unpack_from("<4f", body2world_pose)),
        "body2world_position_cm_xyz": list(struct.unpack_from("<3f", body2world_pose, 16)),
        "body2world_pose_read_twice_identical": True,
        "body2actor_quaternion_xyzw": list(struct.unpack_from("<4f", body2actor_pose)),
        "body2actor_position_cm_xyz": list(com_position),
        "body2actor_pose_read_twice_identical": True,
        "inverse_mass_kg_inverse": inverse_mass,
        "mass_from_live_physx_kg": 1.0 / inverse_mass,
        "inverse_mass_space_inertia_kg_cm2_inverse": list(inverse_inertia),
        "mass_space_inertia_tensor_diagonal_kg_cm2": [1.0 / value for value in inverse_inertia],
        "mass_space_inertia_tensor_diagonal_kg_m2": [1.0 / value / 10000.0 for value in inverse_inertia],
        "wheels4_sim_data_pointer_ephemeral": hex(wheel4),
        "wheel4_size_bytes": len(memory_data),
        "read_twice_identical": True,
        "wheel_centers_relative_to_com": centers,
        "wheel_data": wheels,
        "suspension_data": suspensions,
        "tire_data": tires,
    },
    "source_frames": {
        "memory_offsets_frame": "Monza UE4/CARLA left-handed local vehicle frame, X-forward, Y-right, Z-up; units cm.",
        "roar_frame_conversion": "ROAR is right-handed; convert local vectors with (X, -Y, Z).",
        "up_axis": [0, 0, 1],
        "forward_axis": [1, 0, 0],
        "centered_wheel_offsets": "PxVehicle mWheelCentreOffsets are relative to the directly memory-read body2Actor/COM pose. Quaternion is identity at this paused tick.",
        "root_local_positions_from_live_memory_carla_cm": [
            [c[0] + com_position[0], c[1] + com_position[1], c[2] + com_position[2]]
            for c in [item["offset_from_com_cm_xyz"] for item in centers]
        ],
        "root_local_positions_from_live_memory_roar_cm": [
            [c[0] + com_position[0], -(c[1] + com_position[1]), c[2] + com_position[2]]
            for c in [item["offset_from_com_cm_xyz"] for item in centers]
        ],
        "com_offsets_roar_cm": [[c[0], -c[1], c[2]] for c in [item["offset_from_com_cm_xyz"] for item in centers]],
        "physics_control_com_minus_memory_com_cm": [api_capture["center_of_mass_m"][i] * 100 - com_position[i] for i in range(3)],
    },
}
Path(r"Z:\Users\ericle\reverseROAR\opus_work\verify_hull_friction\memory_capture.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
print(json.dumps(result, indent=2), flush=True)
