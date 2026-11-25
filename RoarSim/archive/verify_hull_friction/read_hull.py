import ctypes
import json
import struct
from ctypes import wintypes
from pathlib import Path

kernel = ctypes.WinDLL("kernel32", use_last_error=True)
kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
kernel.OpenProcess.restype = wintypes.HANDLE
kernel.ReadProcessMemory.argtypes = [wintypes.HANDLE, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t)]
kernel.ReadProcessMemory.restype = ctypes.wintypes.BOOL
root = Path(r"Z:\Users\ericle\reverseROAR")
raw_path = root / "opus_work/verify_hull_friction/shapes_raw.json"
shape_capture = json.loads(raw_path.read_text())
pid = shape_capture["pid_ephemeral"]
handle = kernel.OpenProcess(0x410, False, pid)
if not handle:
    raise OSError(ctypes.get_last_error())
def read(address, size):
    buffer = ctypes.create_string_buffer(size)
    count = ctypes.c_size_t()
    if not kernel.ReadProcessMemory(handle, ctypes.c_void_p(address), buffer, size, ctypes.byref(count)) or count.value != size:
        raise OSError(ctypes.get_last_error(), hex(address))
    return buffer.raw
convex_shapes = [item for item in shape_capture["shapes"] if item["geometry_kind_at_shape_plus_152"] == 4]
hull_candidates = []
for item in convex_shapes:
    shape = int(item["shape_address"], 16)
    mesh = int(item["convex_mesh_pointer_at_shape_plus_184"], 16)
    header = read(mesh + 32, 72)
    n_vertices = header[38]
    n_polygons = header[39]
    polygons = struct.unpack_from("<Q", header, 40)[0]
    if not n_vertices or not n_polygons or n_vertices > 256 or n_polygons > 256 or not polygons:
        continue
    polygon_bytes = read(polygons, n_polygons * 20)
    vertex_address = polygons + n_polygons * 20
    vertex_bytes = read(vertex_address, n_vertices * 12)
    if polygon_bytes != read(polygons, n_polygons * 20) or vertex_bytes != read(vertex_address, n_vertices * 12):
        raise RuntimeError("Convex hull data changed during held tick")
    vertices = [list(struct.unpack_from("<3f", vertex_bytes, index * 12)) for index in range(n_vertices)]
    planes = [list(struct.unpack_from("<4f", polygon_bytes, index * 20)) for index in range(n_polygons)]
    hull_candidates.append({"shape_address": hex(shape), "mesh_address": hex(mesh), "mesh_vertex_count": n_vertices, "mesh_polygon_count": n_polygons, "polygon_data_address": hex(polygons), "vertices_address": hex(vertex_address), "vertices_cm": vertices, "planes_nxyz_d": planes, "local_pose": item["local_pose_quaternion_xyzw_position_xyz"]})
asset = json.loads((root / "opus_work/data/tesla_blueprint.json").read_text())
physics = asset["assets"]["TeslaPhysicsAsset"]["SkeletalBodySetup_0 (SkeletalBodySetup)"]
asset_hull = physics["AggGeom"]["ConvexElems"][0]["VertexData"]
asset_vertices = [[vertex[axis] for axis in ("X", "Y", "Z")] for vertex in asset_hull]
for candidate in hull_candidates:
    live = candidate["vertices_cm"]
    exact_order = len(live) == len(asset_vertices) and max(max(abs(live[i][j] - asset_vertices[i][j]) for j in range(3)) for i in range(len(live))) < 0.02
    nearest_errors = [min(sum((candidate_point[axis] - point[axis]) ** 2 for axis in range(3)) ** 0.5 for candidate_point in live) for point in asset_vertices]
    candidate["packaged_asset_ordered_match_under_0_02_cm"] = exact_order
    candidate["packaged_asset_nearest_vertex_max_error_cm"] = max(nearest_errors)
result = {"layout": "UE-pinned PhysX source x64 layout: NpShape::mShape at +48; Scb::Shape embedded Sc::ShapeCore at +32; Sc::ShapeCore has 32 bytes of filter data before PxsShapeCore; PxsShapeCore geometry at +40; convex mesh pointer at geometry +32; Gu::ConvexMesh mHullData at +32; ConvexHullData mNbHullVertices at +38, mNbPolygons +39, mPolygons pointer +40; HullPolygonData size 20; vertices follow polygons.", "candidates": hull_candidates, "packaged_hull_vertex_count": len(asset_vertices), "read_twice_consistent": True}
out = root / "opus_work/verify_hull_friction/hull_capture.json"
out.write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
