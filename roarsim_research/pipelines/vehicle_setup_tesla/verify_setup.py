import json
from pathlib import Path

root = Path(__file__).resolve().parents[2]
setup = json.loads((Path(__file__).parent / 'tesla_setup.json').read_text())
blueprint = json.loads((root / 'data' / 'tesla_blueprint.json').read_text())
asset = json.loads((root.parent / 'RoarSim' / 'src' / 'meshes' / 'tesla_physics_asset_dump.json').read_text())
movement = blueprint['assets']['BP_TeslaM3.MovementComp']['MovementComp (WheeledVehicleMovementComponent4W)']
hull = blueprint['assets']['TeslaPhysicsAsset']['SkeletalBodySetup_0 (SkeletalBodySetup)']['AggGeom']['ConvexElems'][0]
assert len(setup['chassis']['hull_vertices_unreal_m']) == len(hull['VertexData']) == 58
assert all(len(vertex) == 3 and all(isinstance(value, (int, float)) for value in vertex) for vertex in setup['chassis']['hull_vertices_unreal_m'])
assert setup['chassis']['mass_kg'] == movement['Mass'] == 1845.0
assert len(setup['wheels']) == 4 and all(wheel['radius_m'] == 0.37 for wheel in setup['wheels'])
assert setup['drive']['max_rpm'] == movement['EngineSetup']['MaxRPM'] == 15000.0
assert setup['chassis']['hull_vertices_unreal_m'][0] == [hull['VertexData'][0][axis] / 100 for axis in ('X', 'Y', 'Z')]
anchors = setup['wheel_attachment_anchors']['points']
assert len(anchors) == 4
for index, anchor in enumerate(anchors):
    source = next(value['DefaultInstance'] for key, value in asset.items() if 'PhysicsConstraintTemplate' in key and value['DefaultInstance']['JointName'] == anchor['wheel'])
    original = [source['Pos2'][axis] / 100 for axis in ('X', 'Y', 'Z')]
    assert source['ConstraintBone2'] == 'Vehicle_Base'
    assert anchor['wheel'] == source['JointName']
    assert anchor['anchor_unreal_m'] == original
    assert anchor['anchor_snippet_m'] == [original[1], original[2], original[0]]
front = [point['anchor_snippet_m'] for point in anchors[:2]]
rear = [point['anchor_snippet_m'] for point in anchors[2:]]
assert all(abs(point[0]) > 0.70 for point in front + rear)
assert abs(front[0][2] - front[1][2]) < 1e-5
assert abs(rear[0][2] - rear[1][2]) < 1e-5
print('Tesla setup verified')
