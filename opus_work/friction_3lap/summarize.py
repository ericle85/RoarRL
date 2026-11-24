import collections
import hashlib
import json
import math
from pathlib import Path
import statistics

folder = Path(__file__).parent
rows = [json.loads(line) for line in (folder / 'friction_trace.jsonl').read_text().splitlines()]
trace = json.loads((folder / 'run_trace.json').read_text())
ticks = trace['ticks']
valid = [row for row in rows if 'wheels' in row and len(row['wheels']) == 4 and all(wheel['hit_count'] == 1 and wheel['query_type'] == 0 and math.isfinite(wheel['friction_multiplier']) for wheel in row['wheels'])]
first = valid[0]['server_elapsed_seconds']
start = ticks[0]['sim_time']
for row in valid:
    relative = row['server_elapsed_seconds'] - first
    progress = min(ticks, key=lambda tick: abs((tick['sim_time'] - start) - relative))
    row['estimated_waypoint_progress'] = progress['waypoint_index']
    row['nearest_runner_speed_m_s'] = progress['speed']
    row['relative_sim_seconds'] = relative
all_values = [wheel['friction_multiplier'] for row in valid for wheel in row['wheels']]
summary = {
    'simulator': 'original unmodified Monza CARLA package; CARLA 0.9.12-dirty; client 0.9.12',
    'runner_completion': {'ticks': trace['ticks_completed'], 'simulated_seconds': ticks[-1]['sim_time'] - ticks[0]['sim_time'], 'progress_last_sampled': max(tick['waypoint_index'] for tick in ticks), 'lap_waypoints': trace['lap_waypoints'], 'major_collision_respawn_events': trace['events'], 'sampled_collision_impulse_max': max(tick['collision_impulse'] for tick in ticks)},
    'memory_capture': {'raw_rows': len(rows), 'rows_with_four_valid_hits_and_finite_friction': len(valid), 'discarded_rows': len(rows) - len(valid), 'discarded_reason': 'the four-wheel hit-count/query checks or finite-value check failed; the cause of each rejected read is not established', 'candidate_vehicle_pointer_count': len({row['vehicle_address_ephemeral'] for row in rows if 'vehicle_address_ephemeral' in row}), 'actor_pointer_count': len({row['actor_pointer_ephemeral'] for row in rows if 'actor_pointer_ephemeral' in row}), 'wheel4_pointer_count': len({row['wheel4_pointer_ephemeral'] for row in rows if 'wheel4_pointer_ephemeral' in row}), 'successful_samples_all_four_wheels_hit': True, 'successful_sample_hit_counts': [1, 1, 1, 1], 'successful_sample_query_types': [0, 0, 0, 0], 'successful_sample_friction_min': min(all_values), 'successful_sample_friction_max': max(all_values), 'sample_frames_first_last': [valid[0]['frame'], valid[-1]['frame']], 'sample_elapsed_seconds_first_last': [valid[0]['server_elapsed_seconds'], valid[-1]['server_elapsed_seconds']], 'progress_estimate_method': 'nearest runner post-step record after aligning first successful memory sample with first runner trace sample by relative elapsed time; not a frame-exact progress measurement', 'estimated_progress_min_max': [min(row['estimated_waypoint_progress'] for row in valid), max(row['estimated_waypoint_progress'] for row in valid)], 'progress_bins_250_waypoints_covered': len({row['estimated_waypoint_progress'] // 250 for row in valid}), 'lap_bin_sample_counts': dict(collections.Counter(str(row['estimated_waypoint_progress'] // trace['lap_waypoints']) for row in valid)), 'samples_with_nearest_runner_speed_over_1_m_s': sum(row['nearest_runner_speed_m_s'] > 1 for row in valid), 'unique_sampled_actor_origin_positions_rounded_1mm': len({tuple(round(value, 3) for value in row['api_actor_origin_m']) for row in valid}), 'wheel_hit_distance_cm_min_max': [min(wheel['hit_distance_cm'] for row in valid for wheel in row['wheels']), max(wheel['hit_distance_cm'] for row in valid for wheel in row['wheels'])], 'all_hit_plane_normals': sorted({tuple(wheel['hit_plane'][:3]) for row in valid for wheel in row['wheels']}), 'limitations': ['sampled points only; no claim that every Monza surface location uses 2.45', 'hit planes and hit distances do not identify the physical-material asset', 'snapshot frame is bracketed before and after each read and wheel/pose memory is double-read; this rejects frame changes during the read but does not guarantee every PhysX worker update is atomic', 'progress is estimated from relative elapsed times, not an in-run synchronized CARLA waypoint record']},
    'api_surface': {'tire_friction_scale_api_from_prior_same-default-vehicle-capture': [wheel['tire_friction_api'] for wheel in json.loads((folder.parent / 'friction_behavior' / 'api_capture.json').read_text())['wheel_values']], 'api_value_is_not_surface_pair_friction': True},
    'reproduction': {'sampler': 'sample_live.py', 'runner_wrapper': 'run_friction3.py', 'trace': 'friction_trace.jsonl', 'run_trace': 'run_trace.json'},
    'digests': {name: hashlib.sha256((folder.parent.parent / name).read_bytes()).hexdigest() for name in ['ROAR_Competition/competition_code/submission.py', 'ROAR_Competition/competition_code/competition_runner.py']}
}
(folder / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
