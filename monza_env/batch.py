import numpy as np

from RoarSim import SimBatch

from .env import MonzaEnv


class BatchMonzaEnv:
    def __init__(self, count, workers, seed, *, env=None):
        self.env = env = MonzaEnv(random_start=True) if env is None else env
        self.observation_space = env.observation_space
        self.indices = np.arange(count)
        self.rngs = [np.random.default_rng(np.random.default_rng(seed + i).integers(2**32)) for i in range(count)]
        self.steps = np.zeros(count, dtype=np.int64)
        self.stuck = np.zeros_like(self.steps)
        self.segments = np.zeros_like(self.steps)
        self.progress = np.zeros(count)
        self.velocity = np.zeros((count, 3))
        self.track_segments = np.arange(len(env.points))
        self.local_segments = (self.track_segments[:, None] + np.arange(-16, 17)) % len(env.points)
        self.segment_starts = env.points[:, :2].astype(np.float64)
        self.segment_vectors = env.segment_vectors.astype(np.float64)
        self.length_squared = (env.segment_lengths**2).astype(np.float64)
        self.course_delta = np.roll(env.course_points, -1, axis=0) - env.course_points
        self.distance_scale = np.linspace(0, 1, 60)
        self.sim = SimBatch(env.paths, count, workers)

    def project(self, position, segments):
        env = self.env
        offsets = position[:, None, :2] - self.segment_starts[segments]
        vectors = self.segment_vectors[segments]
        fractions = np.clip(np.einsum("...i,...i->...", offsets, vectors) / self.length_squared[segments], 0, 1)
        residuals = offsets - fractions[..., None] * vectors
        distance = np.einsum("...i,...i->...", residuals, residuals)
        nearest = np.argmin(distance, axis=1)
        rows = np.arange(len(nearest))
        segment = np.broadcast_to(segments, distance.shape)[rows, nearest]
        progress = (env.progress_arc[segment] + fractions[rows, nearest] * env.segment_lengths[segment]) % env.progress_arc[-1]
        return nearest, segment, progress, distance[rows, nearest]

    def observe(self, position, yaw, velocity, angular, speed, hit, previous_velocity, progress, controls):
        env = self.env
        count = len(progress)
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.zeros((count, 3, 3))
        rotation[:, 0, 0] = rotation[:, 1, 1] = c
        rotation[:, 0, 1], rotation[:, 1, 0], rotation[:, 2, 2] = s, -s, 1
        length = env.progress_arc[-1]
        distances = (progress[:, None] + (6 * speed[:, None]) * self.distance_scale) % length
        indices = np.searchsorted(env.progress_arc, distances, side="right") - 1
        fractions = (distances - env.progress_arc[indices]) / env.segment_lengths[indices]
        points = env.course_points[indices] + fractions[..., None, None] * self.course_delta[indices]
        relative = (points - position[:, None, None, :]).reshape(count, -1, 3) @ rotation.transpose(0, 2, 1)
        first = indices[:, 0]
        tangent = env.tangents[first]
        heading = (yaw - np.arctan2(tangent[:, 1], tangent[:, 0]) + np.pi) % (2 * np.pi) - np.pi
        inclination = np.arctan2(env.points[(first + 1) % len(env.points), 2] - env.points[first, 2],
                                 env.segment_lengths[first])
        angle = 2 * np.pi * progress / length
        velocity_body, angular_body, acceleration = ((rotation @ value[..., None])[..., 0]
                                                     for value in (velocity, angular, velocity - previous_velocity))
        return np.column_stack((velocity_body, angular_body, acceleration / 0.05, np.sin(angle), np.cos(angle),
                                inclination, heading, controls[:, :3], hit, relative.reshape(count, -1))).astype(np.float32)

    @staticmethod
    def read(states):
        position = states[:, :3].astype(np.float64)
        velocity = states[:, 6:9].astype(np.float64)
        position[:, 1] *= -1
        velocity[:, 1] *= -1
        yaw = np.deg2rad(-states[:, 4].astype(np.float64))
        angular = states[:, 13:16].astype(np.float64) * (-1, 1, -1)
        speed = np.linalg.norm(velocity, axis=1)
        impulse = np.linalg.norm(states[:, 9:12].astype(np.float64), axis=1)
        return position, yaw, velocity, angular, speed, impulse

    def reset(self, indices=None):
        env = self.env
        indices = self.indices if indices is None else indices
        waypoints = np.fromiter((self.rngs[i].integers(len(env.points)) for i in indices), dtype=np.intp, count=len(indices))
        locations = env.points[waypoints].astype(np.float64)
        locations[:, 1] *= -1
        locations[:, 2] += env.spawn_height
        roll, pitch, yaw = env.rotations[waypoints].astype(np.float64).T
        rotations = np.rad2deg(np.column_stack((-pitch, -yaw, roll)))
        velocities = env.start_speed * np.column_stack((np.cos(yaw), -np.sin(yaw), np.zeros(len(indices))))
        states = self.sim.spawn(indices, locations, rotations, velocities, env.settle_steps)
        position, yaw, velocity, angular, speed, impulse = self.read(states)
        _, segment, progress, _ = self.project(position, self.track_segments)
        self.steps[indices] = self.stuck[indices] = 0
        self.segments[indices], self.progress[indices], self.velocity[indices] = segment, progress, velocity
        return self.observe(position, yaw, velocity, angular, speed, impulse > 0, velocity, progress,
                            np.zeros((len(indices), 3)))

    def advance(self, indices, controls):
        env = self.env
        states = self.sim.step_batch(indices, controls)
        position, yaw, velocity, angular, speed, impulse = self.read(states)
        nearest, segment, progress, distance = self.project(position, self.local_segments[self.segments[indices]])
        valid = (nearest != 0) & (nearest != 32) & (distance <= (env.half_widths[segment].astype(np.float64) + 10)**2)
        previous_progress, previous_velocity = self.progress[indices], self.velocity[indices]
        progress = np.where(valid, progress, previous_progress)
        hit = impulse > 0
        length = env.progress_arc[-1]
        reward = (progress - previous_progress + length / 2) % length - length / 2 + np.where(valid, speed * 0.05, 0) - hit
        self.steps[indices] += 1
        stuck = np.where(speed < env.stuck_speed, self.stuck[indices] + 1, 0)
        self.stuck[indices] = stuck
        done = stuck >= env.stuck_steps
        if env.collision_threshold is not None:
            done |= impulse > env.collision_threshold
        truncated = self.steps[indices] >= env.max_steps
        self.segments[indices] = np.where(valid, segment, self.segments[indices])
        self.progress[indices], self.velocity[indices] = progress, velocity
        return reward, done, truncated, (position, yaw, velocity, angular, speed, hit, previous_velocity, progress, controls)

    def step(self, span, actions):
        indices = self.indices[span]
        steer, drive = np.clip(actions, -1, 1).T
        controls = np.zeros((len(indices), 5), dtype=np.float32)
        controls[:, 0], controls[:, 1], controls[:, 2] = steer, np.maximum(drive, 0), np.maximum(-drive, 0)
        reward, done, truncated, _ = self.advance(indices, controls)
        ended = done | truncated
        active = np.flatnonzero(~ended) if ended.any() else slice(None)
        observations = np.empty((len(indices), *self.observation_space.shape), dtype=np.float32)
        if not ended.all():
            next_reward, next_done, next_truncated, features = self.advance(indices[active], controls[active])
            reward[active] += next_reward
            done[active], truncated[active] = next_done, next_truncated
            live = ~(next_done | next_truncated)
            if live.all():
                observations[active] = self.observe(*features)
            elif live.any():
                active = self.indices[:len(indices)] if isinstance(active, slice) else active
                observations[active[live]] = self.observe(*(value[live] for value in features))
        ended = done | truncated
        if ended.any():
            observations[ended] = self.reset(indices[ended])
        return observations, reward, done, truncated

    def close(self):
        self.sim.close()
