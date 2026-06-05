import numpy as np


class PlanningWorld:
    def __init__(self, occ_map):
        self.occ_map = occ_map
        self.dynamic_obstacles = []

    def set_dynamic_obstacles(self, obstacles):
        self.dynamic_obstacles = obstacles

    def is_dynamic_collision(self, q):
        q = np.array(q, dtype=float)

        for obs in self.dynamic_obstacles:
            c = np.array(obs["center"], dtype=float)
            r = float(obs["radius"])

            if np.linalg.norm(q - c) <= r:
                return True

        return False

    def is_free(self, q):
        if not self.occ_map.is_free_world_static(q):
            return False

        if self.is_dynamic_collision(q):
            return False

        return True

    def segment_is_free(self, q1, q2, step=0.025):
        q1 = np.array(q1, dtype=float)
        q2 = np.array(q2, dtype=float)

        d = np.linalg.norm(q2 - q1)
        n = max(2, int(d / step))

        for i in range(n + 1):
            a = i / n
            q = (1.0 - a) * q1 + a * q2

            if not self.is_free(q):
                return False

        return True

    def sample_free(self, rng):
        xmin, xmax, ymin, ymax = self.occ_map.bounds

        for _ in range(30000):
            q = np.array([
                rng.uniform(xmin, xmax),
                rng.uniform(ymin, ymax),
            ], dtype=float)

            if self.is_free(q):
                return q

        raise RuntimeError("Could not sample a free point.")
