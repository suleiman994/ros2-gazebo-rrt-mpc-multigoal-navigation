import numpy as np


def wrap_angle(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


class SamplingMPC:
    """
    Sampling-based MPC.

    It samples candidate constant controls (v, omega),
    predicts the robot motion over a short horizon,
    scores each trajectory, and chooses the best first control.
    """

    def __init__(
        self,
        dt=0.15,
        horizon=14,
        max_v=0.18,
        max_w=1.4,
        n_v=5,
        n_w=15,
        safe_distance=0.35,
        w_path=6.0,
        w_goal=3.0,
        w_obstacle=10.0,
        w_collision=100000.0,
        w_control=0.05,
        w_smooth=1.0,
    ):
        self.dt = float(dt)
        self.horizon = int(horizon)
        self.max_v = float(max_v)
        self.max_w = float(max_w)
        self.n_v = int(n_v)
        self.n_w = int(n_w)
        self.safe_distance = float(safe_distance)

        self.w_path = float(w_path)
        self.w_goal = float(w_goal)
        self.w_obstacle = float(w_obstacle)
        self.w_collision = float(w_collision)
        self.w_control = float(w_control)
        self.w_smooth = float(w_smooth)

        self.prev_u = np.array([0.0, 0.0], dtype=float)

    def nearest_path_distance(self, pos, path):
        if path is None or len(path) == 0:
            return 0.0

        dists = np.linalg.norm(path[:, :2] - pos[:2], axis=1)
        return float(np.min(dists))

    def local_goal(self, pose, path, lookahead_points=6):
        if path is None or len(path) == 0:
            return pose[:2]

        pos = pose[:2]
        dists = np.linalg.norm(path[:, :2] - pos, axis=1)
        idx = int(np.argmin(dists))
        target_idx = min(len(path) - 1, idx + lookahead_points)

        return path[target_idx, :2]

    def obstacle_cost(self, pos, obstacles, t):
        total = 0.0

        for obs in obstacles:
            c = np.array(obs["center"], dtype=float)
            vobs = np.array(obs.get("velocity", [0.0, 0.0]), dtype=float)
            r = float(obs.get("radius", 0.15))

            pred_c = c + vobs * t
            clearance = np.linalg.norm(pos - pred_c) - r

            if clearance <= 0.0:
                total += self.w_collision
            elif clearance < self.safe_distance:
                total += self.w_collision * (self.safe_distance - clearance) ** 2
            else:
                total += self.w_obstacle / (clearance + 1e-3) ** 2

        return total

    def predict_and_score(self, pose, control, path, goal, obstacles):
        x, y, th = float(pose[0]), float(pose[1]), float(pose[2])
        v, w = float(control[0]), float(control[1])

        cost = 0.0

        for k in range(self.horizon):
            x = x + v * np.cos(th) * self.dt
            y = y + v * np.sin(th) * self.dt
            th = wrap_angle(th + w * self.dt)

            pos = np.array([x, y], dtype=float)
            t = (k + 1) * self.dt

            d_path = self.nearest_path_distance(pos, path)
            d_goal = np.linalg.norm(pos - goal)

            cost += self.w_path * d_path ** 2
            cost += self.w_goal * d_goal ** 2
            cost += self.obstacle_cost(pos, obstacles, t)

        du = np.array([v, w]) - self.prev_u

        cost += self.w_control * (v ** 2 + w ** 2)
        cost += self.w_smooth * float(np.dot(du, du))

        return cost

    def compute_control(self, pose, path, goal, obstacles):
        if path is None or len(path) < 2:
            return 0.0, 0.0

        local_goal = self.local_goal(pose, path)

        v_values = np.linspace(0.0, self.max_v, self.n_v)
        w_values = np.linspace(-self.max_w, self.max_w, self.n_w)

        best_u = np.array([0.0, 0.0], dtype=float)
        best_cost = float("inf")

        for v in v_values:
            for w in w_values:
                u = np.array([v, w], dtype=float)
                cost = self.predict_and_score(
                    pose=pose,
                    control=u,
                    path=path,
                    goal=local_goal,
                    obstacles=obstacles,
                )

                if cost < best_cost:
                    best_cost = cost
                    best_u = u

        self.prev_u = best_u.copy()

        return float(best_u[0]), float(best_u[1])
