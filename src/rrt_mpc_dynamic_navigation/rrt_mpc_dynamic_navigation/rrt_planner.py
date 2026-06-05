import time
import numpy as np


def distance(a, b):
    return float(np.linalg.norm(np.array(a, dtype=float) - np.array(b, dtype=float)))


def path_length(path):
    if path is None or len(path) < 2:
        return float("inf")

    total = 0.0

    for i in range(1, len(path)):
        total += distance(path[i - 1], path[i])

    return total


def steer(q_from, q_to, step_size):
    q_from = np.array(q_from, dtype=float)
    q_to = np.array(q_to, dtype=float)

    direction = q_to - q_from
    norm = np.linalg.norm(direction)

    if norm < 1e-9:
        return q_from.copy()

    if norm <= step_size:
        return q_to.copy()

    return q_from + step_size * direction / norm


def nearest_node(nodes, q):
    arr = np.array(nodes, dtype=float)
    dists = np.linalg.norm(arr - np.array(q, dtype=float), axis=1)
    return int(np.argmin(dists))


def reconstruct_path(nodes, parents, goal_idx):
    path = []
    idx = goal_idx

    while idx is not None:
        path.append(nodes[idx])
        idx = parents[idx]

    path.reverse()
    return np.array(path, dtype=float)


def rrt_plan(
    world,
    start,
    goal,
    max_iter=3000,
    step_size=0.25,
    goal_sample_rate=0.25,
    seed=7,
):
    rng = np.random.default_rng(seed)
    t0 = time.time()

    nodes = [np.array(start, dtype=float)]
    parents = [None]
    goal_idx = None

    for it in range(max_iter):
        if rng.random() < goal_sample_rate:
            q_rand = np.array(goal, dtype=float)
        else:
            q_rand = world.sample_free(rng)

        nearest_idx = nearest_node(nodes, q_rand)
        q_near = nodes[nearest_idx]
        q_new = steer(q_near, q_rand, step_size)

        if not world.segment_is_free(q_near, q_new):
            continue

        nodes.append(q_new)
        parents.append(nearest_idx)
        new_idx = len(nodes) - 1

        if distance(q_new, goal) <= step_size:
            if world.segment_is_free(q_new, goal):
                nodes.append(np.array(goal, dtype=float))
                parents.append(new_idx)
                goal_idx = len(nodes) - 1
                break

    planning_time = time.time() - t0

    path = None
    if goal_idx is not None:
        path = reconstruct_path(nodes, parents, goal_idx)

    return {
        "success": path is not None,
        "path": path,
        "nodes": nodes,
        "parents": parents,
        "iterations": it + 1,
        "planning_time": planning_time,
        "path_length": path_length(path),
    }
