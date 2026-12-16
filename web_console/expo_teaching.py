"""Deterministic Zero-ROS lab runner. The web server never imports student code."""

from __future__ import annotations

import ast
import json
import math
import signal
import sys
import time
from types import SimpleNamespace

import numpy as np

TEMPLATES = {
    "pursuit": {
        "title": "Pure Pursuit 横向循迹",
        "entry": "compute_steering",
        "task": "在车体前方选择前视点，返回左正的舵角（rad）。观察前视距离如何改变超调。",
        "code": """import numpy as np

def compute_steering(pose, waypoints, lookahead_m):
    x, y, yaw = pose
    delta = waypoints - np.array([x, y])
    forward = delta[:, 0] * np.cos(yaw) + delta[:, 1] * np.sin(yaw)
    distance = np.hypot(delta[:, 0], delta[:, 1])
    # TODO: 比较固定前视和随曲率变化的前视策略。
    index = np.argmin(np.where(forward > 0, np.abs(distance - lookahead_m), 1000))
    alpha = np.arctan2(delta[index, 1], delta[index, 0]) - yaw
    return np.arctan2(2 * 0.22 * np.sin(alpha), max(0.12, distance[index]))
""",
    },
    "avoidance": {
        "title": "人工势场障碍绕行",
        "entry": "plan_local_avoidance",
        "task": "输入当前位姿、目标点和障碍 [x,y,半径]。返回 N×2 路径，调整排斥项并避免局部振荡。",
        "code": """import numpy as np

def plan_local_avoidance(pose, goal, obstacles):
    point = np.array([pose[0], pose[1]])
    result = [point.copy()]  # 也可使用 np.array(point)
    for i in range(72):
        direction = goal - point
        force = direction / max(0.01, np.linalg.norm(direction))
        for obstacle in obstacles:
            delta = point - obstacle[:2]
            distance = np.linalg.norm(delta)
            # TODO: 调整影响范围，并处理局部极小值。
            if distance < 1.05:
                force = force + 1.2 * (1.05 - distance) * delta / max(0.05, distance)
        point = point + 0.09 * force / max(0.1, np.linalg.norm(force))
        result.append(point)
        if np.linalg.norm(goal - point) < 0.12:
            break
    return np.array(result)
""".replace("point.copy()]  # 也可使用 np.array(point)", "np.array(point)]"),
    },
    "parking": {
        "title": "阿克曼倒车入库",
        "entry": "generate_reverse_parking",
        "task": "返回 N×2 倒车中心线。起终点切线与车头方向相反，并满足最小转弯半径（m）。",
        "code": """import numpy as np

def generate_reverse_parking(start_pose, bay_pose, min_radius):
    start = start_pose[:2]
    bay = bay_pose[:2]
    # TODO: 比较不同控制臂长度对最小转弯半径的影响。
    arm = max(min_radius, np.linalg.norm(bay - start) * 0.50)
    a = start - arm * np.array([np.cos(start_pose[2]), np.sin(start_pose[2])])
    b = bay + arm * np.array([np.cos(bay_pose[2]), np.sin(bay_pose[2])])
    result = []
    for t in np.linspace(0, 1, 43):
        u = 1 - t
        result.append(u**3 * start + 3*u*u*t * a + 3*u*t*t * b + t**3 * bay)
    return np.array(result)
""",
    },
}

_NUMPY = frozenset({
    "array", "arange", "sin", "cos", "tan", "arctan2", "arctan", "hypot", "sqrt",
    "abs", "clip", "argmin", "argmax", "mean", "sum", "dot", "linspace", "where",
    "minimum", "maximum", "diff", "stack", "concatenate", "pi",
})
_BUILTINS = {
    "range": range, "len": len, "float": float, "int": int, "enumerate": enumerate, "zip": zip,
    "min": min, "max": max, "abs": abs, "sum": sum, "round": round, "bool": bool,
}
_ALLOWED = {
    ast.Module, ast.FunctionDef, ast.arguments, ast.arg, ast.Import, ast.alias,
    ast.Return, ast.Assign, ast.AugAssign, ast.If, ast.For, ast.Break, ast.Continue,
    ast.Expr, ast.Constant, ast.Name, ast.Attribute, ast.Load, ast.Store,
    ast.List, ast.Tuple, ast.Subscript, ast.Slice, ast.Call, ast.keyword,
    ast.IfExp, ast.BinOp, ast.UnaryOp, ast.BoolOp, ast.Compare,
    ast.Add, ast.Sub, ast.Mult, ast.Div, ast.FloorDiv, ast.Mod, ast.Pow, ast.MatMult,
    ast.UAdd, ast.USub, ast.Not, ast.And, ast.Or,
    ast.Eq, ast.NotEq, ast.Lt, ast.LtE, ast.Gt, ast.GtE,
}

class Rejected(ValueError):
    pass


def _student_function(source, entry):
    if not isinstance(source, str) or len(source) > 8_000:
        raise Rejected("代码长度上限为 8000 字符")
    tree = ast.parse(source)
    functions = [stmt for stmt in tree.body if isinstance(stmt, ast.FunctionDef)]
    invalid_signature = (
        len(functions) != 1 or functions[0].name != entry
        or functions[0].decorator_list or functions[0].returns
        or any(arg.annotation is not None or arg.arg == "np" for arg in functions[0].args.args)
        or functions[0].args.defaults or len(functions[0].args.args) != 3
        or functions[0].args.posonlyargs or functions[0].args.kwonlyargs
        or functions[0].args.vararg or functions[0].args.kwarg
    )
    if invalid_signature or any(not isinstance(stmt, (ast.Import, ast.FunctionDef)) for stmt in tree.body):
        raise Rejected(f"请保留唯一实验函数 {entry}，并以三个普通参数接收输入")

    list_variables = {
        node.targets[0].id for node in ast.walk(functions[0])
        if isinstance(node, ast.Assign) and len(node.targets) == 1
        and isinstance(node.targets[0], ast.Name) and isinstance(node.value, ast.List)
    }
    for node in ast.walk(tree):
        if type(node) not in _ALLOWED:
            raise Rejected(f"实验禁止使用 {type(node).__name__}")
        if isinstance(node, ast.Import) and (node not in tree.body or any(
            alias.name != "numpy" or alias.asname != "np" for alias in node.names
        )):
            raise Rejected("仅支持 import numpy as np")
        if isinstance(node, ast.FunctionDef) and node is not functions[0]:
            raise Rejected("实验函数内不可定义其他函数")
        if isinstance(node, (ast.Name, ast.arg)) and (
            (node.id if isinstance(node, ast.Name) else node.arg).startswith("_")
            or (isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store) and node.id == "np")
        ):
            raise Rejected("禁止使用保留名称")
        if isinstance(node, ast.Attribute):
            if not isinstance(node.ctx, ast.Load):
                raise Rejected("禁止写入对象属性")
            name = node.value.id if isinstance(node.value, ast.Name) else None
            allowed = (name == "np" and node.attr in _NUMPY | {"linalg"}
                       or name in list_variables and node.attr == "append"
                       or node.attr == "norm" and isinstance(node.value, ast.Attribute)
                       and node.value.attr == "linalg" and isinstance(node.value.value, ast.Name)
                       and node.value.value.id == "np")
            if not allowed:
                raise Rejected("仅支持白名单中的 NumPy 函数和本地列表 append")
        if isinstance(node, ast.Call):
            function = node.func
            if (not isinstance(function, (ast.Name, ast.Attribute))
                    or isinstance(function, ast.Name) and function.id not in _BUILTINS):
                raise Rejected("仅支持白名单函数调用")
        if isinstance(node, ast.Constant) and type(node.value) not in (int, float, bool, type(None)):
            raise Rejected("实验中只支持数值常量")
    tree.body = functions
    limited_numpy = SimpleNamespace(**{name: getattr(np, name) for name in _NUMPY},
                                    linalg=SimpleNamespace(norm=np.linalg.norm))
    python_scope = {"__builtins__": _BUILTINS, "np": limited_numpy}
    exec(compile(tree, "<student>", "exec"), python_scope)
    return python_scope[entry]


def _deadline(_signum, _frame):
    raise Rejected("单帧算法超过 50 ms 上限")


def _call(function, args, timings):
    signal.setitimer(signal.ITIMER_REAL, .050)
    started = time.perf_counter()
    try:
        result = function(*(np.array(arg, dtype=np.float64, copy=True) if isinstance(arg, (list, np.ndarray)) else arg
                            for arg in args))
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
    elapsed = (time.perf_counter() - started) * 1000
    if elapsed >= 50:
        raise Rejected("单帧算法超过 50 ms 上限")
    timings.append(elapsed)
    return result


def _as_path(value):
    path = np.asarray(value, dtype=float)
    if path.ndim != 2 or path.shape[1:] != (2,) or not 2 <= len(path) <= 180:
        raise Rejected("路径必须含 2–180 个二维坐标")
    if not np.isfinite(path).all() or np.max(np.abs(path)) > 100:
        raise Rejected("路径含非有限数或超出评测坐标范围")
    return path


def _pursuit(function, path, pose, tuning, timings):
    wheelbase, dt = .22, .12  # Simulation geometry only.
    speed, lookahead = tuning["cruise_speed"], tuning["lookahead_m"]
    state = np.array(pose, dtype=float)
    student_path = [state[:2].copy()]
    samples, interventions = [], 0
    for step in range(min(165, math.ceil(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)) / (speed * dt)))):
        requested = float(_call(function, (state, path, lookahead), timings))
        if not math.isfinite(requested):
            raise Rejected("舵角必须是有限数值")
        nearest = path[np.argmin(np.linalg.norm(path - state[:2], axis=1))]
        distance = float(np.linalg.norm(nearest - state[:2]))
        correction = max(0.0, distance - .12) * tuning["k_soft"]
        if correction:
            err_yaw = math.atan2(nearest[1] - state[1], nearest[0] - state[0]) - state[2]
            requested += correction * math.sin(err_yaw)
        steer = float(np.clip(requested, -.52, .52))
        yaw = state[2]
        future = state + np.array([speed * math.cos(yaw), speed * math.sin(yaw),
                                   speed * math.tan(steer) / wheelbase]) * dt
        distance = float(np.min(np.linalg.norm(path - future[:2], axis=1)))
        # Stop the simulated model before crossing its teaching corridor.
        if distance >= max(.18, .36 - .10 * tuning["k_soft"]):
            interventions += 1
            student_path.append(future[:2])
            break
        interventions += int(abs(requested) > .52)
        state = future
        student_path.append(state[:2].copy())
        samples.append([round(step * dt, 3), round(distance * 100, 2), round(speed, 3), round(math.degrees(steer), 2)])
        if np.linalg.norm(state[:2] - path[-1]) < .12:
            break
    return np.array(student_path), interventions, samples


def _segments(path):
    # Sample segment interiors for collision checks even if waypoints are sparse.
    samples = [path[0]]
    for start, end in zip(path, path[1:]):
        steps = min(200, max(1, math.ceil(np.linalg.norm(end - start) / .025)))
        samples.extend(np.linspace(start, end, steps + 1)[1:])
    return np.asarray(samples)



def _simulation_guard(path, obstacles, parking):
    """Return only the safe prefix. Collision checks include segment interiors."""
    if len(path) < 2:
        return path, ""
    if any(np.linalg.norm(path[0] - obstacle[:2]) <= obstacle[2] + .13 for obstacle in obstacles):
        return path[:1], "collision"
    for index in range(1, len(path)):
        segment = path[index] - path[index - 1]
        length_sq = float(segment @ segment)
        for obstacle in obstacles:
            center = obstacle[:2]
            u = float(np.clip((center - path[index - 1]) @ segment / max(1e-10, length_sq), 0, 1))
            if np.linalg.norm(path[index - 1] + u * segment - center) <= obstacle[2] + .13:
                return path[:index], "collision"
        if parking and index > 1:
            previous = path[index - 1] - path[index - 2]
            angle = math.atan2(previous[0] * segment[1] - previous[1] * segment[0], previous @ segment)
            distance = (np.linalg.norm(previous) + math.sqrt(length_sq)) / 2
            if abs(angle) / max(.005, distance) > 1.0 / .42 * 1.12:
                return path[:index], "radius"
    return path, ""

def _metrics(student, reference, obstacles, timings, interventions, parking):
    closest = np.min(np.linalg.norm(_segments(student)[:, None] - reference[None, :], axis=2), axis=1)
    coverage = np.min(np.linalg.norm(reference[:, None] - student[None, :], axis=2), axis=1)
    follow_error = float(np.mean(closest) + .35 * np.mean(coverage))
    diffs = np.diff(student, axis=0)
    heading = np.arctan2(diffs[:, 1], diffs[:, 0])
    turn = np.abs(np.diff(np.unwrap(heading)))
    smooth_error = float(np.percentile(turn, 90)) if turn.size else 0.0
    collision = any(np.any(np.linalg.norm(_segments(student) - center[:2], axis=1) <= center[2] + .13)
                    for center in obstacles)
    too_tight = False
    if parking and turn.size:
        local_step = (np.linalg.norm(diffs[1:], axis=1) + np.linalg.norm(diffs[:-1], axis=1)) / 2
        too_tight = bool(np.any(turn / np.maximum(.005, local_step) > 1.0 / .42 * 1.12))
    latency = float(np.percentile(timings, 95))
    safety = 0 if collision or too_tight or interventions else 100
    return {
        "tracking": round(max(0, 100 * (1 - follow_error / .9)), 1),
        "smoothness": round(max(0, 100 * (1 - smooth_error / .55)), 1),
        "safety": safety,
        "latency": round(max(0, 100 * (1 - latency / 50)), 1),
        "latency_ms": round(latency, 3), "max_frame_ms": round(max(timings), 3),
        "error_cm": round(follow_error * 100, 1), "collision": bool(collision),
        "radius_violation": too_tight, "interventions": interventions,
    }


def evaluate(payload):
    signal.signal(signal.SIGALRM, _deadline)
    experiment = payload["experiment"]
    student_function = _student_function(payload["code"], TEMPLATES[experiment]["entry"])
    tuning = payload["tuning"]
    times = []
    samples, interventions = [], 0
    obstacles = np.empty((0, 3))
    pose = [0, -.12, 0]
    if experiment == "pursuit":
        x_axis = np.linspace(0, 5.2, 100)
        reference = np.column_stack((x_axis, .4 * np.sin(x_axis * 1.25)))
        if payload.get("live"):
            reference = _as_path(payload["live"]["path"])
            pose = payload["live"]["pose"]
        student, interventions, samples = _pursuit(student_function, reference, pose, tuning, times)
    elif experiment == "avoidance":
        x_axis = np.linspace(0, 5.2, 80)
        reference = np.column_stack((x_axis, .72 * np.exp(-2.5 * (x_axis - 2.45)**2)))
        obstacles = np.array([[2.45, -.07, .35]])
        student = _as_path(_call(student_function, ([0, .17, 0], [5.2, 0], obstacles), times))
    else:
        start, bay = [4.2, .35, -.05], [1.5, 1.65, -1.05]
        start_xy, end_xy = np.array(start[:2]), np.array(bay[:2])
        u = np.linspace(0, 1, 75)[:, None]
        a = start_xy - 1.6 * np.array([math.cos(start[2]), math.sin(start[2])])
        b = end_xy + 1.3 * np.array([math.cos(bay[2]), math.sin(bay[2])])
        reference = (1-u)**3 * start_xy + 3*(1-u)**2*u * a + 3*(1-u)*u**2 * b + u**3 * end_xy
        student = _as_path(_call(student_function, (start, bay, .42), times))
    guarded, trigger = _simulation_guard(student, obstacles, experiment == "parking")
    if not trigger and interventions:
        guarded = student[:-1] if samples and len(student) > len(samples) + 1 else student
        trigger = "corridor" if len(guarded) < len(student) else "steering"
    metrics = _metrics(student, reference, obstacles, times, interventions + int(trigger in ("collision", "radius")),
                       experiment == "parking")
    return {"ok": True, "reference": reference.round(4).tolist(), "student": student.round(4).tolist(),
            "obstacles": obstacles.tolist(), "scores": metrics, "samples": samples,
            "guard": {"trigger": trigger, "safe_prefix": guarded.round(4).tolist()},
            "source": "live_shadow" if payload.get("live") else "replay",
            "leaderboard_eligible": not payload.get("live")}


if __name__ == "__main__":
    import resource
    if sys.platform.startswith("linux"):
        # One numeric-only worker per evaluation. Cap memory and CPU independently of the HTTP thread.
        resource.setrlimit(resource.RLIMIT_AS, (768 * 1024**2, 768 * 1024**2))
    resource.setrlimit(resource.RLIMIT_CPU, (2, 3))
    resource.setrlimit(resource.RLIMIT_FSIZE, (0, 0))
    resource.setrlimit(resource.RLIMIT_NOFILE, (32, 32))
    try:
        output = evaluate(json.load(sys.stdin))
    except (Rejected, SyntaxError, TypeError, ValueError, KeyError, IndexError, NameError,
            OverflowError, MemoryError, FloatingPointError, ZeroDivisionError) as exc:
        output = {"ok": False, "error": str(exc)[:350] or "实验代码超过资源限制"}
    print(json.dumps(output, ensure_ascii=False, allow_nan=False))
