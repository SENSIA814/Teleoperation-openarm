"""Manual, read-only two-point calibration for the V1.0 HM parallel grippers."""

import argparse
from contextlib import ExitStack
import importlib.util
import json
import math
from pathlib import Path
import select
from statistics import median
import tempfile
import time


MODEL = "OpenArm V1.0 HM"
SIDES = (("left", "左", 7), ("right", "右", 15))
SAMPLES = 15
# Plausibility checks for this linkage, not physical stops or motion targets.
MAX_ABS_RAD = 2.0
MIN_SPAN_RAD = 0.4
MAX_SPAN_RAD = 1.6
MAX_SPREAD_RAD = 0.01


def _number(value, limit):
    return type(value) in (int, float) and -limit <= value <= limit and math.isfinite(value)


def _pair(side, values):
    if (not isinstance(values, dict) or set(values) != {"closed", "open"}
            or not all(_number(q, MAX_ABS_RAD) for q in values.values())):
        raise ValueError(f"{side} 夹爪标定点缺失、无效或超出 ±{MAX_ABS_RAD} rad")
    span = abs(values["open"] - values["closed"])
    if not MIN_SPAN_RAD <= span <= MAX_SPAN_RAD:
        raise ValueError(f"{side} 夹爪行程 {span:.4f} rad 异常，请检查左右、开合位置与编码器零位")
    return {key: float(values[key]) for key in ("closed", "open")}


def _unique(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("标定文件存在重复字段")
    return obj


def load_calibration(path):
    """Return independently measured closed/open radians. No fallback calibration."""
    data = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique)
    if (not isinstance(data, dict) or set(data) != {"version", "model", "unit", "grippers"}
            or type(data["version"]) is not int or data["version"] != 1
            or data["model"] != MODEL or data["unit"] != "rad"
            or not isinstance(data["grippers"], dict) or set(data["grippers"]) != {"left", "right"}):
        raise ValueError("需要 V1.0 HM 双夹爪标定文件，版本 1，单位 rad")
    return {side: _pair(side, data["grippers"][side]) for side, _, _ in SIDES}


def _save(path, points):
    path = Path(path)
    data = {"version": 1, "model": MODEL, "unit": "rad", "grippers": points}
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", dir=path.parent, encoding="utf-8", delete=False) as f:
        tmp = Path(f.name)
        try:
            json.dump(data, f, allow_nan=False, indent=2)
            f.write("\n")
            f.close()
            load_calibration(tmp)
            tmp.replace(path)
        finally:
            tmp.unlink(missing_ok=True)


def _load_bus():
    # Resolve the same project's helper even when launched via a symlink.
    path = Path(__file__).resolve().parents[2] / "phase2_rviz" / "hm_bus.py"
    spec = importlib.util.spec_from_file_location("hm_bus", path)
    bus = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bus)
    return bus


def _read(bus, sockets):
    q, tau = bus.read_disabled(sockets)  # Refuses any non-standby motor.
    if (len(q) != 16 or len(tau) != 16 or not all(_number(x, 12.5) for x in q)
            or not all(_number(x, bus.PROFILE[i % 8 + 1][3]) for i, x in enumerate(tau))
            or not all(_number(q[i], MAX_ABS_RAD) for _, _, i in SIDES)):
        raise ValueError("16 个电机的反馈不完整、非有限或超出合理范围")
    return q


def _sample(bus, sockets, index):
    samples = []
    for i in range(SAMPLES):
        if i:
            time.sleep(0.02)
        samples.append(_read(bus, sockets)[index])
    if max(samples) - min(samples) > MAX_SPREAD_RAD:
        raise ValueError("夹爪仍在移动或反馈不稳定，请保持静止后重新标定")
    return median(samples)


def calibrate(output, bus, prompt=input):
    """The launcher holds the same exclusive hardware lock as the other HM tools."""
    if (tuple((ch, side) for ch, side, _ in bus.SOURCES) != (("can1", "left"), ("can0", "right"))
            or tuple(bus.IDS) != tuple(range(1, 9)) or set(bus.PROFILE) != set(bus.IDS)):
        raise RuntimeError("HM 总线映射与本机 V1.0 不匹配")
    print("只读标定，不使能电机。请支撑双臂、清空夹爪，手指避开夹持区。")
    print("用手轻移夹爪，选取留有余量的工作位置。不要用力掰动、挤压或碰机械限位。")
    points = {}
    with ExitStack() as stack:
        sockets = {stack.enter_context(bus.connect(ch)): ch for ch, _, _ in bus.SOURCES}
        if select.select(list(sockets), [], [], 0.4)[0]:
            raise RuntimeError("CAN 总线已有通信，请先退出其他控制程序")
        _read(bus, sockets)
        bus.check_profiles(sockets)  # Read RIDs 13, 20, 21, 22 and 23 on both buses.
        for side, label, index in SIDES:
            values = {}
            for key, action in (("closed", "接近闭合"), ("open", "张开")):
                if prompt(f"将{label}夹爪轻移至{action}工作位置，保持静止，按回车采样，其他输入取消  "):
                    raise ValueError("操作已取消")
                if select.select(list(sockets), [], [], 0)[0]:
                    raise RuntimeError("等待时发现其他 CAN 通信，停止标定")
                values[key] = _sample(bus, sockets, index)
                print(f"{label}夹爪{action}  {values[key]:+.5f} rad")
            points[side] = _pair(side, values)
        _read(bus, sockets)
    _save(output, points)
    print(f"已保存双侧工作位置，最终确认 16 个电机均待机。文件 {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        calibrate(args.output, _load_bus())
    except (KeyboardInterrupt, EOFError):
        raise SystemExit("操作已取消，未完成标定") from None
    except (OSError, RuntimeError, ValueError) as exc:
        raise SystemExit(f"标定未完成。{exc}") from None


if __name__ == "__main__":
    main()
