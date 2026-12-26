import re
import math
from pathlib import Path
import yaml
from .geometry import Adapter


def _valid_scalar(value):
    return type(value) in (str, bool, int, float) and not (type(value) is float and not math.isfinite(value))


def _valid_param_value(value):
    if _valid_scalar(value):
        return True
    if isinstance(value, list) and value:
        first_type = type(value[0])
        return all(type(item) is first_type and _valid_scalar(item) for item in value)
    return False


def load_source(path):
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    if not isinstance(cfg, dict) or cfg.get("schema_version") != 1:
        raise ValueError("unsupported source schema")
    if not isinstance(cfg["source"]["simulated"], bool) or not isinstance(cfg["extrinsic"]["calibrated"], bool):
        raise ValueError("simulated/calibrated must be booleans")
    for item in cfg["source"]["launches"]:
        if not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]*", item["package"]):
            raise ValueError("invalid package")
        fname = item["file"]
        if not (fname.endswith(".launch.py") or fname.endswith(".launch.xml") or fname.endswith(".launch")) or ".." in Path(fname).parts:
            raise ValueError("invalid launch file")
        if not isinstance(item.get("args", {}), dict):
            raise ValueError("launch args must be a mapping")
    nodes = cfg["source"].get("nodes", [])
    if not isinstance(nodes, list):
        raise ValueError("source nodes must be a list")
    names = set()
    for item in nodes:
        if not isinstance(item, dict):
            raise ValueError("source node must be a mapping")
        for key in ("package", "name"):
            if not isinstance(item.get(key), str) or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]*", item[key]):
                raise ValueError("invalid source node " + key)
        if item["name"] in names:
            raise ValueError("duplicate source node name")
        names.add(item["name"])
        if not isinstance(item.get("executable"), str) or not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.-]*", item["executable"]):
            raise ValueError("invalid source node executable")
        params = item.get("params", {})
        if not isinstance(params, dict):
            raise ValueError("source node params must be a mapping")
        for key, value in params.items():
            if not isinstance(key, str) or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]*", key):
                raise ValueError("invalid source node parameter name")
            if not _valid_param_value(value):
                raise ValueError("source node parameters must be finite scalars or uniform non-empty scalar lists")
    for key in ("world_frame", "body_frame"):
        if not isinstance(cfg["input"][key], str) or not cfg["input"][key]:
            raise ValueError("missing frame")
    if not isinstance(cfg["world_alignment"]["verified"], bool):
        raise ValueError("world_alignment.verified must be boolean")
    Adapter(cfg)
    return cfg
