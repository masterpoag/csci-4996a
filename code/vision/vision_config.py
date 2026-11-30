"""
Reads config/vision.yaml and checks it for mistakes.

    from vision.vision_config import conf_threshold, camera_settings
    conf_threshold("UGV")        # detection cutoff for the ground vehicle
    camera_settings("UAV")       # camera profile for the drone

The vehicle comes from the AVC_VEHICLE environment variable (UAV or UGV) unless you pass it.
Set AVC_VISION_CONFIG to point at a different config file.
"""
import os
from pathlib import Path

import yaml

__all__ = [
    "CONFIG_PATH", "REPO_ROOT", "BACKENDS", "load", "current_vehicle", "conf_threshold",
    "confirm_rule", "min_threshold", "weights_path", "image_size", "backend_name",
    "device", "color_settings", "filter_settings", "tracking_settings", "camera_settings", "VEHICLES", "main",
]
VEHICLES = ("UAV", "UGV", "default")

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = Path(os.environ.get("AVC_VISION_CONFIG", REPO_ROOT / "config" / "vision.yaml"))
BACKENDS = ("yolo", "color")

_cfg = None


# loads the config once and keeps it, reload reads the file again
def load(reload=False):
    global _cfg
    if _cfg is None or reload:
        with open(CONFIG_PATH, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        _check(cfg)
        _cfg = cfg
    return _cfg


# raises an error with a readable message if something in the config is wrong
def _check(cfg):
    conf = cfg.get("confidence") or {}
    if "default" not in conf:
        raise ValueError(f"{CONFIG_PATH}: 'confidence' needs a 'default' value")
    values = dict(conf)
    for veh, colors in (cfg.get("color_overrides") or {}).items():
        for color, t in (colors or {}).items():
            values[f"{veh}/{color}"] = t
    for name, t in values.items():
        if not isinstance(t, (int, float)) or not 0 <= t <= 1:
            raise ValueError(f"{CONFIG_PATH}: confidence for {name} must be a number from 0 to 1, got {t!r}")

    confirm = cfg.get("confirm") or {}
    if confirm and "default" not in confirm:
        raise ValueError(f"{CONFIG_PATH}: 'confirm' needs a 'default' entry")
    for veh, rule in confirm.items():
        where = f"{CONFIG_PATH}: confirm/{veh}"
        if not isinstance(rule, dict) or set(rule) != {"min_conf", "frames", "window"}:
            raise ValueError(f"{where} must have exactly min_conf, frames and window, got {rule!r}")
        m, f, w = rule["min_conf"], rule["frames"], rule["window"]
        if not isinstance(m, (int, float)) or not 0 <= m <= 1:
            raise ValueError(f"{where}: min_conf must be a number from 0 to 1, got {m!r}")
        if not (isinstance(f, int) and isinstance(w, int) and 1 <= f <= w):
            raise ValueError(f"{where}: frames and window must be whole numbers with 1 <= frames <= window, got {f!r}, {w!r}")
        detect = conf.get(veh, conf["default"])
        if m < detect:
            raise ValueError(f"{where}: min_conf {m} is below the detection cutoff {detect}; it must be the same or higher")

    det = cfg.get("detector") or {}
    if det.get("backend", "yolo") not in BACKENDS:
        raise ValueError(f"{CONFIG_PATH}: detector/backend must be one of {BACKENDS}, got {det.get('backend')!r}")

    imgsz = (cfg.get("model") or {}).get("imgsz", 640)
    sizes = imgsz.values() if isinstance(imgsz, dict) else [imgsz]
    if isinstance(imgsz, dict) and "default" not in imgsz:
        raise ValueError(f"{CONFIG_PATH}: model/imgsz per vehicle needs a 'default' entry")
    for s in sizes:
        if not isinstance(s, int) or s < 32 or s % 32:
            raise ValueError(f"{CONFIG_PATH}: model/imgsz must be a multiple of 32 (e.g. 640, 960, 1280), got {s!r}")

    if cfg.get("color_backend") is not None:
        _check_color_backend(cfg["color_backend"])
    if cfg.get("filters") is not None:
        _check_filters(cfg["filters"])
    if cfg.get("tracking") is not None:
        _check_tracking(cfg["tracking"])
    if cfg.get("camera") is not None:
        _check_camera(cfg["camera"])


# checks a list of hsv [low, high] ranges
def _check_ranges(colors, where):
    if not isinstance(colors, dict) or not colors:
        raise ValueError(f"{where} must list at least one color")
    limits = (179, 255, 255)
    for name, pairs in colors.items():
        here = f"{where}/{name}"
        if not isinstance(pairs, list) or not pairs:
            raise ValueError(f"{here} must be a list of [low, high] pairs")
        for pair in pairs:
            ok = (isinstance(pair, list) and len(pair) == 2
                  and all(isinstance(p, list) and len(p) == 3 and all(isinstance(v, int) for v in p) for p in pair))
            if not ok:
                raise ValueError(f"{here}: each entry must be [[H, S, V], [H, S, V]], got {pair!r}")
            lo, hi = pair
            for i, top in enumerate(limits):
                if not 0 <= lo[i] <= hi[i] <= top:
                    raise ValueError(f"{here}: {pair!r} is out of range (H 0-179, S and V 0-255, low <= high)")


# checks that a value is a number inside the given range
def _num(value, where, lo=None, hi=None):
    if not isinstance(value, (int, float)) or isinstance(value, bool) or \
            (lo is not None and value < lo) or (hi is not None and value > hi):
        rng = f" from {lo} to {hi}" if hi is not None else (f" >= {lo}" if lo is not None else "")
        raise ValueError(f"{where} must be a number{rng}, got {value!r}")


# checks the filters section
def _check_filters(f):
    where = f"{CONFIG_PATH}: filters"
    shape = f.get("shape") or {}
    _num(shape.get("min_aspect"), f"{where}/shape/min_aspect", 0.0)
    maxa = shape.get("max_aspect")
    if isinstance(maxa, dict):
        if "default" not in maxa:
            raise ValueError(f"{where}/shape/max_aspect per vehicle needs a 'default' entry")
        for veh, v in maxa.items():
            _num(v, f"{where}/shape/max_aspect/{veh}", 0.1)
            if shape["min_aspect"] > v:
                raise ValueError(f"{where}/shape: min_aspect must be <= max_aspect/{veh}")
    else:
        _num(maxa, f"{where}/shape/max_aspect", 0.1)
        if shape["min_aspect"] > maxa:
            raise ValueError(f"{where}/shape: min_aspect must be <= max_aspect")
    if f.get("overlap") is not None:
        _num((f["overlap"] or {}).get("min_inside"), f"{where}/overlap/min_inside", 0.0, 1.0)
    color = f.get("color") or {}
    _num(color.get("min_fraction"), f"{where}/color/min_fraction", 0.0, 1.0)
    _num(color.get("shrink"), f"{where}/color/shrink", 0.0, 0.45)
    tint = color.get("black_max_blue_tint")
    if tint is not None:
        if not isinstance(tint, dict) or "default" not in tint:
            raise ValueError(f"{where}/color/black_max_blue_tint must be per vehicle with a 'default' entry "
                             f"(null = off), got {tint!r}")
        for veh, v in tint.items():
            if v is not None:
                _num(v, f"{where}/color/black_max_blue_tint/{veh}", -255, 255)
    _check_ranges(color.get("ranges"), f"{where}/color/ranges")


# checks the tracking section
def _check_tracking(t):
    where = f"{CONFIG_PATH}: tracking"
    if not isinstance(t.get("max_missed"), int) or t["max_missed"] < 0:
        raise ValueError(f"{where}/max_missed must be a whole number >= 0, got {t.get('max_missed')!r}")
    _num(t.get("match_distance"), f"{where}/match_distance", 0.1)


# checks the camera section
def _check_camera(c):
    where = f"{CONFIG_PATH}: camera"
    _num(c.get("die_size_m"), f"{where}/die_size_m", 0.01, 2.0)
    profiles = c.get("profiles") or {}
    for name, p in profiles.items():
        p = p or {}
        _num(p.get("hfov_deg"), f"{where}/profiles/{name}/hfov_deg", 10, 170)
        for key in ("width", "height", "fps"):
            if key in p and (not isinstance(p[key], int) or p[key] <= 0):
                raise ValueError(f"{where}/profiles/{name}/{key} must be a whole number > 0, got {p[key]!r}")
        if "fourcc" in p and (not isinstance(p["fourcc"], str) or len(p["fourcc"]) != 4):
            raise ValueError(f"{where}/profiles/{name}/fourcc must be 4 letters like MJPG, got {p['fourcc']!r}")
    use = c.get("use") or {}
    if "default" not in use:
        raise ValueError(f"{where}/use needs a 'default' entry")
    for veh, name in use.items():
        if name not in profiles:
            raise ValueError(f"{where}/use/{veh}: no profile named {name!r} (have {list(profiles)})")


# checks the color_backend section
def _check_color_backend(cb):
    where = f"{CONFIG_PATH}: color_backend"
    if not isinstance(cb, dict):
        raise ValueError(f"{where} must be a mapping")
    for key in ("brightness", "kernel", "min_area_px"):
        if not isinstance(cb.get(key), int) or cb[key] < 0:
            raise ValueError(f"{where}/{key} must be a whole number >= 0, got {cb.get(key)!r}")
    if cb["kernel"] < 1:
        raise ValueError(f"{where}/kernel must be at least 1")
    aspect = cb.get("aspect")
    if not (isinstance(aspect, list) and len(aspect) == 2
            and all(isinstance(a, (int, float)) and a > 0 for a in aspect) and aspect[0] <= aspect[1]):
        raise ValueError(f"{where}/aspect must be [low, high] with 0 < low <= high, got {aspect!r}")
    fill = cb.get("min_fill")
    if not isinstance(fill, (int, float)) or not 0 <= fill <= 1:
        raise ValueError(f"{where}/min_fill must be a number from 0 to 1, got {fill!r}")
    _check_ranges(cb.get("colors"), f"{where}/colors")


# vehicle from the avc_vehicle environment variable, or default if it isn't set
def current_vehicle():
    v = os.environ.get("AVC_VEHICLE", "").strip().upper()
    return v if v in ("UAV", "UGV") else "default"


# detection cutoff for a vehicle, and for one color if it has its own
def conf_threshold(vehicle=None, color=None):
    cfg = load()
    vehicle = vehicle or current_vehicle()
    t = cfg["confidence"].get(vehicle, cfg["confidence"]["default"])
    if color:
        overrides = (cfg.get("color_overrides") or {}).get(vehicle) or {}
        t = overrides.get(color, t)
    return float(t)


# how many good frames it takes to confirm a die
def confirm_rule(vehicle=None):
    cfg = load()
    vehicle = vehicle or current_vehicle()
    rules = cfg.get("confirm") or {}
    rule = rules.get(vehicle, rules.get("default"))
    if rule is None:
        raise KeyError(f"{CONFIG_PATH}: no 'confirm' settings")
    return {"min_conf": float(rule["min_conf"]), "frames": int(rule["frames"]), "window": int(rule["window"])}


# lowest cutoff for a vehicle across all colors
def min_threshold(vehicle=None):
    cfg = load()
    vehicle = vehicle or current_vehicle()
    overrides = (cfg.get("color_overrides") or {}).get(vehicle) or {}
    return min([conf_threshold(vehicle)] + [float(t) for t in overrides.values()])


# full path to the model weights
def weights_path():
    p = Path(load()["model"]["weights"])
    return p if p.is_absolute() else REPO_ROOT / p


# model input size for a vehicle
def image_size(vehicle=None):
    imgsz = load()["model"].get("imgsz", 640)
    if isinstance(imgsz, dict):
        vehicle = vehicle or current_vehicle()
        imgsz = imgsz.get(vehicle, imgsz["default"])
    return int(imgsz)


# which detector backend to use, yolo or color
def backend_name():
    return (load().get("detector") or {}).get("backend", "yolo")


# device for yolo: none lets it pick, or cpu, or a gpu number
def device():
    return (load().get("detector") or {}).get("device")


# settings for the color-only backend
def color_settings():
    cb = load().get("color_backend")
    if cb is None:
        raise KeyError(f"{CONFIG_PATH}: no 'color_backend' settings")
    return {
        "brightness": int(cb["brightness"]),
        "kernel": int(cb["kernel"]),
        "min_area_px": int(cb["min_area_px"]),
        "aspect": (float(cb["aspect"][0]), float(cb["aspect"][1])),
        "min_fill": float(cb["min_fill"]),
        "colors": {str(name): [(tuple(lo), tuple(hi)) for lo, hi in pairs] for name, pairs in cb["colors"].items()},
    }


# filter settings for one vehicle, or none if the config has no filters
def filter_settings(vehicle=None):
    f = load().get("filters")
    if f is None:
        return None
    s, c = f["shape"], f["color"]
    maxa = s["max_aspect"]
    if isinstance(maxa, dict):
        maxa = maxa.get(vehicle or current_vehicle(), maxa["default"])
    tint = c.get("black_max_blue_tint") or {}
    tint = tint.get(vehicle or current_vehicle(), tint.get("default"))
    return {
        "overlap_min_inside": float((f.get("overlap") or {}).get("min_inside", 0)) if f.get("overlap") else None,
        "max_aspect": float(maxa),
        "min_aspect": float(s["min_aspect"]),
        "skip_at_edge": bool(s.get("skip_at_edge", True)),
        "min_fraction": float(c["min_fraction"]),
        "shrink": float(c["shrink"]),
        "black_max_blue_tint": None if tint is None else float(tint),
        "ranges": {str(name): [(tuple(lo), tuple(hi)) for lo, hi in pairs] for name, pairs in c["ranges"].items()},
    }


# settings for following dice between frames
def tracking_settings():
    t = load().get("tracking") or {}
    return {"max_missed": int(t.get("max_missed", 5)), "match_distance": float(t.get("match_distance", 1.5))}


# camera profile for a vehicle, or a profile picked by name
def camera_settings(vehicle=None, profile=None):
    c = load().get("camera") or {}
    profiles = c.get("profiles") or {"webcam": {"hfov_deg": 70.0}}
    if profile is None:
        use = c.get("use") or {"default": next(iter(profiles))}
        profile = use.get(vehicle or current_vehicle(), use["default"])
    if profile not in profiles:
        raise KeyError(f"{CONFIG_PATH}: no camera profile named {profile!r} (have {list(profiles)})")
    p = profiles[profile]
    return {
        "name": profile,
        "hfov_deg": float(p["hfov_deg"]),
        "die_size_m": float(c.get("die_size_m", 0.1524)),
        "capture": {k: p[k] for k in ("width", "height", "fps", "fourcc") if k in p},  # only used for webcams
        "realsense": dict(c.get("realsense") or {}),
    }


# prints the settings for every vehicle, to check the config
def main():
    print("config :", CONFIG_PATH)
    print("weights:", weights_path(), "(found)" if weights_path().exists() else "(MISSING)")
    print("backend:", backend_name(), "| device:", device())
    print("vehicle:", current_vehicle())
    for veh in ("UAV", "UGV", "default"):
        per_color = {c: conf_threshold(veh, c) for c in ("die_black", "die_blue", "die_red", "die_yellow")}
        print(f"  {veh:<8} {conf_threshold(veh):.2f}  {per_color}")
        if (load().get("confirm") or {}):
            print(f"  {'':<8} confirm: {confirm_rule(veh)}")
        print(f"  {'':<8} imgsz {image_size(veh)}, camera {camera_settings(veh)['name']} "
              f"(hfov {camera_settings(veh)['hfov_deg']} deg)")
    for veh in ("UAV", "UGV"):
        fs = filter_settings(veh)
        if fs:
            print(f"filters {veh}: aspect {fs['min_aspect']}-{fs['max_aspect']}, color fraction >= {fs['min_fraction']}, "
                  f"same-color overlap {fs['overlap_min_inside'] or 'off'}, "
                  f"black max blue tint {fs['black_max_blue_tint'] if fs['black_max_blue_tint'] is not None else 'off'}")
    print("tracking:", tracking_settings())


if __name__ == "__main__":
    main()
