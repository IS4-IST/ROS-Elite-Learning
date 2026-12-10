"""Reads one section of configs.yaml for the planner test scripts.

    from planning_config import load_section
    cfg, cfg_dir = load_section("scenes", DEFAULTS)

Every script takes an optional --config PATH (default: configs.yaml next to the
scripts). Missing keys take the defaults given by the script, unknown keys are
reported (usually a typo), and path() resolves paths relative to the config file.
"""
import argparse
import copy
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


class Section(dict):
    """A dict whose keys can also be read as attributes: cfg.num_scenes."""

    def __getattr__(self, key):
        try:
            return self[key]
        except KeyError as e:
            raise AttributeError(key) from e


def _merge(defaults, given, where, unknown):
    out = Section(copy.deepcopy(defaults))
    for key, value in (given or {}).items():
        if key not in defaults:
            unknown.append(f"{where}.{key}")
            out[key] = value
        elif isinstance(defaults[key], dict) and isinstance(value, dict):
            out[key] = _merge(defaults[key], value, f"{where}.{key}", unknown)
        else:
            out[key] = value
    for key, value in out.items():
        if isinstance(value, dict) and not isinstance(value, Section):
            out[key] = Section(value)
    return out


def load_section(section, defaults, description=""):
    ap = argparse.ArgumentParser(description=description,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(HERE / "configs.yaml"),
                    help="settings file (default: configs.yaml next to this script)")
    args = ap.parse_args()
    path = Path(args.config).resolve()
    if not path.is_file():
        sys.exit(f"config file not found: {path}")
    try:
        import yaml
    except ImportError:
        sys.exit("PyYAML is needed to read the config: pip install pyyaml")
    try:
        data = yaml.safe_load(path.read_text()) or {}
    except yaml.YAMLError as e:
        sys.exit(f"{path} is not valid YAML:\n{e}")
    if section not in data:
        sys.exit(f"{path} has no '{section}:' section")
    unknown = []
    cfg = _merge(defaults, data[section], section, unknown)
    if unknown:
        print(f"warning: unknown setting(s) in {path.name}, ignored: {', '.join(unknown)}")
    cfg["_config_file"] = str(path)
    return cfg, path.parent


def path(value, base):
    """A path from the config, relative to the config file's folder; None stays None."""
    if value is None:
        return None
    p = Path(str(value)).expanduser()
    return (p if p.is_absolute() else base / p).resolve()


def _plain(v):
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items() if not str(k).startswith("_")}
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    if hasattr(v, "item"):          # numpy scalar
        return v.item()
    if isinstance(v, Path):
        return str(v)
    return v


def save_section(cfg, file):
    """Write the settings actually used, for the record."""
    import yaml
    Path(file).write_text(f"# settings used, from {cfg.get('_config_file')}\n" +
                          yaml.safe_dump(_plain(cfg), sort_keys=False))
