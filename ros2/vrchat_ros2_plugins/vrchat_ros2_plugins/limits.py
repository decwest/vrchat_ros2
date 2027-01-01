"""Signed bounds shared by Gazebo DiffDrive and MecanumDrive."""
import math

LIMIT_TAGS = tuple(f"{side}_{axis}{kind}" for side in ("min", "max")
                   for axis in ("", "linear_", "angular_")
                   for kind in ("velocity", "acceleration"))


def resolve_limits(values):
    """Resolve each side independently. An omitted bound stays unbounded."""
    if not isinstance(values, dict) or set(values).difference(LIMIT_TAGS):
        raise ValueError("Unexpected drive limit settings")
    result = {}
    for key, raw in values.items():
        if isinstance(raw, bool) or not isinstance(raw, (str, int, float)):
            raise ValueError(f"Invalid {key}")
        try:
            value = float(raw)
        except (ValueError, OverflowError) as exc:
            raise ValueError(f"Invalid {key}") from exc
        signed = -value if key.startswith("min_") else value
        if not math.isfinite(value) or signed < 0 or (signed == 0 and key.endswith("acceleration")):
            raise ValueError(f"Invalid {key}: limits must allow braking to zero")
        result[key] = value
    for side in ("min", "max"):
        for kind in ("velocity", "acceleration"):
            generic = f"{side}_{kind}"
            if generic in result:
                value = result.pop(generic)
                for axis in ("linear", "angular"):
                    result.setdefault(f"{side}_{axis}_{kind}", value)
    return result


def read_limits(system):
    values = {}
    for key in LIMIT_TAGS:
        elements = system.findall(key)
        if not elements:
            continue
        if len(elements) != 1 or len(elements[0]) or not (elements[0].text or "").strip():
            raise ValueError(f"Expected one numeric {key}")
        values[key] = elements[0].text
    return resolve_limits(values)
