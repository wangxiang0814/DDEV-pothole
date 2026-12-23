"""Identical physical contact recipe for both E1 experts. Keep the historical R4 identifier."""

from dataclasses import asdict
from .cam import Params

REVISION = "shallow_tandem_3114_v1"


def recipe():
    return dict(
        contact_revision=REVISION,
        geometry=asdict(Params()),
        road_callback="tandem",
        physical_road_geometry_changed=False,
        contact_wrapper="VS_STI_2019_0",
        operating_mode=3114,
    )


def verify_contact(record, callback, result):
    """Reject old or inconsistent contact records before accepting any E1 episode."""
    import json
    from .interface import STEP
    from ..mf52 import TIRE_SHA256

    expected = json.loads(json.dumps(recipe()))
    eng = result.get("engineering") or {}
    plant = eng.get("plant") or {}
    steps = round(result["native"]["final_time_s"] / STEP)
    if not (
        isinstance(record, dict)
        and all(record.get(k) == v for k, v in expected.items())
        and eng.get("profile") == "e1"
        and plant.get("echo_verified") is True
        and plant.get("tire_sha256") == TIRE_SHA256
        and plant.get("mode") == 3114
        and plant.get("pressure_mpa") == 0
        and callback
        and callback == result.get("contact_callback")
        and callback.get("mode") == "tandem"
        and callback.get("interface_valid") is True
        and callback.get("installed") is True
        and not callback.get("error")
        and callback.get("unsupported_queries") == 0
        and callback.get("active_wheel_steps", 0) > 0
        and callback.get("steps") == steps
        and callback.get("query_count") == steps * 16
        and callback.get("physical_road_unchanged") is True
    ):
        raise ValueError("unverified or inconsistent tandem contact")
