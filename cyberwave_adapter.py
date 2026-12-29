"""Optional Cyberwave twin mirror. Requires the user's own CYBERWAVE_API_KEY
and `pip install cyberwave`. The core simulation never needs this module,
and no key is stored in this repository."""
import os

def mirror_pose(x, y, yaw_deg, registry_id="the-robot-studio/so101"):
    if not os.environ.get("CYBERWAVE_API_KEY"):
        return {"mirrored": False, "reason": "CYBERWAVE_API_KEY not set (local twin only)"}
    from cyberwave import Cyberwave  # optional dependency
    cw = Cyberwave()
    cw.affect("simulation")
    twin = cw.twin(registry_id)
    twin.edit_position(x=x, y=y, z=0.0)
    twin.edit_rotation(yaw=yaw_deg)
    return {"mirrored": True, "registry_id": registry_id}

if __name__ == "__main__":
    print(mirror_pose(1.8, 1.8, 0))
