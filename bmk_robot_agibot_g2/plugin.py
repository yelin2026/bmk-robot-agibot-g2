"""create_bmk robot plugin `agibot_g2`: end effectors of the Agibot G2 (crsB 90d body) beyond the 90d jaw gripper.

    robot: {hand: sharpa}                         # G2 + Sharpa Wave hands (or {preset: g2_sharpa})
    robot: {hand: wuji}                           # G2 + Wuji hands, EXPERIMENTAL (or {preset: g2_wuji})
    robot: {plugin: agibot_g2, preset: g2}        # the plain G2 90d gripper (= no robot section at all)

Phase 1 of the split (12-08): the G2 itself (presets, s3 G2 profile, IRM, primitives / oracle_server planner) is still
create_bmk's default robot and lives in the core; this plugin carries the G2 preset values for reference, the hand
presets and the hand layer (hand models, s1b rigs, robot defaults). Phase 2 moves the G2-specific planner parts here.

A hand is driven as a virtual parallel jaw on the G2 gripper interface (genie's 90d drive joint
idx72 / idx32_gripper_*_outer_joint1, 0 open .. -0.909 closed, gripper_*_center_link at the pinch centre), so the G2
planner, oracle, judge hook and genie robot config keep working; create_bmk bmkgen/dexhand.py switches the planner's
end-effector geometry from this plugin's hand model (hand_model.json written by tools/build_g2_*.py).
"""
from __future__ import annotations

import copy
from typing import Optional

from bmkgen.robot_api import RobotPlugin

from . import hands as H


def _g2_preset() -> dict:
    from bmkgen import robot_presets
    return copy.deepcopy(robot_presets.G2)


class AgibotG2(RobotPlugin):
    name = "agibot_g2"
    kinds = ()                       # the G2's stage logic is the core's (phase 1): no stage hooks here
    hands = H.HANDS_PRESETS

    @property
    def presets(self):
        g2 = _g2_preset()
        body = {k: v for k, v in g2.items() if k not in ("robot_cfg", "usd", "urdf")}   # the hand preset fills these
        return {"g2": g2,
                "g2_sharpa": dict(body, id="g2_crsb_90d_sharpa", hand="sharpa"),
                "g2_wuji": dict(body, id="g2_crsb_90d_wuji", hand="wuji")}

    def finalize_project(self, d: dict) -> dict:
        """hand preset: robot_cfg / usd / urdf / provided card unless the project sets them; the hand's drive force for
        oracle / physics unless the project sets one"""
        r = d.get("robot") or {}
        name = str(r.get("hand") or "gripper").lower()
        if name == "gripper":
            return d
        if name not in H.HANDS_PRESETS:
            raise ValueError(f"robot.hand {name!r}: agibot_g2 offers {sorted(H.HANDS_PRESETS)}")
        if H.HANDS_PRESETS[name].get("experimental"):
            import warnings
            warnings.warn(f"robot.hand {name}: experimental ({H.HANDS_PRESETS[name]['experimental']})", stacklevel=2)
        from bmkgen import dexhand
        d["robot"] = dexhand.apply_to_robot(r)
        gf = H.HANDS_PRESETS[name].get("grip_force")
        for sec in ("oracle", "physics"):
            if gf and not (d.get(sec) or {}).get("gripper_force"):
                d[sec] = {**(d.get(sec) or {}), "gripper_force": gf}
        return d

    def hand_model(self, name: str) -> dict:
        return H.model(name)

    def hand_rig(self, name: str, usd: str, side: str = "right", force: Optional[float] = None) -> dict:
        return H.rig(name, usd, side, force)

    def hand_robot_defaults(self, name: str, assets: Optional[str] = None) -> dict:
        return H.robot_defaults(name, assets)


PLUGIN = AgibotG2()
