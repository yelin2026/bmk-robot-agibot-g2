"""Hand presets of the Agibot G2 (crsB 90d body) for create_bmk: robot files, s1b rig, planner hand model.

sharpa = Sharpa Wave (22 DoF, github sharpa-robotics/sharpa-urdf-usd-xml wave_01, Apache-2.0) on the G2 crsB 90d body,
built by tools/build_g2_sharpa.py into <assets>/robot/G2_crsB_sharpa/. It is driven as a virtual parallel jaw:
thumb tip against the index + middle tips, PhysX mimic joints on the 90d gripper drive joint, so the G2 gripper
interface (drive joint names, 0 open .. -0.909 closed, primitives.jaw_q(width), gripper_*_center_link, the bmk hook's
open / closed and held tests) stays the same. Ring / pinky stay curled. A policy that wants all 22 joints per hand
needs a genie robot config of its own (not part of this preset).

wuji = genie's official G2 + Wuji hands (robot/G2_crsB_wuji of the Genie Sim assets), same pinch-jaw interface
(tools/build_g2_wuji.py). EXPERIMENTAL: the jaw opens only ~5.4 cm, objects lower than ~5.4 cm cannot be top-grasped,
and the s1b top-grasp rig does not close on the object (projects set physics.allow_unverified_grasp).
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Optional

HANDS_PRESETS = {
    "sharpa": {
        "robot_dir": "robot/G2_crsB_sharpa",
        "robot_cfg": "G2_crsB_90d_sharpa_wbc.json",     # genie robot_type_mapping -> G2_crsB_90d (same joints)
        "usd": "robot/G2_crsB_sharpa/robot_full_body_collision.usda",
        "urdf": "robot/G2_crsB_sharpa/G2_crsB_sharpa.urdf",
        "card": "robot/G2_crsB_sharpa/robot_card.json",
        "model": "robot/G2_crsB_sharpa/hand_model.json",
        "links": {"right": {"base": "hand_r/right_hand_C_MC",
                            "pads": ["hand_r/right_thumb_DP", "hand_r/right_index_DP"]},
                  "left": {"base": "hand_l/left_hand_C_MC",
                           "pads": ["hand_l/left_thumb_DP", "hand_l/left_index_DP"]}},
        "kind": "dex_pinch",
        "grip_force": 15.0,          # drive maxForce (90d gripper default 4: the mimic chain divides it over 13 joints)
        "side_top_max_m": 0.02,      # level side grasp: object top at most this far above the centre (hand body above)
    },
    # genie's official G2 + Wuji hands (robot/G2_crsB_wuji), same pinch-jaw interface (tools/build_g2_wuji.py)
    "wuji": {
        "experimental": "G2 + Wuji: 5.4 cm jaw, no top grasp below ~5.4 cm, s1b top-grasp rig does not close",
        "robot_dir": "robot/G2_crsB_wuji_pinch",
        "robot_cfg": "G2_crsB_90d_wuji_wbc.json",
        "usd": "robot/G2_crsB_wuji_pinch/robot.usda",
        "urdf": "robot/G2_crsB_wuji_pinch/G2_crsB_wuji_pinch.urdf",
        "card": "robot/G2_crsB_wuji_pinch/robot_card.json",
        "model": "robot/G2_crsB_wuji_pinch/hand_model.json",
        "links": {"right": {"base": "hand_r_base_link", "pads": ["hand_r_thumb_link4", "hand_r_index_link4"]},
                  "left": {"base": "hand_l_base_link", "pads": ["hand_l_thumb_link4", "hand_l_index_link4"]}},
        "camera_list": ["/genie/head_link3/Head_Front_Camera", "/genie/hand_l_base_link/Left_Camera",
                        "/genie/hand_r_base_link/Right_Camera"],
        "kind": "dex_pinch",
        "grasp_push_mm": 25.0,       # C-grasp: thumb and fingers touch at different times (s1b toy box side grasp 19.2 mm, held, 0.02 mm slip)
        "grip_force": 1.0,           # Wuji: the compliant mimic only stalls the drive on the object with a weak drive (T3a 12-07)
        "side_top_max_m": None,
    },
}

DATA = Path(__file__).resolve().parent / "data" / "dexhand"     # pinch synergy tables (inputs of tools/build_g2_*.py)


def assets_root() -> str:
    try:
        from bmkgen import sitecfg
        return str(sitecfg.get("paths.assets_root"))
    except Exception:  # noqa: BLE001
        return os.path.expanduser(os.environ.get("GENIE_SIM_ASSETS", "~/genie_sim_assets"))


def robot_defaults(name: str, assets: Optional[str] = None) -> dict:
    """project robot fields of a hand preset (host paths)"""
    h = HANDS_PRESETS[name]
    a = (assets or assets_root()).rstrip("/")
    out = {"robot_cfg": h["robot_cfg"], "usd": f"{a}/{h['usd']}", "urdf": f"{a}/{h['urdf']}",
           "provided": {"card": f"{a}/{h['card']}"}}
    if h.get("camera_list"):
        out["camera_list"] = list(h["camera_list"])
    return out


_MODEL = {}


def model(name: str, assets: Optional[str] = None) -> dict:
    """hand_model.json of the built robot (tools/build_g2_*.py): wmax_m, w_open_m, grip_q_closed, sides.<side>.{e2c,
    tips, fit, hold}"""
    h = HANDS_PRESETS[name]
    p = Path(assets or assets_root()) / h["model"]
    k = str(p)
    if k not in _MODEL:
        if not p.exists():          # inside the container / on a sim host the assets root is mapped
            for alt in ("/geniesim_assets", os.environ.get("BMKGEN_ASSETS_ROOT", "")):
                if alt and (Path(alt) / h["model"]).exists():
                    p = Path(alt) / h["model"]
                    break
        _MODEL[k] = json.loads(p.read_text())
    return _MODEL[k]


def rig(name: str, usd: str, side: str = "right", force: Optional[float] = None) -> dict:
    """s1b gripper rig (bmkgen.physics_tests) of the hand"""
    h = HANDS_PRESETS[name]
    s = "r" if side.startswith("r") else "l"
    L = h["links"]["right" if s == "r" else "left"]
    return {"usd": usd, "arm": "right" if s == "r" else "left",
            "drive_joint": f"idx{72 if s == 'r' else 32}_gripper_{s}_outer_joint1",
            "center_link": f"gripper_{s}_center_link", "base_link": L["base"], "pad_links": list(L["pads"]),
            "robot_base_link": "base_link", "max_width_m": float(model(name)["wmax_m"]),
            "drive_max_force": float(force if force is not None else h["grip_force"]),
            "side_top_max_m": h.get("side_top_max_m"),
            # thumb and fingers do not reach the object at the same instant (pinch, not a parallel linkage): the
            # closing push of a hand grasp is allowed up to 15 mm (jaw: rules.PHYS_GRASP_PUSH_MM 10; 12-07 s1b cola
            # top grasp 11.2 mm, then held with 0.7 mm slip)
            "push_mm": float(h.get("grasp_push_mm", 15.0))}
