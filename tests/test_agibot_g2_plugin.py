"""plugin loads in create_bmk; hand presets, robot defaults, rigs, planner activation (no Isaac): run from the
create_bmk checkout   .venv/bin/python -m pytest -q robots/agibot_g2/tests"""
import json

import pytest

from bmkgen import dexhand, robot_api, robot_presets


def test_plugin_offers_the_hands():
    p = robot_api.get("agibot_g2")
    assert set(p.hands) == {"sharpa", "wuji"} and p.hands["wuji"].get("experimental")
    assert robot_api.plugin_for({"hand": "sharpa"}) is p and robot_api.stage_plugin({"hand": "sharpa"}) is None
    assert robot_api.plugin_for(None) is None and robot_api.plugin_for({"preset": "g2"}) is None   # core G2
    r = robot_presets.expand({"preset": "g2_sharpa"})
    assert r["hand"] == "sharpa" and "robot_cfg" not in r and r["platform"] == "g2_crsb_90d"


def test_robot_defaults_and_rig(tmp_path, monkeypatch):
    d = dexhand.apply_to_robot({"hand": "sharpa", "id": "x"}, assets=str(tmp_path))
    assert d["robot_cfg"] == "G2_crsB_90d_sharpa_wbc.json" and d["usd"].startswith(str(tmp_path))
    assert d["provided"]["card"].endswith("robot/G2_crsB_sharpa/robot_card.json")
    mdir = tmp_path / "robot" / "G2_crsB_sharpa"
    mdir.mkdir(parents=True)
    tips = [{"w": w, "tip_below_center_m": 0.02 + w / 4, "x_min_m": -0.03, "open_half_m": w / 2 + 0.01,
             "palm_above_center_m": 0.04} for w in (0.0, 0.04, 0.09)]
    eye = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.15], [0, 0, 0, 1]]
    (mdir / "hand_model.json").write_text(json.dumps({"wmax_m": 0.09, "w_open_m": 0.1, "grip_q_closed": -0.909,
                                                      "sides": {s: {"e2c": eye, "tips": tips} for s in ("right", "left")}}))
    from bmk_robot_agibot_g2 import hands as H
    H._MODEL.clear()
    monkeypatch.setattr(H, "assets_root", lambda: str(tmp_path))
    rig = dexhand.rig("sharpa", "/x.usda", "right", None)
    assert rig["drive_joint"] == "idx72_gripper_r_outer_joint1" and rig["max_width_m"] == 0.09 and rig["push_mm"] == 15.0
    from bmkgen import primitives as PR, rules
    jaw0 = PR.jaw_q(0.05)
    dexhand.activate("sharpa")
    try:
        assert dexhand.ACTIVE == "sharpa" and dexhand.side_rules()["top_max"] == 0.02
        assert abs(PR.jaw_q(0.05) - round(-0.909 * 0.5, 4)) < 1e-9 and rules.GRIPPER_OPEN_HALF_M == pytest.approx(0.055)
    finally:
        dexhand.activate("gripper")
    assert PR.jaw_q(0.05) == jaw0 and dexhand.side_rules() is None and dexhand.top_min_height() is None
