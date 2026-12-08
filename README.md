# bmk-robot-agibot-g2

Robot plugin `agibot_g2` for **create_bmk** (generative BMK pipeline, `bmkgen`): the **Agibot G2** (crsB 90d body)
with its end effectors

| `robot.hand` | end effector | status |
|---|---|---|
| (none) / `gripper` | 90d parallel jaw gripper | create_bmk's default robot (phase 1: its planner is still in the core) |
| `sharpa` | Sharpa Wave 22-DoF hands, driven as a pinch jaw | supported |
| `wuji` | genie's G2 + Wuji hands, driven as a pinch jaw | **experimental** (see Notes) |

The hands are driven as a **virtual parallel jaw**: thumb tip against the index + middle tips; the thumb / index /
middle joints are PhysX mimic joints of genie's 90d gripper drive joint (`idx72` / `idx32_gripper_*_outer_joint1`,
0 open .. -0.909 closed), ring / pinky held curled, `gripper_*_center_link` at the pinch centre. So genie_sim, the
genie robot config, create_bmk's G2 planner / reference solution and the BMK judge hook all keep working; create_bmk
switches the planner's end-effector geometry (finger depth, palm, opening, pinch centre, side-grasp rules) from this
plugin's hand model.

This repo holds code and small data only. **No robot USD / URDF / mesh is included** (the Genie Sim assets and the
hand models have their own licenses): download them and build the robots with the scripts here.

```
bmk_robot_agibot_g2/            the plugin package
  plugin.py                     presets g2 / g2_sharpa / g2_wuji, project finalisation (hand files, grip forces)
  hands.py                      hand presets: robot files, links, forces, side-grasp limit; s1b rig; hand_model.json
  data/dexhand/*.json           pinch synergy tables per hand and side (inputs of the build scripts)
  curobo_env.py, curobo_planner.py   cuRobo world from a task USD (cuboids / meshes) + R1 Pro robot cfg, MotionGen process
  curobo_s5_env.py                   cuRobo voxel-shell world / kinematics for layout pre-checks
  data/r1pro_curobo_spheres.json, data/r1pro.json   R1 Pro collision spheres and robot config used by the above
                                COPIES of bmk-robot-galaxea-r1pro (so this repo can be used alone); keep both in sync
tools/
  build_g2_sharpa.py            G2 crsB 90d + Sharpa Wave -> robot/G2_crsB_sharpa/ + genie robot cfg
  build_g2_wuji.py              genie G2_crsB_wuji -> robot/G2_crsB_wuji_pinch/ + genie robot cfg (experimental)
  hand_synergy.py, sharpa_synergy.py   recompute the synergy tables (only to change the pinch model)
  hand_fk.py, sharpa_fk.py, hand_specs.py   hand kinematics used by the above
  curobo_spheres.py             R1 Pro cuRobo spheres export (copy of bmk-robot-galaxea-r1pro)
  hand_subtests.py              Isaac sub-tests: load, drive sweep vs the mimic model, s1b hold / carry with the rig
projects/                       project templates: dex_* (Sharpa: GRS-1/2/3, PLC-1/2/3), wuji_* (Wuji)
examples/site.example.yaml      EXAMPLE site config (hosts / paths are placeholders)
tests/test_agibot_g2_plugin.py            plugin loads, presets, robot defaults, rig, planner activation (no Isaac)
```

## 1. Install into create_bmk

```bash
cd create_bmk
git submodule update --init robots/agibot_g2          # already listed in .gitmodules
# or a checkout elsewhere:  export BMKGEN_ROBOT_PLUGINS=/path/to/bmk-robot-agibot-g2
.venv/bin/python -m pytest -q robots/agibot_g2/tests
```

Without this plugin create_bmk still runs the G2 with the 90d gripper; `robot.hand: sharpa | wuji` needs it.

## 2. Robot assets: download and build

| input | source | license | goes to |
|---|---|---|---|
| G2 crsB 90d robot (USD) and G2_crsB_wuji (USD) | Hugging Face dataset `agibot-world/GenieSimAssets` (`robot/G2_crsB_90d`, `robot/G2_crsB_wuji`) | Genie Sim assets license | `<assets_root>/robot/` |
| G2 URDFs + genie robot configs (`G2_crsB_90D`, `G2_crsB_wuji`, `G2_crsB_90d_wbc.json`) | genie_sim repository, `source/geniesim_benchmark/src/geniesim_benchmark/app/robot_cfg/` | genie_sim license | your genie_sim checkout |
| Sharpa Wave hands (URDF / USD / meshes) | github `sharpa-robotics/sharpa-urdf-usd-xml`, `wave_01` | Apache-2.0 | `<assets_root>/robot/sharpa_wave_01/` |

`<assets_root>` is create_bmk's `paths.assets_root` (`/geniesim_assets` in the Isaac container), `<genie_sim>` its
`paths.genie_sim`. Then build (any python with numpy / scipy / pxr, e.g. the create_bmk .venv):

```bash
# G2 + Sharpa: robot/G2_crsB_sharpa/{robot_full_body_collision.usda, G2_crsB_sharpa.urdf, hand_model.json, robot_card.json}
#              + <genie_sim>/.../robot_cfg/G2_crsB_90d_sharpa_wbc.json
python tools/build_g2_sharpa.py --assets <assets_root> --genie <genie_sim> \
    --synergy-dir bmk_robot_agibot_g2/data/dexhand --card-template <a G2 90d robot_card.json from create_bmk s3>
# G2 + Wuji (experimental): robot/G2_crsB_wuji_pinch/{robot.usda, G2_crsB_wuji_pinch.urdf, hand_model.json, robot_card.json}
#              + <genie_sim>/.../robot_cfg/G2_crsB_90d_wuji_wbc.json
python tools/build_g2_wuji.py --assets <assets_root> --genie-cfg <genie_sim>/source/geniesim_benchmark/src/geniesim_benchmark/app/robot_cfg \
    --synergy-dir bmk_robot_agibot_g2/data/dexhand --card-template <a G2 90d robot_card.json>
# check in Isaac (optional): load, drive sweep, hold
<isaac python> tools/hand_subtests.py --usd <assets_root>/robot/G2_crsB_sharpa/robot_full_body_collision.usda --out /tmp/hs --hand sharpa
```

The genie robot configs these scripts write (`G2_crsB_90d_sharpa_wbc.json`, `G2_crsB_90d_wuji_wbc.json`) are already
committed in genie_sim_maxinsights (`source/geniesim_benchmark/src/geniesim_benchmark/app/robot_cfg/`, commit ae3bd24):
with that genie_sim you only need the robot assets; rerunning the scripts rewrites the same files.

The `--card-template` card is `<out>/artifacts/s3_robot/robot_card.json` of any create_bmk project with the default
G2 (the hand's card reuses its reach grids). The genie robot config is (re)written into your genie_sim checkout: copy it to the genie_sim copy
your sim hosts run. The synergy tables in `data/dexhand/` are the tested ones; recompute them only to
change the pinch model (`tools/hand_synergy.py <sharpa|wuji> <right|left> <out>`, `tools/sharpa_synergy.py`).

## 3. Use it in your BMK scene

```yaml
name: my_scene_pick_sharpa
out: "{assets_root}/bmkgen_out/my_bmks/my_scene_pick_sharpa"
scene:
  usd: "{assets_root}/background/my_scene/background.usda"
assets:
  - {id: apple, path: "{assets_root}/objects/.../apple.usd"}
robot:
  hand: sharpa                 # or {preset: g2_sharpa}; wuji = experimental
  id: g2_crsb_90d_sharpa
  platform: g2_crsb_90d
  mobile: true
tasks:
  templates: []
  capability:
    - {id: grs1, template: place_on, src: <surface>, dst: <surface>, bind: {obj: apple},
       zh: ["..."], en: ["Pick up the apple and put it on the counter."]}
layout: {per_task: 6, min_layouts: 5, n_try: 3000}
```

The hand preset fills `robot_cfg`, `usd`, `urdf`, `provided.card` (and the Wuji camera list) unless you set them, and
the hand's drive force for `oracle.gripper_force` / `physics.gripper_force`. Every create_bmk stage then runs as for
the G2 (genie_sim s7-s11 included): s1b uses the hand rig, s5 / s8 plan with the hand geometry, the oracle stops a
dexterous-hand place at touchdown. Templates in `projects/` use our store sandbox scene; swap scene, assets and the
surface names of your s2 `scene_meta`.

```bash
.venv/bin/python -m bmkgen.cli run projects/my_scene_pick_sharpa.yaml
```

## Notes

- Sharpa: level side grasps keep the hand body above the object (object top at most 2 cm above the pinch centre);
  thumb and fingers touch at different instants, so s1b allows up to 15 mm closing push.
- **Wuji (experimental)**: the pinch opens only ~5.4 cm in Isaac; objects lower than ~5.4 cm cannot be top-grasped
  (fingertips hit the support); level grasps must close along the object's narrow axis; the s1b top-grasp rig does
  not close on the object, so its projects set `physics.allow_unverified_grasp: true`; weak drive (1 N) because the
  compliant mimic only stalls on the object with a weak drive.
- A policy that wants all 22 (Sharpa) / 20 (Wuji) hand joints needs a genie robot config of its own; the presets
  here expose the hand as one gripper scalar.
- Phase 2 (planned): the G2-specific parts of create_bmk's planner (`primitives.py`, `oracle_server.py`, IRM) move
  into this plugin; the G2 then becomes `robot: {plugin: agibot_g2}` like any other robot.
