# Changelog

All notable changes to `assist_sim` will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [1.1.1] — Licenses, device-model sources, and the UTAnkleExo_L2 foot part

Only UTAnkleExo_L2 changes (see Fixed): every other combination compiles to the same model as
1.1.0.

### Added

- **`NOTICE`**: the license of the device models (Apache 2.0, as the code) and the source of
  each: the developers who shared model resources and specifications, and the models derived
  from MyoSuite (MPL, UTAnkleExo_L2, YCB, AuxivoLiftsuit, Wheelchair) with their copyright and
  the modifications made here.
- **License headers** on every device config and model file that had none, with the model's
  source; a source line in the existing headers.

### Fixed

- `LICENSE` and `models/MPL/LICENSE` kept the template line "Copyright [yyyy] [name of copyright
  owner]".
- The DephyExoBoot_L1 model header named a terrain configuration (copied header).
- **UTAnkleExo_L2 carried ground reaction force through its foot part.** In stance, the foot
  part's collision box (a side frame beside the shoe) reached below the sole and took 110-310 N per
  foot. The foot touch sensors (and so a controller that reads them) missed that load, and the
  connects carried it as attachment force (100-380 N, against the 9.3 N weight of one side).
  - On myolegs22 and myolegs26 the exo now sits 9.77 mm higher, at its myolegs height above the
    sole. It had kept its myolegs pose relative to the ankle centre, which is 9.8 mm closer to the
    sole on these models, so it reached 12.5 mm below the sole at stand (3.2 mm on myolegs). The
    hinge overrides move with it, so joint2 stays on the ankle axis.
  - The foot part no longer collides with the world (floor and terrain) on any MSK: even at the
    myolegs height its box reaches below the sole in stance.
  - `tests/test_utankleexo_fit.py` reads the exo's height from the sole, and a floor test checks
    that the feet touch a floor and the foot part does not.

## [1.1.0] — MyoAssist 1 manuscript-revision release

Device-model, contact, and keyframe fixes found in the review of the MyoAssist 1 paper, actuator
force limits, and a smaller CI matrix. Results that depend on the device models (contacts,
keyframes, the UTAnkleExo_L2 and STRIDE_L2 kinematics) can differ from 1.0.0.

### Added

- **`tests/test_device_contacts.py`**: for every MSK x device combination, asserts that no two
  device geoms on one side (or unsided) can collide. This check reads the collision bits, the
  weld and parent filters, the excludes and the explicit pairs, so it does not depend on a pose.
  At each of the five keyframes, it also asserts that the device-MSK contacts and the contacts
  between left and right device parts push 25 N or less in total and go no deeper than 2 mm.
  The known failures are strict xfails. The module replaces `tests/test_device_contact_overlap.py`,
  which checked only the 2 mm depth at `stand` and skipped the two `OpenSourceLeg` devices,
  because their element prefix is not their registry key. On the tree before the side rule
  (under Fixed), the module fails 19 combinations in the structural check and 32 keyframe
  checks of device-device force. It compiles each combination once, as the old module did.
- **`forcerange` / `forcelimited` on YAML actuators.** A joint motor can now be force-limited
  from its device config. Before, the schema rejected `forcerange`, and a device-XML joint
  actuator was skipped (see Fixed), so no file could limit a joint motor. The range clamps the
  actuator force (gain times control) before `gear`. Without it, the actuator stays unlimited,
  as before. Inconsistent settings are errors: a reversed or wrong-length range,
  `forcelimited: true` without a range, or `forcelimited: false` with one.
- **Specification values as commented "to spec" lines** in the powered devices: DephyExoBoot,
  Humotech, OpenExo, Hippo, NEUankle and both OSL configs, and the HMEDI model XML. The
  permissive defaults stay in force; a user uncomments the lines to use the hardware rating
  (the Fig. 2 values of the MyoAssist 1.0 paper). STRIDE and UTAnkleExo document their torque
  rating, which their cable models cannot match with a single force limit. Each header also
  gives the model mass and what it includes beyond the specification (sockets, pylons, shoes,
  the Dephy batteries). `tests/test_to_spec_blocks.py` uncomments the lines and checks the
  full-command output against the specification.

### Changed

- **CI runs 7 jobs, not 12.** The `test` lane runs the ends of the Python range, 3.10 and 3.13,
  on Windows, and 3.13 on Linux and macOS. A Python-version break shows at one end of the range,
  and one job per OS catches path-separator and file-locking regressions. Ubuntu 3.10 to 3.12
  and the 3.10 macOS job are gone. The `mujoco-range` floor job is gone too: it ran the same
  mujoco 3.4.0 as the `test` lane, whose pin is the floor. The ceiling job stays.
- **`myo-sim>=0.2.3` (was `>=0.2.1`).** myo-sim 0.2.1 gives `chest_r` a phantom 12.87 kg: the
  body has wrap ellipsoids but no `<inertial>`, so MuJoCo infers its mass from the geometry.
  The extra mass is on every torso-bearing model, which includes all four MSK keys and the
  composed upper-body envs. 0.2.3 sets it to 0.001 kg. Total masses are now 78.09 kg
  (`myolegs22`, `myolegs26`), 74.98 kg (`myolegs`) and 84.26 kg (`myofullbody`).

### Fixed

- **The squat and lunge toes lift on `myolegs` and `myofullbody`.** The canonical toe angles
  (squat 0.125, lunge 0.2 / 0.06) are authored on the myoLeg MTP axis, where a positive angle
  lifts the toes. On the oblique gait2392 axis of the 80-muscle lineage a positive angle lowers
  them, so those keyframes pushed the toes 1 to 4 mm down. The MTP range is symmetric, so,
  unlike the knee, the convention cannot be read off the range: `positive_mtp_lifts_toes` turns
  the joint at `qpos0` and checks whether the toes rise, and `canonical_leg_keyframes` takes an
  `mtp_sign` for the flip. `DephyExoBoot_L1` gets the boot range of that lineage's sign,
  [-0.2, 0.0145], and loses its right-toe keyframe clamps: they clamped values from before the
  pose-fidelity fix, and they made its squat asymmetric (0.2 right, 0.125 left).
  `tests/test_keyframe_pose_fidelity.py` checks that the toes lift on all four MSKs.
- **The split shoe of `Anatomics_L1`, `Humotech_L1` and `STRIDE_L2` is one shoe on every MSK
  (N18).** The fore halves ride `toes` and were authored for the myoLeg MTP axis. On `myolegs`
  and `myofullbody` the MTP axis is the oblique gait2392 axis, and a positive angle lowers the
  toes, so the halves met at 21.8 deg at `stand`, and no angle brought them closer than 6.6 deg.
  `Anatomics_L1` had no MTP override, so its halves met at 11.4 deg on all four MSKs. On the
  80-muscle lineage the fore halves now get an attachment frame, and the MTP range and keyframes
  take that lineage's sign: [-0.463, -0.163] rad, flat at -0.163. The myoLeg range stays
  [0.2, 0.5]. `Anatomics_L1` gets the same ranges and the shoe keyframes. The fore uppers get the
  roll of the fore soles, which removes a 1.1 deg kink between the uppers on `myolegs22` and
  `myolegs26`. The halves now meet within 0.13 deg at `stand` and at both walk keyframes on all
  12 combinations. `tests/test_split_shoe.py` checks this.
- **`UTAnkleExo_L2` sits on the leg on all four MSKs, and its keyframes close (A-S4, N35).** The
  exo is free-rooted, and MuJoCo takes the leg side of each `connect` from the attachment pose at
  qpos0, so the residual at qpos0 was zero wherever the exo was. The `default` attachment block
  (used by `myolegs26`, and by `myolegs22` and `myofullbody`, which had none) had a 90 deg yaw
  error and a 50 mm height error. The exo was 1.1 m from the leg on `myolegs22`, 0.28 m on
  `myolegs26` and 0.24 m on `myofullbody`. Each MSK now has its own block, moved from the
  `myolegs` fit in world space through a frame at the ankle joint centre, and the left exo is the
  mirror image of the right. The device hinge `joint2` was 31-41 mm above the ankle axis and
  13-14 deg off it, so the loop did not close even on `myolegs` (2.3 mm at `squat`). Per-lineage
  `joint_overrides` now put `joint2` on the ankle axis, with nine-digit values for each MSK: the
  loop has more equations than DOFs, so 5-digit values left the myoassist reset open by 4e-7 m.
  Every UT connect now closes to 1 um or less at all five keyframes (before: up to 177 mm). The cable moment arm about the ankle is
  69 mm on `myolegs` and `myofullbody` and 74 mm on `myolegs22` and `myolegs26`, against 68 mm
  about the old pin. The strict xfail in `tests/test_keyframe_device_closure.py` is gone. The
  spring tendon stays inert (N1): both of its sites are on `part1`.
- **A world-parented device turns with the skeleton in a `planar_root` build.** `to_planar_root`
  turns the 3D-lineage skeleton about its root body to the `myolegs22` frame, but a device body
  parented to the world kept the pose it had for the unturned MSK. `UTAnkleExo_L2` was 162 to
  221 mm from the ankle in CO builds of `myolegs26`, `myolegs` and `myofullbody`. `to_planar_root`
  now returns the turn, and `_attach_bodies` applies it to world-parented frames.
  New `tests/test_utankleexo_fit.py` checks the hinge against the ankle axis, the foot part
  against `myolegs`, and the left-right mirror, in both builds, and the connects at every
  `planar_root` keyframe.
- **The `STRIDE_L2` ankle turns about the ankle on `myolegs` and `myofullbody`.** Its override of
  `ankle_angle_r`/`_l` on this lineage also set `pos: [0, -0.4, 0]`, the talus offset in the tibia
  frame. A joint position is in the frame of the joint's own body, the talus, so the hinge sat
  400 mm below the ankle, and the foot swung on an arc about it (about 140 mm at 20 deg). At
  `squat` and `lunge` the shoe went into the tibia at 32 kN and 16 kN. The position override is
  gone, and the sagittal axis stays. The four strict xfails for those contacts are gone, and
  `tests/test_device_sections.py` checks the hinge against the ankle of the bare MSK.
- **`STRIDE_L2` no longer pushes on the heel on `myolegs` and `myofullbody`.** The shank frame and
  the AG link sit on the heel capsules that this lineage adds (`foot_col1/3/4` on `calcn`), as the
  GCF and BCD links do, but only those two links had excludes. The shank frame pushed 87 N on the
  heel at the walk keyframes, and 63 N per leg at `stand` on MuJoCo 3.11. The AG link started 37 to
  52 mm inside the heel at `squat` and `lunge`. Both now have excludes against `calcn`.
- **Device equality constraints close at every keyframe.** The keyframe rebuild gave each device
  joint one value, its `qpos0` or its `keyframe_overrides` value, in every pose. A closed-chain
  device therefore started a keyframe with its constraints open, and MuJoCo pulled it shut on the
  first steps with large transient forces. `STRIDE_L2` was open by 0.033 rad at `stand`,
  0.086 rad at `walk_left` and `walk_right`, and 0.274 rad (15.7 deg) at `squat` and `lunge`, on
  all four MSKs. The rebuild now moves the device joints of each keyframe, a device free joint
  too, until the device equalities close. It uses damped least-squares steps on the equality rows
  of the constraint Jacobian. The MSK joints keep their values, and each device joint stays in
  its range. `STRIDE_L2` now closes to 2e-9 rad and `Hippo_L1` to 3e-12 m. The offline-solved
  `Hippo_L1` overrides left up to 0.00045 mm, and they are now the start point of the solve. The solve
  is best effort and does not raise; `tests/test_keyframe_device_closure.py` checks every device
  at every keyframe. `UTAnkleExo_L2` closes too, after its placement fix (below). The solve adds 1-3 ms to a compose
  (20-80 ms for `UTAnkleExo_L2`), and no signature changes. New
  `tests/test_keyframe_device_closure.py` checks every MSK x device pair that has device
  equalities. On `myolegs` and `myofullbody`, the closed `STRIDE_L2` linkage at `squat` and
  `lunge` puts `link_ag` 52 mm into the `foot_col4` heel capsule (the open linkage had 37 mm
  there, and `link_de` 24 mm). A gait replay with the couplings closed gives the same 52 mm, so
  this contact is a separate defect, and it is still open.
- **The Auxivo LiftSuit weighs 0.90 kg, not 34.1 kg.** Its exo parts are separate welded bodies
  without inertials, and only the belt geom carried a mass, so MuJoCo inferred the rest from
  volume at 1000 kg/m^3: 21.4 kg for the upper panel, 9.0 kg for the spring-tendon wrap cylinder
  and 3.6 kg for the leg straps. The leg-strap (0.178 kg) and upper-panel (0.627 kg) masses now
  come from the MyoBack model (Walia et al., 2025), and the wrap class sets `mass="0"`. The env
  total drops from 71.29 to 38.05 kg.
- **The Wheelchair caster forks swivel +/-60 deg, not +/-60 rad.** The source chain wrote
  `range="-60 60"` for a standalone wheelchair model that compiled in degrees (the MuJoCo
  default). The collaborator env, and this model, declare `angle="radian"`, so the same text
  limited the forks to +/-60 rad, which is no limit at all. The forks now use +/-1.0472 rad.
  Both keyframes have the forks at 0, inside the range.
- **Device-XML actuators that the import cannot carry are errors, not silent no-ops.** A joint,
  site or body actuator in a device XML was skipped without a message. An element other than
  `<general>` or `<motor>` (for example `<position kp=...>`) became a plain `general` with the
  default gain. An attribute that the import does not read (`class`, `kp`, `lengthrange`, and so
  on) changed nothing. An unknown `gaintype` / `biastype` / `dyntype` name kept the default, in
  the YAML `actuators:` section too. Each case now raises `ValueError`. The bundled devices use
  only supported attributes, so no shipped model changes.
- **The wheelchair and bionic-bimanual envs build again on myo-sim 0.2.2 and later.**
  `upper_body.py` imported the `myo_sim.build.compose` builders by their 0.2.1 names
  (`load_torso_spec`, `load_passive_torso_spec`, `load_right_arm_spec`,
  `load_mirrored_left_arm_spec`, `load_legs_spec`). myo-sim 0.2.2 renamed them to `build_*`,
  so every fresh install since 2026-08-27 raised `ImportError` for these envs, and any fresh
  CI run failed seven tests. The composed models keep their structure (`nq`, `nu`, `nbody`,
  `ngeom` are unchanged). The other differences come from myo-sim: the `chest_r` mass, the
  lunate inertia, the `back_cylinder_l` wrap radius (0.17 to 0.166 m) and 11 hand tendon
  lengths per arm.
- **`HMEDI_L1` is described as a hip-extension exo.** The config header and
  `docs/available-models.md` said hip flexion. The cables run behind the hip and the actuators
  only pull, so full command gives about 10 N·m of extension torque on all four MSKs. The model
  is unchanged; only the description was wrong.
- **`Hippo_L1` thigh segments stay on their motors.** The AK10-9 motor axes sit 54-56 mm
  (`myolegs22`, `myolegs26`) and 73-75 mm (`myolegs`, `myofullbody`) behind and above the hip
  joint centres, so the femur-welded braces swung off the motors as the hip flexed: 36-49 mm at
  +30 deg and 59-73 mm at +60 deg, and 13-30 mm even at the authored pose. Each thigh segment
  (brace and cuff, one rigid assembly) now hangs from its motor on a single hinge at the
  motor-disc centre, as on the hardware, which has no other joint between the motor and the cuff.
  A femur-side strap body slides along the thigh axis, and a `connect` equality holds it to the
  cuff centre, so the cuff slides and tilts on the thigh like a strapped cuff on soft tissue. The
  hub stays on the motor axis in every pose; the cuff slides -11 to +16 mm along the thigh over the
  canonical poses and walking-range flexion. The pelvis-side parts keep their authored placement,
  and the actuators are unchanged (ideal torques on `hip_flexion`). Per-MSK keyframe overrides
  close the loops in the five canonical poses. On `myofullbody`, the waist parts are excluded
  against the torso, which they sit inside by design, and the keyframes abduct the arms by 10 deg
  so that the forearms clear the motor housing (they started up to 50 mm inside it). Signatures
  change: `nq` +4, `nbody` +2 (the straps) on all four MSKs; device mass 4.902 kg (the straps add
  1 g each).
- **`Hippo_L1` restricts hip adduction and rotation.** The thigh segment
  cannot follow either, so on `myolegs26`, `myolegs` and `myofullbody` the config sets explicit
  joint ranges: adduction -3.5 to +3.5 deg and rotation -10 to +10 deg (was -50 to +30 and -40 to
  +40). A quasi-static sweep set them: the cuff moves 2.6-2.9 mm on the thigh per degree of
  adduction, so it reaches 10 mm at about 3.5 deg, where the `connect` pushes back 10-12.5 N*m.
  The point `connect` barely resists rotation (under 3 mm and 0.2 N*m at 30 deg), so rotation is
  limited where the cuff has twisted 10 mm on a 53-mm thigh.
  `myolegs22` is planar and has neither joint. New `tests/test_hippo_loops.py` checks that every
  keyframe closes the cuff loops to 0.1 mm and lies inside these ranges.
- **Device parts no longer start inside human colliders on the freejoint lineages.**
  MuJoCo only auto-excludes parent/child bodies, and `myolegs` / `myofullbody` carry extra
  foot and shank colliders plus, on `myofullbody`, a torso five spine joints above the pelvis.
  Ten combinations started interpenetrated by 16-196 mm, which the solver resolved at up to
  ~68 kN on the first step while still compiling and stepping cleanly. Added per-MSK
  `contact.excludes` to `DephyExoBoot_L1` (boot shank/mid vs calcn/tibia; belt and batteries vs
  torso), `Humotech_L1`, `Anatomics_L1`, `OpenExo_L1` (shoe and exo parts vs calcn/tibia) and
  `HMEDI_L1` (waistband and femur flaps vs torso). The `Hippo_L1` rework above fixes the
  tenth, `Hippo_L1` on `myofullbody`. The overlaps are not new: assist_sim 0.7.0 on myo-sim 0.2.1
  has the same ten at `qpos0`, at the same depths. The human colliders involved are in geom
  group 4, which the viewer hides by default, so renders did not show them.

- **Tutorial_L1 no longer collides with itself or the heel on `myolegs` and `myofullbody`.** The
  shared mounting started the actuator 13.8 mm inside its foot attachment and about 1 mm into the
  heel, so both contacts were active on every step and the 80-muscle model with the device
  stepped at about half the rate of the bare model. The actuator-heel pair is excluded on those
  two MSKs, and the side rule below keeps the actuator out of contact with its foot attachment.
  (The `contype=2 conaffinity=1` that this fix first put on each geom is now redundant and is
  removed from `L1model.xml`.)

- **The parts on one side of a device no longer collide with each other.** On `myolegs` and
  `myofullbody`, the shank, heel and shoe parts of one leg sit inside each other by design. They
  are in different weld groups, so MuJoCo tested them, and the solver pushed them apart on every
  step. After `mj_forward` at `stand`, the device-device normal force was 14.5 kN in
  `Humotech_L1`, 12.7 kN in `DephyExoBoot_L1`, 5.2 kN in `Anatomics_L1` and 3.2 kN in
  `OpenExo_L1` (2.9 to 21.5 kN over the five keyframes). The parts span the ankle, so the force
  loaded the ankle. `myolegs22` and `myolegs26` gave 0 N, but the same pairs were candidates.
  The composer now sets the collision bits of each colliding device geom from its side: left
  `contype=2 conaffinity=5`, right `contype=4 conaffinity=3`, unsided (pelvis, waist, torso)
  `contype=8 conaffinity=1`. The suffix of the MSK parent body gives the side. For a part on
  the pelvis, the torso or the world, the suffix of the device body gives it (`_r`, `_l`, `_dx`,
  `_sx`). Two parts of one side make no contact, and an unsided part makes no contact with
  another device part. A left part and a right part make contact, as the MSK legs do. Every
  part makes contact with the same MSK and terrain geoms as before: over the 52 combinations,
  the 15,332 device-MSK candidate geom pairs and the 504 pairs with a floor plane are unchanged,
  and the 216 same-side and 89 unsided device-device pairs are gone. A geom with `contype=1
  conaffinity=0` (the `OpenSourceLeg` foot capsules, the `UTAnkleExo_L2` parts) keeps that bit 0,
  and the composer excludes each body pair where the bit lets two parts of one side make contact
  (3 excludes on `OpenSourceLeg_A_L1`, 6 on `OpenSourceLeg_KA_L1`). `STRIDE_L2`, `Tutorial_L1`
  and `UTAnkleExo_L2` had no contact between their parts before, so now their left and right parts
  make contact. Left-right contacts that remain on `myolegs` and `myofullbody`: the `HMEDI_L1`
  femur flaps (5.7 mm, 47-55 N at `stand`) and the `Humotech_L1` heel rings (5.4 mm, 38 N at
  `stand`). The `squat` keyframe puts the heels 93 mm apart (168 mm at `stand`), so the left and
  right foot parts cross: 11.2 kN in `STRIDE_L2`, 6.5 kN in `Humotech_L1`.

## [1.0.0] — First stable release

Coordinated 1.0.0 across the MyoAssist framework. The public API (`load_combined`,
`load_combined_model`, `load_msk`, the registry, and the device-config schema) is stable.

### Changed

- **Publishing is tag-triggered and test-gated.** `publish.yml` builds and publishes only on a
  `v*` tag, reuses `test.yml` as a release gate, and checks the tag matches the packaged version,
  so a stray `workflow_dispatch` can no longer publish an untested or unbumped tree.
- **Naming and config cleanup.** Renamed internal "gait2392" references to "myolegs", and brought
  the DephyExoBoot device name in line with the `_L1` convention.

## [0.8.0] — MuJoCo range, cache repair, config strictness, CO frame + canonical keyframes

### Added

- **Keyframe tests rewritten** (`tests/test_keyframe_pruning.py`). The module asserted
  `nkey == 0` for a keyframe-less base MSK, which the canonical-keyframe fallback replaced;
  the assertion was never updated, so the suite was red. It now pins the injection, the
  per-model knee-flexion sign, the sign probe surviving amputation, and the RL/CO split —
  a device's `pelvis_ty` override is skipped on the default freejoint build and applies
  under `planar_root=True`, together with the 1.5 m/s forward walk velocity.
- **`tests/test_config_strictness.py`**, **`tests/test_device_tendon_import.py`** and
  **`tests/test_spec_edit_safety.py`**: 25 tests covering the rejections, the tendon-wrap
  import and the copy-probe invariant described under *Fixed*. The spec-edit module fails if
  either `spec.copy()` probe is removed, which is the whole reason those copies exist.

- **`.github/workflows/publish.yml`**: a `workflow_dispatch` PyPI release via `uv build` and
  trusted publishing, and the CI wheel-content check no longer hard-codes a version.

- **CO frame reconciliation** (:func:`assist_sim.root_frame.to_planar_root`, a
  ``planar_root`` flag on ``ModelCombiner.combine`` / ``load_combined``). The
  3D-lineage MSKs (``myolegs26`` and the 80-muscle ``myolegs``) float on a
  ``freejoint`` and mount the pelvis **yawed 90 deg about vertical** relative to
  ``myolegs22``. That is invisible to joint-angle readouts but not to anything
  reading the pelvis *orientation* in world, so a controller calibrated to the
  ``myolegs22`` frame cannot pose, seat, or sense them. With ``planar_root`` set
  (the controller-optimization build only -- RL leaves it off and keeps the
  floating freejoint), the pipeline re-orients the pelvis to the ``myolegs22``
  frame (a rigid, physically benign yaw) and swaps the freejoint for the six
  named ``pelvis_tx/ty/tz/tilt/list/rotation`` DOF joints with the ``myolegs22``
  axes, making the model a structural + frame drop-in. It also adds the
  knee/hip/ankle ``jointlimitfrc`` sensors the reflex controller reads but the
  80-muscle model omits. No-op on the planar ``myolegs22``.

- **Canonical leg keyframes** injected when a base MSK ships none. The
  3D-lineage MSKs (`myolegs26`, `myolegs`) carry no `stand` / `walk_left` /
  `walk_right` / `squat` / `lunge` keyframes the way `myolegs22` does, so the
  combined model had zero keyframes and any downstream consumer that seats or
  poses from a named keyframe failed outright. `ModelCombiner._rebuild_keyframes`
  now falls back to a canonical per-joint pose table (`canonical_keyframes.py`)
  when the base MSK has no keyframes and the model is a leg (it carries
  `hip_flexion_r`). The table holds the `myolegs22` angles and is applied by
  joint *name*, so a freejoint-root model takes the shared hinge angles and
  leaves its root / frontal DOFs at `qpos0` (the standing height is re-seated
  downstream by the myoassist compose step); a non-leg MSK is left untouched.

### Changed

- **Per-MSK `keyframe_overrides` now merge onto `default` instead of replacing it.** Every
  other per-MSK section replaces; this one is already a patch rather than a definition, and a
  lineage typically needs one joint of one pose changed. Under replace semantics, correcting
  the lunge knee for the positive-flexion models meant restating all five poses per MSK —
  roughly sixty duplicated values across the shipped devices, every one free to drift from
  its default. A block can now add or change a joint but not drop one; nothing needs that.

- **CI restructured** into `lint` / `test` / `mujoco-range` / `package`. `test` runs the
  pinned stack across Python 3.10 to 3.13 on Linux plus the ends of that span on Windows
  and macOS. `mujoco-range` installs **without** the pin file and runs the suite at both
  ends of the declared range — the lane whose absence let the unbounded range ship.
  `lint` runs once instead of once per Python version.

- **Python 3.13** added to the classifiers. The suite already passed on 3.13; only the
  metadata and the matrix omitted it.

- **Per-key MuJoCo gates in `registry.py`** were `(3, 3, 3)` / `(3, 3, 4)`, both below the
  package floor and therefore unreachable. All four keys now sit at the real floor
  `(3, 4, 0)`. The gate mechanism is kept for a future MSK that needs a *newer* MuJoCo
  than the floor, which is the only case where gating one key beats raising the floor.

- **`requirements.txt` header** no longer claims to mirror
  `pyproject.toml [project.dependencies]`. It is a point-pin inside the declared range,
  it deliberately omits the `myo-sim` sibling, and it now records why the pinned lanes
  cannot be the only ones.

- **The OSL knee and ankle hardware assemblies** are now blue, matching the rest of the
  prosthesis.

### Fixed

- **Every canonical squat and lunge stood the right foot on 20 degrees of toe extension.**
  `reduce_legs._KEYFRAMES` was transcribed from the rigid 26->22 conversion stage, and that
  stage had shifted the right leg's distal pair by one slot: `ankle_angle_r` held 0 and
  `mtp_angle_r` held the ankle's value. `canonical_keyframes` was transcribed from the same
  stage, so once keyframe injection shipped the defect reached **all four MSK keys**, not
  just `myolegs22`. A squat put 0.349 rad on the right MTP with a neutral right ankle while
  the left leg had 0.349 on the ankle and 0.125 on the toe, which made a pose that is
  symmetric in every other DOF visibly asymmetric at the feet.

  The four affected poses in both tables are corrected against the MyoAssist 0.1 reference
  (`myoLeg22_2D_BASELINE.xml`, recovered from the myoassist history), which is symmetric in
  `stand` and `squat`, mirrors `walk_left` / `walk_right`, and is asymmetric only in `lunge`.
  Right-leg `(ankle_angle_r, mtp_angle_r)` becomes `(-0.0143, 0)` for `stand`,
  `(-0.0737, 0)` for `walk_right`, `(0.349, 0.125)` for `squat` and `(0.349, 0.2)` for
  `lunge`; `walk_left` was already correct. No joint range is exceeded, and a
  before/after render confirms the two feet now align.

  This supersedes the 0.6.0 *Known issues* note, which was wrong twice over: the shift is in
  this repository rather than upstream in `myo_sim`, and it stopped being `myolegs22`-only
  when the injection landed. `tests/test_keyframe_pose_fidelity.py` adds 21 tests that pin
  the reference values, left/right symmetry for `stand` and `squat`, the `walk_left` /
  `walk_right` mirror, and the joint ranges. 17 of the 21 fail against the old tables.

- **Staging a device XML wrote inside the installed package.** `preprocess._write_temp_xml`
  passed `dir=src_path.parent` to `tempfile.mkstemp`, so the two massaged copies of the device
  XML that every combine attaches (`__dev_full_*.xml` and `__dev_nomesh_*.xml`) landed in
  `site-packages/assist_sim/models/<Device>/`. That directory is read-only or root-owned in a
  container and on a shared cluster node, and staging sits on the critical path of *every*
  combine, so a perfectly normal `pip install assist-sim` could not compose a single model
  there. It also dropped stray XML files into the package whenever a process died before the
  cleanup ran, which is how the bug surfaced.

  The copies now go to the system temp directory. The location was load-bearing only because
  MuJoCo resolves relative asset paths against the model file, so the new
  `preprocess._absolutize_asset_paths` pins `meshdir` / `texturedir` / `assetdir` and every
  `<include file=...>` to the device folder before the copy is written. An authored value stays
  relative to that folder, and an authored `assetdir` keeps its precedence. `keep_temp=True`
  still works; see [docs/how-to/debug-a-combined-model.md](docs/how-to/debug-a-combined-model.md)
  for where to find the files now.

- **A failed second staging call leaked the first temp file.** `ModelCombiner.combine` built its
  `temps` list after both `prepare_device_xml` calls, so nothing tracked the full copy if the
  no-mesh copy raised. Each staged path is now registered the moment it exists, inside the
  `try` that the `finally` cleans up.

- **Exporting to a different filesystem root raised instead of exporting.** `_rewrite_mesh_paths`
  wrote each `<mesh file=...>` relative to the output directory, using `os.path.relpath` as the
  fallback for `Path.relative_to`. On Windows there is no relative path between drives and
  *both* of those raise, so the fallback had no fallback: an export whose destination sat on
  another drive died with `ValueError: path is on mount 'D:', start on mount 'C:'`. It now
  falls back to the absolute path, which is valid MJCF and loads fine — only the portability of
  the exported directory is lost, and it was never portable across drives to begin with.

  This was pre-existing and invisible until the new Windows CI lane ran: Linux has one mount
  tree so `relpath` always succeeds, and a same-drive Windows machine never reaches the branch.
  The GitHub Windows runner checks out to `D:` with `TEMP` on `C:`, which failed 13 export and
  upper-body tests on the first Windows run.

- **Shod devices read zero ground contact.** A boot or shoe puts its own outsole between the
  foot and the ground, so the baseline `r_foot` / `r_toes` touch sensors — boxes on `calcn`
  and `toes` — no longer contained the contact points and reported nothing. `DephyExoBoot_L1`
  and `Humotech_L1` now drop those four sensors and re-declare them against the device
  outsole sites, which were renamed `*_sole_touch` / `*_forefoot_touch` to say what they are.
  This is the treatment the Anatomics and STRIDE shoes already had.

- **The transfemoral re-anchor points did not sit on the residual femur surface.** They are
  now conformed to it and their operating ranges re-derived, so a re-anchored muscle pulls
  along a path the bone actually supports.

- **Two device-data conflicts where a config contradicted the poses it ships with.** Both
  were caught by a joint-limit sweep over every MSK x device keyframe and both were invisible
  at compile time: MuJoCo accepts a keyframe outside a joint limit without complaint. 20
  violations, now zero.
  - `DephyExoBoot_L1` restricts `mtp_angle_{r,l}` to `[-0.0145, 0.2]` — correct, the boot's
    toe box is rigid — but shipped no pose overrides, so three of its five poses asked the
    right toe for more travel than the boot allows (`walk_right` -0.0737, `squat` and `lunge`
    +0.349), on all four MSKs. The poses are now clamped to the boot's range, which is what
    `Humotech_L1` and `STRIDE_L2` already do for their shoes: both restrict mtp to
    `[0.2, 0.5]` *and* override all five poses. No pipeline guard was added — widening the
    device range would misrepresent the hardware, and the missing half was config, not code.
  - `Tutorial_L1`, `OpenExo_L1` (`knee_angle_l: -1.25`), `Humotech_L1` and `STRIDE_L2`
    (`-1.09`) author a lunge knee for the myoLeg convention, which flexes negative. The
    80-muscle `myolegs` **and** `myofullbody` are gait2392 lineage and flex positive
    (`[0, +2.09]`), so the same value hyperextended them: resetting to the pose ejected the
    model from it, the limit constraint moving the knee ~1.1 rad within 50 steps and on past
    +0.93 by 300. Each device now carries a per-MSK block for those two lineages, three lines
    each thanks to the merge semantics above.

- **The opt-in cache now actually caches.** Four things were wrong with it:
  - *A hit cost the same as a miss.* `registry.resolve()` composed the MSK **before** the
    cache lookup, so the expensive half ran either way and was then thrown away on a hit —
    measured at 1.8 s miss / 1.8 s hit for `myofullbody`. The compose now happens only on a
    miss, via a new `registry.resolve_device_config`, which validates the pair and locates
    the device config without building anything.
  - *The key never moved during development.* It was keyed on `__version__`, which for an
    editable install is fixed at install time, so a cache happily served a model built by an
    older pipeline. (`_myosim_token` claimed an mtime fallback for exactly this, but the
    fallback was unreachable — myo_sim always defines `__version__`.) The key now folds in a
    per-package token of version **plus** newest source mtime for both assist_sim and
    myo_sim; verified that touching a source file creates a new entry. Costs ~18 ms per
    lookup against hits worth hundreds of ms.
  - *Entries were written non-atomically.* An interrupted run left a truncated XML that
    every later call treated as a valid hit. Entries are now built under a per-writer
    `<key>.<pid>.<rand>.partial` name and published with `os.replace`. The per-writer name
    matters because the cache's main beneficiary is a multi-process launch: an RL run starts
    N `SubprocVecEnv` workers that all miss a cold cache at once. Verified with 6 parallel
    cold-cache builds — identical models, one committed entry, no leftover partials.
  - *A corrupt entry was fatal.* `try_load` now treats an unreadable entry as a miss and
    discards it, so the caller rebuilds instead of raising a MuJoCo parse error that gave no
    hint that deleting the cache would fix it.

  Measured hit vs miss after the fix: `myolegs22` **8.2x**, `myolegs26` **2.8x**,
  `myolegs` **2.2x**, `myofullbody` **0.9x**. `myofullbody` is a genuine pessimisation —
  its 0.6 MB export (418 actuators, 108 meshes) costs more to *parse* than to compose from
  scratch, and the reload is XML text parsing, not mesh loading. The numbers are in the
  `load_combined` docstring so callers can decide per model; caching stays opt-in.

- **`_decompose_keyframes` no longer compiles the spec it is about to mutate.** Two modules
  made opposite claims about this: `reduce_legs` warned that compiling the working spec and
  then editing it "corrupts subsequent add/delete" and probed a `spec.copy()`, while
  `combine._decompose_keyframes` compiled the live `human_spec` and let the pipeline delete
  all over it. Measured, on both mujoco 3.4 and 3.11: `reduce_legs`' warning is right. After
  a compile, the sequence "add three joints, then delete four others" loses one added joint
  and leaves one delete target in place, because a delete resolves to the wrong element.
  Running the planar reduction on a pre-compiled spec drops `pelvis_ty` — the vertical slide
  of the planar root — and keeps `hip_adduction_r`, a frontal DOF the planar model must not
  have. The joint count comes out at 39 either way, so it compiles and looks correct while
  being a different model, which is what made it silent.

  No shipped combination tripped it: the add-then-delete the pipeline performs after this
  point (`_reanchor_element`) moves sites and geoms, not joints, and this was confirmed by
  building `myolegs22` against `OpenSourceLeg_KA_L1`, `OpenSourceLeg_A_L1` and `Humotech_L1`
  — the models are identical with and without the fix. It was one config away from
  mattering, so the probe now compiles a copy, and `tests/test_spec_edit_safety.py` fails if
  either copy-probe is removed.

- **A public `DeviceConfig` field is no longer a decoy.** `_resolve` read
  `_<section>_by_msk["default"]` before falling back to the public dataclass field, and
  `from_yaml` always populates that key — so once a config was loaded, assigning
  `config.body_removals = [...]` silently did nothing to the pipeline. Worse, the same
  assignment *was* visible to `validate_config`, which reads the public fields, so the
  validator and the combiner could disagree about the same config, and
  `docs/how-to/debug-a-combined-model.md` suggests exactly that assignment for scoping the
  validator. `_resolve` now returns an MSK-specific entry if one exists and otherwise the
  public field, which is where `from_yaml` puts the `default:` list. Per-MSK precedence and
  the documented "no `default:` resolves to nothing" behaviour are unchanged.
  `tests/test_validator.py` no longer needs to poke the private map to make a mutation take
  effect.

- **`resolve_model_path` told the wrong type.** It is annotated and documented as returning
  `(human_xml, device_config)` **paths**, but returns `(MjSpec, Path)` — an MSK registry key
  has no XML on disk, myo_sim composes it in memory. The annotation and docstring now say
  so. The name is kept deliberately: it is public API, and the in-memory spec stands in for
  what the path used to point at. The docstring also notes that calling it composes the
  whole MSK, so `validate_combination` is the cheaper way to test that a pair resolves.

- **Device tendons are imported whole.** `_import_device_tendons_actuators` walked
  `findall("spatial")` and, within each, copied only `<site>` children. A device's
  `<fixed>` tendon therefore vanished entirely, and a `<pulley>` or `<geom>` wrap inside a
  spatial tendon was dropped in silence — both change the mechanics, since a pulley scales
  the length contribution of the run after it and a wrap geom bends the path around a
  cylinder. The device ended up with a tendon it never authored and nothing was raised.
  `MjsTendon` exposes all four wrap kinds, so all four are now recreated in document order
  (order *is* the routing), with a wrap geom's `sidesite` prefixed like every other
  device-local name. An unrecognised wrap child or an unnamed device tendon raises.
  Verified by compiling the device XML on its own and comparing the wrap structure: the
  combined model reproduces it exactly, where it previously collapsed a fixed tendon plus
  two spatial tendons into one tendon of two site wraps. The shipped devices all use
  site-only spatial tendons, so none of their models change.

- **Silent no-ops in the device-config loader now raise.** The package rule is errors over
  warnings, but `from_yaml` read known keys with `raw.get(...)` and ignored everything
  else, so a whole class of authoring mistake loaded clean and did nothing. Each of these
  is now a `ValueError` with a "did you mean" suggestion, and all 13 shipped configs pass
  unchanged:
  - an unknown top-level section (`bodyremovals`, `sensorss`);
  - an unknown key in the `device` block (`compatible_mks`);
  - an unknown key inside an entry — `position` instead of `pos` on an attachment seated
    the device at the wrong place with no message;
  - a per-MSK block keyed by a misspelled MSK name (`myolegz26`), which never applied, so
    a surgical override the author believed was active simply did not happen;
  - an unknown key in a `tendon_modifications` wrap edit;
  - the per-MSK dict form on `actuators` or `keyframes`, which take a flat list only. This
    used to surface as `TypeError: string indices must be integers` from inside the parser,
    naming neither the section nor the file.

- **Actuator `type` is validated instead of ignored.** The field was parsed and never
  read. `general` and `motor` are accepted, because MJCF's `<motor>` *is* `general` with
  gaintype=fixed / biastype=none / dyntype=none — this schema's defaults — which is why the
  shipped `type: "motor"` entries were correct by coincidence. `position` or `velocity`
  would need a different biastype and are now rejected rather than silently built as a
  motor. A declared `motor` that also sets a contradicting gaintype/biastype/dyntype raises.

- **`actuators[].joint` is resolved and validated** like every other section, bare-first
  then device-prefixed, raising with a "did you mean". It previously fell through with the
  bare name, so the failure arrived later as a raw MuJoCo compile error naming neither the
  section nor the actuator.

- **A typo'd keyframe *name* in `keyframe_overrides` raises.** Pose names come from the
  base MSK or the canonical set and are identical across leg lineages, so an unknown one is
  unambiguously a typo. The joint names *inside* an override stay lenient on purpose:
  lineages differ, and a freejoint-rooted MSK genuinely has no `pelvis_ty`.

- **An incompatible myo_sim no longer looks like an empty registry.** `_msk_available` read
  the private `myo_sim._COMPOSED_MODELS` through `getattr(..., frozenset())`, so an upstream
  rename made every MSK look unavailable: `get_available_combinations()` returned `{}` and
  both the CLI and myoassist then reported "no combinations buildable -- is myo_sim
  installed?" while myo_sim was installed and working. A missing attribute now raises an
  `ImportError` that says the interface changed.

- **A malformed device config is reported instead of swallowed.** Discovery runs at import
  time and still must not crash — a broken config would otherwise break `import assist_sim`
  and the CLI you would use to diagnose it. The parse error is now recorded, the device is
  omitted from `get_available_combinations()` rather than listed as usable, `resolve` raises
  with the file path and the parse error, and `python -m assist_sim list` names it under
  "Devices skipped (unreadable config)". Previously it registered silently with
  `compatible_msk=None`, which reads as "compatible with every MSK".

- **`compatible_msk` given as a bare string raises.** `msk_key in "myolegs26"` is a
  substring test, so `compatible_msk: myolegs26` would also match `myolegs`.

- **MuJoCo range: declared, measured and tested.** `pyproject.toml` asked for
  `mujoco>=3.4` with no ceiling, so a fresh `pip install assist-sim` resolved the newest
  release (3.11.0) and hit 16 test failures — while CI only ever saw 3.4.0, because
  `requirements-dev.txt` pulls in `requirements.txt` and its `mujoco==3.4.0` pin
  silently downgrades whatever `pip install -e .` resolved. The tested configuration was
  not the shipped one. Three incompatibilities gated the whole 3.4 to 3.11 window and are
  now fixed, so the range is `mujoco>=3.4,<3.12` and verified green at both ends:
  - `_apply_tendon_attrs` assigned a scalar to `MjsTendon.stiffness`, which became a
    3-vector in mujoco 3.7. Any device with an authored tendon stiffness therefore failed
    to combine on 3.7+ — `UTAnkleExo_L2` on all four MSKs. It now assigns the scalar and
    falls back to index 0 of the widened vector, the same guard `_apply_joint_overrides`
    already applied to joint damping. Verified to reproduce the reference value exactly:
    `tendon_stiffness` is 25000.0 on both 3.4.0 and 3.11.0, not merely non-crashing.
  - The moment-arm test read `MjData.ten_J`, which turned sparse in 3.6 (and lost its
    index arrays from `MjData`). It now takes a central difference on `ten_length`, which
    means the same thing in every version — validated against `ten_J` on 3.4 to 4e-11.
  - The upper-body export tests referenced `mjtEnableBit.mjENBL_MULTICCD`, removed in
    3.8. They now use the same `getattr` guard `upper_body.py` already had.

- **Canonical knee-sign probe defeated by amputation.** The probe read only
  `knee_angle_r` to decide whether the host knee flexes positive. A transfemoral
  amputation deletes that joint, so the probe found it absent, skipped the flip, and drove
  the *intact* left knee of the 80-muscle `myolegs` to -1.309 against a `[0, +2.09]`
  range. It now probes every knee and lets the first survivor decide.

## [0.7.0] — surgical muscle re-anchoring (myodesis/myoplasty) + amputee config audit

### Added

- **Surgical muscle re-anchoring** (myodesis/myoplasty). `tendon_modifications`
  now runs **before** the removals, so a biarticular muscle that the amputation
  preserves moves onto the residual bone while its wrap points still exist.
  Before this change it ran after the removals, when the `spec.delete` cascade
  already removed the muscle and gave no message. The affected muscles are
  `rect_fem` and `hamstrings` across a transfemoral amputation, and `gastroc`
  across a transtibial amputation. `MjsTendon` exposes no readable wrap list, but none
  is necessary: a wrap stores its site or geom by *name* and resolves that name
  at compile. A move of the named element therefore also moves the wrap. The
  code edits elements and does not rebuild tendons, which keeps the tendon and
  actuator objects in place and keeps the `ctrl` order.

- **`actuator_overrides`** sets the `lengthrange` of a muscle, as the re-anchor
  feature above requires. The compiler keeps authored lengthrange values
  (`LRopt.useexisting=1`), so a re-anchored muscle would otherwise describe a
  path that it no longer has. The author gave `rectfem_r` the range
  `[0.321, 0.510]`, but the muscle now operates over `[0.227, 0.329]`, which
  starts below its own lower bound. A kinematic joint sweep with a 1% span
  margin supplies the new values, and it reproduces the authored intact ranges
  to within 3% of span. Muscles that keep their original path also keep their
  authored values.

- **`body_removals` per musculoskeletal (MSK) model.** The section takes the
  `default:` + `<msk_key>:` dispatch form, the same as the sections near it.

- **`tests/test_tendon_reanchor.py`**: 16 tests. They cover all four wrap
  operations, a re-anchored tendon that survives the cascade, and the actuator
  order. They also cover the lengthrange consequence, the error for a retired
  operation, and the error for an unknown reference.

- **`load_msk(msk_key, export_xml=..., cache_dir=...)`** is the counterpart to
  `load_combined` that uses no device. It gives a bare MSK model to a
  downstream consumer. Almost all of `ModelCombiner.combine` does device work,
  so this function goes directly from the resolved spec to a compile. There is
  no surgery, so the qpos/dof layout stays the same and the keyframe decompose
  and rebuild step is also unnecessary. The CLI makes the function
  available as `python -m assist_sim msk MSK [-o OUT] [--cache-dir DIR]`.
  `load_msk` caches in the same manner as `load_combined`: a composed MSK model
  has no source file on disk and no device, so its identity is
  `(msk_key, assist_sim version, myo_sim token)`.

> The MSK-only export contains the model only, the same as the combined path:
> no ground, no hfield, no floor. An export-time terrain removal does not cause
> this. The composed spec never had terrain, because `registry._resolve_msk`
> removes the full myosuite scene at resolve time. `utils._strip_terrain` stays
> in the code, but no caller gives it `terrain_paths`, so it never runs.
>
> Both exports keep some scene elements. `_strip_scene_visual` removes the
> myosuite headlight. Then `_ensure_minimal_visual` **adds** a soft headlight
> and a neutral gradient skybox, so a bare file renders with light instead of a
> black void. A downstream scene can override both, but a caller that needs a
> specific backdrop must replace the skybox in each case.

### Changed

- **The wrap-edit operations are now `reposition_site` / `replace_site` /
  `reposition_geom` / `replace_geom`.** The geom pair is new and necessary. The
  hamstrings of the 80-muscle lineage cross condylar wrap cylinders. If one
  cylinder stays on a body that the pipeline removes, the cascade removes the
  tendon, even when every site moved.

- **`drop_site` is retired** and raises an error. It needs an editable wrap
  list, and `MjsTendon` does not expose one. An immediate error is better than
  a skipped surgical edit that the author expects the code to apply. The error
  message names the replacement operations.

- **`tendon_modifications` validates its targets.** It already raised an error
  for an unknown tendon. It now also raises an error for an unknown target site
  or geom, and for an unknown `new_body`. Each error gives a "did you mean"
  list. `assist-sim validate` makes the same three checks statically, and also
  checks every `actuator_overrides` name.

- **`tests/test_smoke_combinations.py` freezes the 16 amputee smoke signatures
  again**: the four amputee devices (`KFoot_L1`, `NEUankle_L1`,
  `OpenSourceLeg_A_L1`, `OpenSourceLeg_KA_L1`) across all four MSK models.
  Muscles that the pipeline removed before now stay in the model, so `nu`
  increases in each combination.
  `OSL_KA` on the 80-muscle lineage also loses the 3 degrees of freedom (DOFs)
  of `patella_r`.

### Fixed

- **The transfemoral residual femur had the mass of the intact segment.** The
  pipeline removes `tibia_r` and all bodies below it. The prosthetic side then
  weighed more than the intact leg (100.7% of it on `myolegs26`). `femur_r` now
  carries a mass-per-length fit that stops at the cut plane (y = −0.283012):
  6.59257 kg on 22/26, and 6.06705 kg on the 80-muscle lineage. The
  `diaginertia`, `ipos` and `iquat` values agree with the new mass.

- **`patella_r` stayed in the model after the knee removal on the 80-muscle
  lineage.** It is a *sibling* of `tibia_r`, so the cascade did not reach it and
  left 3 unconstrained DOFs inside the socket. The config now removes it for
  `OSL_KA` on `myolegs` / `myofullbody`.

- **`femur2_col_r` collided with the prosthesis.** That collider extends to
  y = −0.457 with `contype=1`, which is 0.174 m of active geometry beyond the
  transfemoral cut. The config now removes it. The 22/26 lineage has no
  equivalent geom.

- **The transfemoral model lost the sensors on the prosthetic side.** The
  cascade reduced `myolegs26` from twelve sensors to seven, and the intact side
  kept all of its sensors. The config now restores them for `OSL_KA`, which
  gives eleven sensors on `myolegs26`: the two touch sensors on all four MSK
  models, and the two `jointlimitfrc` sensors on 22/26. The 80-muscle lineage
  contains no `jointlimitfrc` sensor, so a restored sensor there would be the
  only sensor of that type in the model.

- **The configs removed muscles with no justification.** `OSL_KA` now keeps
  `addmagDist_r`, `addmagMid_r` and `addmagProx_r`, which do not cross the
  removed knee. It also keeps `grac_r`, `sart_r` and `tfl_r`, which act at the
  hip that stays in the model, and the pipeline re-anchors these three. `OSL_A`
  now keeps `bfsh_r`, which runs from `femur_r` to `tibia_r`. Both of these
  bodies stay in the model after a transtibial amputation, so `bfsh_r` had no
  wrap point on a removed body. `hamstrings_r`, `bflh_r`, `semimem_r`,
  `semiten_r`, `recfem_r`, `addmagIsch_r` and the `gastroc` / `gasmed_r` /
  `gaslat_r` group change from removal to re-anchoring.

- **`assist-sim validate` printed the repr of an `MjSpec` object.**
  `resolve_model_path` returns `(MjSpec, Path)` and not a path, because the
  pipeline composes the human model in memory. The command now reports the MSK
  key and the body count of the model.

## [0.6.1] — lower-limb mass/inertia re-tare (STRIDE, Anatomics, Hippo, Humotech)

Measured masses replacing placeholder inertials. No `(nq, nu, nbody, nmesh)`
signature changes anywhere.

Three different corrections, in increasing order of fidelity:

- **STRIDE / Anatomics shoe** — mass re-tared, `diaginertia` scaled by the mass
  ratio (uniform-density correction, `I_new = I_old × m_new/m_old`), `pos`,
  `quat` and `euler` untouched. The tensors were placeholders to begin with, so
  this fixes the mass without fixing the distribution; see the note below.
- **Hippo** — every tensor recomputed from mesh geometry at the density that
  reproduces the assigned mass, per `modeling-tools/AGENTS.md`.
- **Humotech** — mass and principal moments taken from supplied SolidWorks CAD.

### Changed

- **Hippo re-tared to 4.900 kg**, 79.1% of it at the pelvis. Was ~6 g of total
  model mass: all eight bodies sat at `mass=0.001` with
  `diaginertia="1e-9 1e-9 1e-9"` and a copy-pasted `pos`/`quat`. The two AK10-9
  hip actuators are 960 g each (catalog); the remaining 2.98 kg is spread over
  the printed structure at one uniform density. Every tensor is now computed
  from the compiled mesh geometry — note MuJoCo recentres and reorients mesh
  assets onto their principal axes and pushes the correction into
  `geom_pos`/`geom_quat`, so raw STL coordinates are *not* the body frame.
- **Humotech hardware re-tared to 2194.05 g/side** from CAD: shank assembly
  602.82 g, foot assembly 1591.23 g. SolidWorks prints off-diagonals as products
  of inertia rather than tensor components, so they are negated before use —
  verified by reproducing its own printed principal moments and by the
  parallel-axis transform to the origin. Only mass and the principal moments are
  transferable: the STLs were exported in per-part local frames (both groups
  start at `z=0`, while the CAD COMs are at `z=+183.20` and `z=-58.54`), so the
  CAD COM and tensor orientation cannot be mapped. Principal moments are
  rotational invariants and survive; `pos` is left as authored and `quat` comes
  from each body's own mesh axes.
- **HMEDI re-tared to 4.500 kg**: 4.2 kg on `hmedi_torso`, 300 g over the nine
  fabric/attachment bodies by mesh volume, every tensor recomputed from geometry.
  Nine of the ten bodies were previously `mass="0.001"` (or `0.00001`) with
  `diaginertia="1e-9 1e-9 1e-9"`; the tenth carried 233 g, a value that also
  appears three times in `DephyExoBoot`, so it was a copied default rather than a
  measurement. Torso lands at 2524 kg/m^3 and the fabric at 1077.
- **OpenExo re-tared to 1.950 kg/side.** `exo_shaft` + `exo_cuff` weld to `tibia`
  and `exo_blade` welds to `calcn`, so only the shank-vs-foot split is
  dynamically meaningful; the split within the shank group is not. Comparing each
  mesh volume against what the part physically is shows only the shaft is a stub
  — a carbon foot plate really is ~100 cm^3 and a curved shank shell ~75-90, so
  `exo_blade` (104.67) and `exo_cuff` (86.45) are faithful, while 34.54 cm^3
  cannot be an actuator assembly. The two shells therefore take geometry-based
  masses at material density (carbon 1600, shell 1400) and `exo_shaft` takes the
  remainder, 1.66 kg, which also absorbs off-board mass the 1.95 kg figure covers
  but the model does not represent.
- **OpenExo shaft inertia envelope-corrected.** The mesh-derived tensor
  understates inertia because the geometry is too small, so with mass held fixed
  and a real assembly density assumed, `V_true = m/rho`, `s = (V_true/V_mesh)^(1/3)`,
  `I_true = I_mesh * s^2` — the `AGENTS.md` "compute from the mesh and scale it"
  rule anchored on density rather than a known moment. At rho = 2500 kg/m^3 that
  is x7.18 (R) and x7.38 (L). It assumes the real part is a uniform scale-up of
  the stub. `spread` stays 1.00, so only magnitude changes, not shape.
- **Humotech weld groups collapsed onto their primary bodies.** `shin_cuff`,
  `heel_connector` and `sole_attachment` carry geometry at `mass="0"`, with the
  group total on `shin_main` / `heel_ring`. Each CAD assembly maps onto exactly
  one weld group (`shin_*` → `tibia`, `heel_*`/`sole_attachment` → `calcn`), and
  welded bodies sum into the parent's composite inertia, so this reproduces the
  CAD composite exactly. The zeros are exact, not placeholders.

- **Split shoe re-tared to 330 g/side** (was 1.79232 kg) in `STRIDE_L2` and
  `Anatomics_L1`, which share the geometry: 60 % to the soles and 40 % to the
  uppers, split evenly fore/aft — `aft_sole` and `fore_sole` 99 g each,
  `aft_upper` and `fore_upper` 66 g each. The old distribution was heel-biased
  (`aft_sole` alone was 924.5 g, over half the per-side total).
- **`STRIDE_L2` exo re-tared to 770 g/side** (was 849.65 g): the `shank`
  segment carrying the actuator is 590 g, and the 180 g distal budget — four
  linkage bodies plus the carbon plate, which is folded into `foot` — keeps its
  CAD-derived relative distribution (every sub-shank mass × 180/127.44).
- **`STRIDE_L2` per-leg total is now 1.100 kg**, down from 2.642 kg.
- **`Humotech_L1` shoe** re-tared to the same 330 g/side, so all three models
  sharing this mesh set now agree.

### Known-outstanding

> The shoe `diaginertia` values in all three models are still the original
> placeholders scaled by mass. Their implied densities disagree by 7.8x for what
> is one material (`aft_sole` 98, `fore_sole` 186, `aft_upper` 393,
> `fore_upper` 766 kg/m^3), and `mt-check-inertia` puts them at 0.74-0.76x the
> geometry. Masses are right; distributions are not. They want the same
> mesh-based recompute Hippo received.

> `OpenExo_L1`'s `exo_shaft` sits at ~48000-50000 kg/m^3 against its own mesh.
> That number is expected and is the honest record of a stub carrying both the
> actuator and unmodelled off-board mass; the envelope correction above is what
> makes the *inertia* approximately right despite it. Note `mt-check-inertia`
> reports 0 flagged here — a tensor computed from a mesh is self-consistent with
> that mesh however wrong the mesh is, so `rho` is the only column that reveals
> the problem. Supplied meshes are as-received from the OpenExo project.

> `mt-check-inertia` flags `heel_ring_r`/`_l` as REACH: radius of gyration
> 0.1138 m against a mesh reach of 0.0934 m. This is correct behaviour and the
> tensor is right — the Humotech foot meshes cover only 5.7% of the real CAD
> assembly (75.3 cm^3 against 1309.97 cm^3), so the geometry on disk cannot
> corroborate an inertia measured on the real hardware. Resolving the flag needs
> better meshes, not different numbers.

## [0.6.0] — NEU environments (NEUankle, STRIDE) + four new config sections

Adds two Northeastern device environments and the config surface they needed.
Every existing device's `(nq, nu, nbody, nmesh)` signature is unchanged.

### Added

- **`NEUankle_L1`** — powered right transtibial prosthesis: socket → pyramid
  adapter → actively driven ankle (`neuankle_ankle_angle_r`, 50 Nm joint torque)
  → foot plate → cosmetic shell. Same biological scope as `KFoot_L1` / `OSL_A`.
  Every inertial computed from its own mesh by signed-tetrahedron integration.
- **`STRIDE_L2`** — bilateral cable-driven ankle exoskeleton, and the first
  **Level 2** lower-limb device: a real closed chain (Watt six-bar behind each
  ankle, five hinges per side, one net DOF) closed by `equality: joint` quartics
  rather than by the body tree. Bundles the split shoe; 400 N Bowden cables
  (`cable_r`/`_l`); intra-device contact filtered by `contype=2` rather than
  ~30 excludes per side. Verified: hinge exactly coaxial with the biological
  ankle (axis dot −1.000000), plate-to-sole relative rotation constant to
  ±0.002° across the ROM, couplings settling to single-digit microradians, and a
  cable moment arm of 72–117 mm/rad giving 29–47 Nm of plantarflexion at 400 N.
- **`body_overrides`** — override a body's `mass` / `diaginertia` / `fullinertia`
  / `ipos` / `iquat`. The mass-side counterpart to `mesh_replacements`; raises
  rather than silently zeroing a compiler-derived inertia.
- **`equality: type: joint`** — couple two scalar joints by a quartic
  (`joint1`, `joint2`, `polycoef`), for closing a kinematic loop and for tying a
  linkage to the joint it spans. Each name resolves bare-first then prefixed, so
  one entry can couple two device joints or a device joint to an MSK joint.
- **`contact`** — `pairs` and `excludes` on the combined model. Device-XML
  `<contact>` sections do not migrate through `attach_body`.
- **`sensors` / `sensor_removals`** — add and remove sensors; removal plus
  re-addition under the same name is how a sensor gets *re-pointed*.
- Per-MSK `default:` + `<msk_key>:` dispatch for `joint_overrides`, alongside all
  four new sections.

### Fixed

- **`forcerange` / `forcelimited` were dropped** when importing a device's
  tendon-driven actuators, silently discarding an authored force limit. This
  matters because `forcerange` clamps in actuator space, *before* `gear`: a cable
  motor with `gear="-1"` and `forcerange="-400 0"` produces exactly zero force.
- **`joint_overrides` `axis` and `pos` were parsed but never applied** — dead
  config fields that accepted a value and did nothing.
- **Transtibial devices carried the intact shank's mass.** `KFoot_L1`,
  `OpenSourceLeg_A_L1` and `NEUankle_L1` now reduce `tibia_r` to the residuum
  (1.85375 kg), removing ~1.85 kg of phantom mass from the prosthetic side.
- **`tibia2_col_r` reached past the amputation.** On `myolegs`/`myofullbody` that
  collision capsule runs y = −0.14 to −0.35, i.e. 0.13 m beyond the y = −0.219
  amputation and straight through the socket and pylon, and genuinely collided
  with the device. Removed for the transtibial devices.
- **Prosthetic-side sensors were gone with no way back.** Deleting `talus_r`
  cascades away `r_foot`, `r_toes`, `r_ankle_sensor` and `r_mtp_sensor`, dropping
  the baseline's twelve sensors to eight and leaving nothing reading the
  prosthetic side while the intact side kept all four counterparts. Restored for
  all three transtibial devices (minus `r_mtp_sensor`, which has no joint to
  sense on a single-plate foot).
- **K-Foot's five device inertials** were hand-entered and overstated 1.5×–2.5×,
  three of them isotropic placeholders (one with an unnormalized quat that
  resolved to identity). Recomputed from the meshes.
- README's combination matrix was stale: `myolegs22` is buildable, `myofullbody`
  was missing entirely, and `HMEDI_L1` was marked n/a on `myolegs26` despite
  being covered by the smoke tests.

### Known issues

- `Humotech_L1` and `Anatomics_L1` still read foot contact through the baseline
  touch sites, which sit above a shoe sole's contact surface — the same gap
  `STRIDE_L2` fixes with `sensor_removals`. Not addressed here.
- `myolegs22`'s keyframes have the right leg's `ankle_angle_r` / `mtp_angle_r`
  values shifted by one slot (upstream in `myo_sim` / `reduce_legs`, not here);
  `squat` puts 0.349 rad on the right MTP. The other three MSKs ship no
  keyframes, so only `myolegs22` is affected.
- `STRIDE_L2` on `myolegs` / `myofullbody`: those models have a `subtalar_angle`
  DOF the 26/22-muscle ones lack. A single-plane linkage cannot follow
  inversion/eversion and nothing couples the plate to subtalar, so under subtalar
  motion the plate and sole separate with no force resisting it.

## [0.3.0] — in-memory pipeline (myo_sim integration, Phase 2)

Moves model surgery in-memory and unlocks the torso-composed models.

### Changed

- **Single-phase, in-memory pipeline.** `registry._resolve_msk` returns a live
  human `MjSpec` (composed by `myo_sim`, scene stripped) and `ModelCombiner`
  does all removals on it via `spec.delete` (`utils.strip_myosuite_scene_spec`,
  keyframe decompose/rebuild by joint name). The human model is never serialized
  to XML — required for torso-composed models, whose `to_xml` doesn't round-trip
  (merged fragment defaults yield a nested unnamed `<default>`). `resolve()` now
  returns `(MjSpec, Path)`.
- **`mujoco>=3.3.4`** (from `==3.3.3`) for `MjSpec.delete`. The dev env uses the
  lowest compatible version to stay close to myoassist's `3.3.3`.
- **`myolegs` (80-muscle, passive torso) is now buildable**, along with every
  device — including HMEDI (torso band) on `myolegs`.
- **OSL configs re-tuned** for the composed `myolegs` geom names
  (`r_fibula`→`fibula_r`, `r_tibia`→`tibia_r`, `r_femur`→`femur_r`).

### Removed

- **The ElementTree "Phase 1" preprocess** (removal/inline/cascade/terrain
  passes) — superseded by in-memory `spec.delete`. `preprocess.py` now holds
  only device-XML prep + the `KeyframeData` container.

### Notes

- `spec.delete` cascades subtrees + sensors/actuators/tendons but not contact
  `<pair>`s (scrubbed manually). It also removes spanning muscles the old
  re-anchor path preserved (e.g. OSL_KA quadriceps), which is valid for
  above-knee amputation. `tendon_modifications` on a *surviving* tendon are not
  yet supported in-memory (no bundled config needs it).
- Caching / XML export is unreliable for composed models (combined `to_xml`
  hits the same nested-default issue); `load_combined` raises on `cache_dir`.

## [0.2.0] — myo_sim composed-model integration (Phase 1)

Wires `assist_sim` onto `myo_sim`'s `mm_refactor` branch, where leg models are
composed at runtime rather than shipped as static XML.

### Changed

- **MSK resolution now composes via `myo_sim.build_spec`.** `_resolve_msk` calls
  `myo_sim.build_spec(<model>)`, serializes the returned `MjSpec`, strips the
  bundled myosuite scene, and caches a model-only XML (keyed by the myo_sim +
  mujoco versions) that feeds the existing preprocess+combine pipeline. Replaces
  the old `importlib.resources` `(subpackage, filename)` lookup, which pointed at
  static files that no longer exist. `_COMPATIBLE_MSK_KEYS` entries are now
  `_MskSource(myo_sim_model, min_mujoco, note)`.
- **MSK keys now mirror the myo_sim model names** (`myolegs`, `myolegs26`,
  `myolegs22`), replacing the former `myoLeg80` / `myoLeg26_3D` / `myoLeg22_2D`.
- **`myolegs26`** (legs-only, 26-muscle) is wired and tested; it is the only MSK
  buildable on the pinned `mujoco==3.3.3`.
- **`get_available_combinations`** uses a cheap availability check (no compile at
  import time; models are composed lazily on first resolve).

### Added

- **`utils._strip_myosuite_scene`** — removes the myosuite scene (floor,
  backdrop, pedestal, logo, scene lights/cameras) so composed MSKs enter the
  pipeline model-only.

### Gated / planned

- **`myolegs`** (80-muscle, passive torso) needs `mujoco>=3.3.4` for its
  `MjSpec.delete`-based conversion — resolving it on 3.3.3 raises a clear
  `ImportError` (Phase 2).
- **`myolegs22`** has no source yet (a planned 26→22 mjspec reduction) and
  raises a clear `ValueError` when resolved.

## [0.1.0] — Initial release

First public release. Ports the model-combination pipeline and aligns the package
for PyPI distribution.

### Added

- **Two-phase combination pipeline.** Phase 1 is an `ElementTree` pass
  over the MSK XML that handles removals (bodies, geoms, actuators,
  tendons, terrain) and cascade cleanup; Phase 2 is an `MjSpec`-driven
  attach pass that grafts device bodies onto the MSK, imports device-side
  tendons + actuators, applies joint overrides, and rebuilds keyframes
  by joint name. Runs on `mujoco==3.3.3`.
- **Explicit MSK registry.** `_COMPATIBLE_MSK_KEYS` in
  `assist_sim.registry` enumerates the three pipeline-compatible MSK
  variants (`myolegs22`, `myolegs26`, `myolegs`); files are resolved
  through `myo_sim` via `importlib.resources`.
- **Device autodiscovery.** Any `models/<DeviceDir>/<variant>config.yaml`
  is picked up on import. Seven bundled devices: `DephyExoBoot_L1`,
  `HMEDI_L1`, `Humotech_L1`, `OpenExo_L1`, `OpenSourceLeg_A_L1`,
  `OpenSourceLeg_KA_L1`, `Tutorial_L1`.
- **Per-MSK config overrides.** YAML sections `attachments`,
  `tendon_modifications`, `keyframe_overrides`, `actuator_removals`,
  `tendon_removals`, `mesh_replacements`, and `geom_removals` accept a
  `default:` + `<msk_key>:` dispatch form for MSK-specific variations.
- **Device-side tendon + actuator import.** Spatial tendons and
  tendon-transmission actuators authored in a device's `model.xml` are
  imported into the combined spec with the device prefix.
- **Geom removals.** New `geom_removals` schema section for surgical
  geom deletion (e.g. dropping the fibula geom when a residual stump mesh
  covers both tibia + fibula on transtibial amputation).
- **Model-only exports.** The terrain include is stripped from exported
  XMLs; downstream consumers (e.g. `myoassist.terrains`) layer the scene
  on top. Skybox-rendering compatibility preserved by keeping the
  texture+material binding the renderer requires.
- **Public Python API.** `load_combined_model`, `load_combined`,
  `resolve_model_path`, `get_available_combinations`,
  `validate_combination`, `DeviceConfig`.
- **CLI.** `python -m assist_sim list | validate | combine` and the
  `assist-sim` script entry point.
- **Opt-in local caching.** `cache_dir=` argument to
  `load_combined_model`; cache key includes input file mtimes and
  `__version__` so stale entries invalidate automatically.
- **Quickstart example.** `examples/quickstart.py` opens a paused
  `mujoco.viewer` at the first keyframe of a combined model with
  per-MSK initial camera pose (result of 22/26 vs 80 muscle world frame differences).
- **Documentation.** `README.md` plus `docs/` tree covering concepts,
  usage, YAML schema reference, available models, troubleshooting, and
  task-focused how-to guides.
- **Test suite.** 50 unit tests covering preprocess passes, registry
  autodiscovery, per-MSK overrides, tendon edits, mesh dedup, validator,
  terrain strip, and end-to-end smoke (50 tests). 24 additional tests
  gated by `@needs_myo_sim` are skipped when `myo_sim` isn't installed.
- **Wheel-installable package.** Device configs + XMLs + meshes ship
  inside the wheel under `assist_sim/models/`. `pip install assist_sim`
  gives a user the full bundled device set with no extra setup.

<!-- Only versions with a git tag get a link. Tagging started at v0.7.0, so the earlier
     sections above are history without a ref to compare against; add a line here when a
     release is tagged rather than backfilling tags for versions nobody will diff. -->

[Unreleased]: https://github.com/neumovelab/assist_sim/compare/v1.1.0...HEAD
[1.1.0]: https://github.com/neumovelab/assist_sim/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/neumovelab/assist_sim/releases/tag/v1.0.0
[0.7.0]: https://github.com/neumovelab/assist_sim/releases/tag/v0.7.0
