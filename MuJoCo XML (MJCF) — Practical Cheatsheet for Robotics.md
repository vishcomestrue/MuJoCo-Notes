MuJoCo XML (MJCF) — Practical Cheatsheet for Robotics
===================================================================

**Goal**: Quickly look up important MJCF tags & attributes, what they do, and how they affect simulation & control. Focused on robotics (quadrupeds, arms, mobile bases), consistent with the official MuJoCo docs.

> Tip: Keep this file next to your model and search it when tuning contacts, actuators, or solver options.

---
## 1) `<mujoco>` (root)
------------------
Defines the whole model and holds global sections.

**Key children**
- `<option>`: global physics/integration/solver settings.
- `<compiler>`: compile-time behavior (units, limits inference, mass balancing).
- `<size>` / `<statistic>`: memory limits and model extent/meansize overrides.
- `<asset>`: meshes, textures, materials, heightfields, skins.
- `<worldbody>`: scene tree (bodies, geoms, joints, sites, lights, cameras).
- `<tendon>`, `<actuator>`, `<sensor>`, `<equality>`, `<keyframe>`, `<contact>`, `<visual>`, `<default>`, meta like `<include>`, `<frame>`, `<composite>`, `<flexcomp>`.

**Why it matters**: This structure governs both model composition and where attributes are defined.


## 2) `<compiler>` — compile-time behavior
-------------------------------------
Affects how MJCF is parsed and validated; **no effect at runtime** once compiled.

Common attributes:
- `angle="degree|radian"`: author in deg if you like; engine stores radians.
- `autolimits="true|false"`: if `true`, joint/tendon/actuator limits are inferred from the presence of a `range` attribute (you don’t need `limited="true"`).
- `settotalmass="<M>"`: scales all moving-body masses/inertias to achieve total mass `M` (world mass excluded). Handy for model normalization.
- `boundmass`, `boundinertia`: enforce lower bounds to avoid singular inertias.
- `meshdir`, `texturedir`, `assetdir`: base folders for assets.
- `alignfree`: adjust freejoint frame alignment in compilation.
- `saveinertial`, `inertiafromgeom`: control inertial auto-generation/persistence.

**Impact**: Prevents common authoring pitfalls (massless links, missing limits), makes unit handling explicit, and can normalize model mass for consistent control tuning.


## 3) `<option>` — physics, solvers, integrators
-------------------------------------------
Copied into `mjModel.opt`; **affects runtime simulation**.

Core attributes:
- `timestep`: simulation step (e.g., `0.002` → 500 Hz physics). Smaller = more accurate/expensive; affects control update cadence.
- `integrator="Euler|RK4|implicit"`: Euler is fast; RK4 better accuracy without stiffness; implicit for stiff systems.
- `solver="PGS|CG|Newton"` & `iterations`, `ls_iterations`: contact/constraint solver and iterations; higher iterations improve convergence (fewer penetrations) at a cost.
- Global dynamics: `gravity`, `density`, `viscosity`; contacts: `o_solref`, `o_solimp`, `o_margin`, `o_friction`; CCD/NS iterations for robustness.

`<flag>` sub-element toggles features like: `eulerdamp`, `warmstart`, `clampctrl`, `multiccd`, `midphase`, `nativeccd`, `energy`, `autoreset`, etc.

**Impact**: Primary levers for stability vs performance. Contacts (o_solref/o_solimp) act as **global defaults** (per-geom overrides exist).


## 4) `<size>` and `<statistic>`
-------------------------
- `<size>`: memory budgets (`nconmax`, `njmax`, stacks, userdata slots per object type). Increase if you hit warnings about maximum contacts or stack size.
- `<statistic>`: override auto-computed model `extent`, `center`, `meansize`, `meanmass`, `meaninertia`. Useful for camera clipping, scale, and force-visualization normalization.

**Impact**: Prevents runtime allocation limits; stabilizes viz scaling and near/far planes.


## 5) `<asset>`
----------
Holds reusable resources.
- `<mesh file=... scale=... refpos=... refquat=... builtin=...>`
- `<texture type="2d|cube|skybox" file=...>` and `<material>` with PBR-ish params (`rgba`, `specular`, `metallic`, `roughness`, layers).
- `<hfield>` for height maps; `<skin>` for skinned visuals.

**Impact**: Visual fidelity, collision via mesh geoms (though primitives are more stable/fast). Use `smoothnormal` to fix shading; prefer **primitive geoms** for collision when possible.


## 6) `<default>` — DRY presets (shortcut stacks)
-------------------------------------------
Define reusable property bundles:
```xml
<default>
  <default class="robot">
    <geom contype="1" conaffinity="1" condim="3" friction=".8 .005 .0001" />
    <joint damping="1" armature="0.02" frictionloss="0.0" />
    <motor gear="1" ctrllimited="true" ctrlrange="-1 1" />
    <position kp="300" forcerange="-50 50" />
  </default>
</default>
```
- Classes apply to descendants that set `class="robot"`. Order of actuator **shortcuts** in a class matters (they write into one underlying `<general>` template).

**Impact**: Centralized tuning; consistent properties across many elements.


## 7) `<worldbody>` → body tree
--------------------------
Each `<body>`:
- Pose (`pos`, `quat`/Euler/axis-angle), optional `childclass` to pull defaults.
- `<inertial>`: `mass`, `diaginertia`, and inertial frame offset (`pos`, `quat`). Prefer measured/identified inertias when available.
- `<joint>`: defines DoFs; order matters (transforms apply in sequence). Types: `hinge`, `slide`, `ball` (via type), or free base via `<freejoint>`.
- `<geom>`: collision/visual shapes attached to body (multiple allowed).
- `<site>`: named frames/probes (for sensors, targets, IK, foot contact).
- `<camera>`, `<light>`, `<plugin>`, meta: `<frame>`, `<attach>`, `<composite>`, `<flexcomp>`.

**Impact**: The **order** of `<joint>`s in a body determines compound axes transforms; errors here create non-intuitive kinematics.


## 8) `<joint>` — DoFs
------------------
Key attributes:
- `type="hinge|slide|ball"` (implicit if axis is given for hinge/slide).
- `axis`: hinge/slide direction in parent frame.
- `range="min max"` with `limited="true"` (or rely on `autolimits`).
- Passive properties: `damping` (viscous), `frictionloss` (Coulomb), `armature` (reflected rotor inertia), `stiffness` (spring), `springref` (rest pos).
- Constraint/limit solvers: `solreflimit`, `solimplimit` (for soft limits), same for friction: `solreffriction`, `solimpfriction`.
- Control-related hints: `actuatorfrcrange`, `actuatorfrclimited`, `actuatorgravcomp` (gravity comp factor).

**Impact**: Damping/armature stabilize high-gain control; ranges and soft limits protect against solver blow-ups and unrealistic motion.


## 9) `<geom>` — shapes, contact & friction
--------------------------------------
Key attributes:
- `type="capsule|cylinder|sphere|ellipsoid|box|plane|mesh|hfield"` etc.
- `size`: shape parameters (e.g., capsule: radius, half-length).
- `pos`, orientation, or `fromto` for capsules/cylinders along a segment.
- **Contact model**: 
  - `friction="slide torsion roll"` (3 numbers).
  - `solref` (time-constant & damping ratio) and `solimp` (impedance curve) — control **softness** of contacts.
  - `solmix`, `priority`: how pairwise contacts blend; higher `priority` dominates; otherwise weighted by `solmix` of each geom.
  - `margin`, `gap`: contact padding & allowed separation.
  - `contype`, `conaffinity`: collision filtering bitmasks.
  - `condim=1|3|4|6`: friction dimensionality (1: sliding only; 3: +torsion & rolling per settings; 4/6 advanced).
- Rendering: `group`, `rgba`, `material`, `shellinertia` (visual-only mass shell).

**Impact**: These parameters dominate stability of locomotion/grasping. Small changes in `solref/solimp/friction` and `size` can drastically alter footstick/slip and impact restitution.


## 10) Contact parameter intuition (solref, solimp, mixing)
--------------------------------------------------------
- `solref`: **reference** parameters for constraint stabilization, typically given as `(timeconstant, dampratio)` in MuJoCo’s *indirect* form. Smaller timeconstant → stiffer/“harder” contacts; higher damping ratio → less bounce.
- `solimp`: **impedance** parameters controlling how constraint stiffness ramps up with penetration (or how friction ramps with slip). A 5-tuple controlling midpoint, width, and power exponents for smoothing.
- When two geoms touch: the engine blends parameters using `priority` and `solmix`; **higher priority wins**, otherwise weights ∝ `solmix_i / sum`. If either geom uses a **direct** (non-positive) `solref`, the element-wise **minimum** is used.

**Impact**: Tune foot contacts by (1) ensuring reasonable radii/box sizes, (2) making normal contacts sufficiently stiff (small timeconstant) but well-damped to avoid bounce, and (3) enabling torsion/rolling friction only if needed for stability (more expensive).


## 11) `<site>`
----------
Lightweight named frames; used for sensors (`accelerometer`, `gyro`, `framelinvel`/`frameangvel`), controllers (foot targets), IK, and logging.

**Impact**: Prefer sites for anything you intend to reference from code/sensors.


## 12) `<camera>` and `<light>`
------------------------
- `<camera>`: pinhole or orthographic, targeting modes like `mode="trackcom"`/`target="body"`; tuning `fovy`, `znear`/`zfar` via `<visual>` or camera attributes for clean visuals.
- `<light>`: directional/point/spot with `intensity`, `cutoff`, `exponent`, `range`, `castshadow`.


## 13) `<tendon>`
------------
Two types:
- `<spatial>`: wraps over bodies/sites (via `<site>`s or `<geom>` path); sensitive to kinematic routing order.
- `<fixed>`: linear combination of joint coordinates.

Attributes: `limited`, `range`, `springlength`, `stiffness`, `damping`, `margin`, and **constraint** analogs (`solreflimit`, `solimplimit`).

**Impact**: Use for cable transmissions, coupled joints, or compliance.


## 14) `<actuator>`
--------------
Actuator **elements** (shortcuts) write into an underlying `<general>` actuator:
- `<motor>`: direct force/torque source scaled by `gear` (and optionally `gainprm`, `biasprm` mappings).
- `<position>`: servo on joint q; stiffness `kp` (and optional `kv` implicit damping). Good default for joint-space control.
- `<velocity>`: servo on qdot; acts like viscous drive to target velocity.
- `<cylinder>`: hydraulic/pneumatic style along a site or slider (`length`, `width` mappings).

Shared attributes:
- `name`, `joint` **or** `site`/`tendon` targets; `gear` (incl. spatial 6D gear for mapping); `ctrllimited/ctrlrange`, `forcerange`, `actlimited/actrange`.
- Dynamics & mappings: `kp`, `kv`, `frictionloss`, `gainprm`, `biasprm`, `dynprm`, `clearprefix` (via defaults), `cranklength` (for cylinders), `user` slots.
- Grouping & disable: `group` and global `actuatorgroupdisable` in `<option>`.

**Impact**: Choice of actuator affects control structure and stability. For torque-level control use `<motor>`; for high-level tracking, start with `<position>` and tune `kp`/`kv` and joint damping/armature.


## 15) `<sensor>`
------------
Common sensors:
- IMU-like: `<accelerometer>`, `<gyro>`, `<velocimeter>` at a `site`.
- Poses: `<framepos>`, `<framequat>`, `<framexaxis/yaxis/zaxis>` for any object.
- Velocities: `<framelinvel>`, `<frameangvel>`; forces/torques: `<jointforce>`, `<force>`, `<torque>` on sites.
- Others: `<touch>`, `<rangefinder>`, `<jointpos>`, `<jointvel>`, `<tendonpos>`, `<tendonvel>`, `<actuatorpos>`, `<actuatorvel>`, `<subtreecom>`, cameras as sensors.

**Impact**: Mirror the signals you’ll have on the real robot; match noise/latency in your control stack if needed.


## 16) `<equality>` (soft constraints)
---------------------------------
Types: `weld`, `connect`, `joint`, `tendon`, `limit`, `slide`, etc. Used to soft-attach bodies, lock relative DoFs, tie joints/tendons, or impose bilateral constraints.

**Impact**: Powerful for fixtures, grasping aids, and modeling couplers without adding rigid joints.


## 17) `<contact>`
-------------
Global contact inclusion/exclusion filters (by geom name, class, or pair), and overrides for default contact parameters for specific geom pairs.

**Impact**: Use to disable self-collision for adjacent links, or strengthen specific contact pairs without touching per-geom settings.


## 18) `<keyframe>`
--------------
Named states for reset/teleport (qpos, qvel, actuator states). Great for testing controllers from consistent poses.


## 19) `<visual>`
------------
Tuning of visualizer rendering (force/torque scale, transparency `alpha`, fog, clip planes `znear/zfar`, shadow params, skybox).


## 20) Meta: `<include>, <frame>, <attach>, <composite>, <flexcomp>`
----------------------------------------------------------------
- `<include file="...">`: textual include (legacy; consider `<attach>` where applicable).
- `<frame>`: pure transform wrapper that disappears on compile—organize body trees cleanly.
- `<attach>`: procedural instancing/attachment of sub-models.
- `<composite>` and `<flexcomp>`: generate soft bodies, lattices, and skinning; advanced modeling of deformables.


Practical Tuning Recipes
------------------------
**A. Foot-ground contact (quadruped)**
1. Use primitives (capsule/sphere/box) for feet collision; set sensible radii (1–3 cm for small bots) and condim=3 with torsion tiny but nonzero.
2. Start from global `o_solref`/`o_solimp` defaults; make contacts **stiff but well-damped** (short timeconstant, damping ratio ~0.8–1.2) to reduce bounce.
3. Increase solver `iterations` if you see penetration jitter; consider `implicit` integrator for very stiff feet.
4. Use `margin` small but positive; avoid `gap` unless modeling preloaded separations.
5. Ensure consistent friction across ground/foot; disable self-collisions for adjacent links with `<contact>` include/exclude.

**B. Position servos**
- Begin with `<position kp="...">` and joint `damping` nonzero. If oscillations: lower `kp`, raise joint `damping` or actuator `kv` (if exposed). Add `armature` to emulate motor inertia and improve numerical damping.

**C. Slipping or sticky contacts**
- Too slippery: raise sliding friction (`friction[0]`), add torsion/rolling friction, or increase normal stiffness (smaller solref timeconstant).
- Too sticky or jittery: reduce torsion/rolling friction; increase damping ratio in `solref`; check timestep/solver iterations.

**D. Free-floating base**
- Use `<freejoint>` on root body. For control, estimate base pose from IMU sites (`accelerometer`, `gyro`, `framequat`) and consider gravity compensation via `actuatorgravcomp` per joint.


Gotchas & Best Practices
------------------------
- **Joint order matters** inside a `<body>`: transformations apply sequentially.
- **Actuator shortcut order** in `<default>` matters: later ones overwrite the single internal `<general>` template.
- Prefer **primitive geoms** for collisions; keep visual meshes separate (e.g., `group`=2 visuals hidden in physics).
- Keep **timestep × control frequency** consistent; avoid overly large controller gains at coarse timesteps.
- Don’t overuse `frictionloss` at joints—prefer explicit `<velocity>` or `<motor>` actuators for damping/control effects.
- Use `<keyframe>` for repeatable tests and regression checks.

——

Appendix: Quick Attribute Reminders
-----------------------------------
- `friction="μ_slide μ_torsion μ_roll"`
- `solref="tc dr"` (indirect form): time-constant `tc` ↓ → stiffer; damping ratio `dr` ↑ → less bounce.
- `solimp="imp[0..4]"` (5 numbers): shape of softening/transition curve.
- `condim=1|3|4|6`: friction dimensions enabled.
- `contype`, `conaffinity`: bitmasks for contact filtering.
- `forcerange`, `ctrlrange`: actuator saturation; be explicit for safety.
- `kp`, `kv`: position/velocity servo gains (actuator), not to be confused with joint `stiffness`/`damping`.
- `armature`: adds inertia on the joint axis, improving stability with high gains.

——
