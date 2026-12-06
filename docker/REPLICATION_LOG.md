---
venue: ICRA
year: 2019
repo: hungpham2511__rapid-transport
url: https://github.com/hungpham2511/rapid-transport
commit: b1069ec
paper: Critically fast pick-and-place with suction cups
languages: Python (2.7)
ros: none (optional ROS 1 Kinetic hooks for the real Denso, not used)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/pick_demo_headless.py, docker/prepare_ikfast.py
base_image: ros:kinetic-ros-base-xenial
gpu_required: "no"
data: bundled (OpenRAVE models, object/contact YAML profiles, data/contact_data/analytical_rigid1234.npz, scenarios/exp2)
demo: pytest (informational) + scripts/generate_contact_constraint.py (suction-cup contact wrench set via cdd + ContactSimplifier) + headless pick-demo of the paper's exp2 scenario (4 objects, BiRRT + TOPP-RA with the contact-stability constraint) in OpenRAVE, with kinematic-only retiming for comparison
run_command: docker build --progress=plain -t osrr/hungpham2511__rapid-transport:demo . && docker run --rm --name osrr_rapidtransport osrr/hungpham2511__rapid-transport:demo
result: partial
result_detail: exp2 pick-and-place 4/4 objects picked, retimed with the contact constraint and placed (run() True, 10.7 s); contact constraint lengthens the transport motions of the 2 heavier objects 1.31x/1.23x (2.2x with 3x faster joints); constraint generation 53-60 vertices / 2317-2759 faces (bundled 3099 faces); pytest 16 passed, 27 failed + 5 errors (stale tests)
fixes: OpenRAVE 0.9 + FCL 0.5.0 from source (layers shared with the robotsp replication); pip 20.3.4 for py2.7 with --ignore-installed and py2 pins (numpy 1.16.6, scipy 1.2.3, cvxpy 0.4.11, pycddlib 2.1.0, ecos, scs); toppra 0cb963e instead of the README's 86cd270 (code needs the compute_constraint_params(..., scaling) API); toppra installed with pip --no-deps (setup.py install pulled pytest-cov 7.1); qpOASES fork Python bindings; IKFast pre-generated at build time; headless driver auto-answers raw_input and clears placed objects (overlapping goal poses)
image_size: 2.06 GB
build_minutes: 5 (OpenRAVE/FCL layers cached; about 20 more from scratch)
work_minutes: 30
date: "2026-12-06"
---

## Summary
rapid-transport is the Python 2 / OpenRAVE code of the paper. It builds and runs headless in an Ubuntu 16.04 image on CPU. The default container runs three steps:

1. The unit tests. These are informational: 16 pass, and the rest are stale.
2. The paper's contact-stability constraint approximation, `scripts/generate_contact_constraint.py`.
3. The paper's pick-and-place demo (`transport.paper pick-demo`, scenario `exp2`, the filmed experiment), simulated in OpenRAVE.

All 4 objects are approached, grabbed, transported along a TOPP-RA retimed path with the suction-cup contact constraint, and placed. The run ends with `[demo] RESULT: PASS`.

The driver also retimes each transport path with joint limits only, for comparison. For the two light objects the contact constraint is inactive at the nominal Denso limits. For the two heavier objects it makes the motion 1.31x and 1.23x longer, and with 3x faster joints it binds on all 4 paths. This matches the paper's point: the fastest motion that keeps the object is limited by the suction cup, not by the robot.

## Repository
- `transport/` holds the package:
  - contact model and object model
  - `toppra_constraints.py`, the object transportation constraint for toppra
  - `contact_simplifier.py` and `poly_contact/`, for convex hull simplification
  - a YAML profile "database" in `data/`
  - the console entry point `transport.paper` with `pick-demo`, `simplify-contact` and `robust-experiment`
- `scripts/generate_contact_constraint.py`: the H-rep to V-rep conversion with cdd, then the simplification guided by a dynamic model.
- `models/`: the OpenRAVE Denso VS060 with FT sensor and suction cup, the worlds and the objects. `data/scenarios/` holds the pick-and-place scenes.
- Dependencies: OpenRAVE, toppra (the README pins 86cd270), qpOASES (hungpham2511 fork), cvxpy < 1.0, pycddlib. The code is Python 2 only.

## Steps
1. Read the README, setup.py, vagrant-build/Vagrantfile (Ubuntu 16.04 + crigroup/openrave-installation), the console code and the tests. There are no neural networks and no GPU use.
2. The Dockerfile reuses the exact OpenRAVE/FCL layers of the ICRA 2018 crigroup__robotsp replication: ros:kinetic xenial, FCL 0.5.0, OpenRAVE 7c5f5e27. They came from the build cache, so they did not rebuild.
3. First build error:
   `Cannot uninstall 'scipy'. It is a distutils installed project`
   Fix: `pip install --ignore-installed`, using pip 20.3.4 from get-pip 2.7 with py2 pins.
4. The import check crashed with `Floating point exception (core dumped)` at interpreter exit. A bare `import openravepy` with numpy 1.16 does this; with numpy 1.11 it does not, and once an Environment has been created the exit is clean. I dropped the check. The headless driver destroys the env and leaves with `os._exit`.
5. First demo run, at toppra 86cd270 as in the README:
   `TypeError: compute_constraint_params() takes exactly 4 arguments (3 given)`
   The repo's ObjectTransportationConstraint uses the `scaling` argument, which toppra added in 29c008f (2018-10). I switched to toppra 0cb963e (2019-02-21), the last develop commit before the repo's HEAD date (2019-03-22). Its `setup.py install` then failed while fetching pytest-cov 7.1 (`Couldn't find a setup script`), so it is installed with `pip install --no-deps --no-build-isolation .`.
6. Second run: objects 1 and 2 passed. Object 3 failed with `goal 0 fails constraints` and then `AttributeError: 'NoneType' ... GetConfigurationSpecification`. The goal poses of consecutive objects overlap (object2 at x=0.34 and object1 at x=0.36, same y and z), and the earlier object was still in the scene. In the real experiment the operator is asked to confirm before each release. The headless driver therefore moves each placed object out of the workspace before the next pick, playing that operator. Upstream code is unchanged; the driver only wraps `check_continue`/`verify_transform` on the instance.
7. Added the comparison of kinematic-only and contact-constrained retiming, and a 3x-limits study, through a wrapper around `toppra.retime_active_joints_kinematics`.
8. Full run passes in 33 s. Host load average was about 20 at the time (`uptime`: 20.39, 13.25, 11.04), because other replications were running.

## Result
```
===== [2/3] contact stability constraint generation =====
Computed convex hull has 53 vertices and 2317 faces
[demo] generated constraint: A (2317, 6), b (2317,); bundled (paper) constraint: A (3099, 6), b (3099,)
[demo] CONSTRAINT RESULT: PASS
===== [3/3] pick-and-place demo (scenarios/exp2.scenario.yaml), simulated in OpenRAVE =====
 - MOVE duration      :0.840598 secs
 - TOTAL duration     :1.941735 secs   (object3 westone; the other objects similar, 2.1-2.6 s)
[demo] transport retime: contact-constrained 0.841 s, kinematic-only 0.841 s (ratio 1.00), TOPP-RA w/ contact took 0.079 s
[demo]   with 3.0x joint vel/acc limits: contact-constrained 0.508 s, kinematic-only 0.450 s (ratio 1.13)
[demo] transport retime: contact-constrained 0.729 s, kinematic-only 0.729 s (ratio 1.00), TOPP-RA w/ contact took 0.082 s
[demo]   with 3.0x joint vel/acc limits: contact-constrained 0.488 s, kinematic-only 0.418 s (ratio 1.17)
[demo] transport retime: contact-constrained 0.948 s, kinematic-only 0.722 s (ratio 1.31), TOPP-RA w/ contact took 0.091 s
[demo]   with 3.0x joint vel/acc limits: contact-constrained 0.916 s, kinematic-only 0.409 s (ratio 2.24)
[demo] transport retime: contact-constrained 1.243 s, kinematic-only 1.010 s (ratio 1.23), TOPP-RA w/ contact took 0.095 s
[demo]   with 3.0x joint vel/acc limits: contact-constrained 1.215 s, kinematic-only 0.567 s (ratio 2.14)
[demo] scene scenarios/exp2.scenario.yaml: 4 objects, run() returned True in 10.7 s
[demo] 4/4 transport motions retimed with the contact constraint
[demo] fast-limit study: 4/4 paths slower with the contact constraint (mean ratio 1.67)
[demo] PICK RESULT: PASS
[demo] RESULT: PASS
```
Pytest result: 27 failed, 16 passed, 2 skipped, 5 errors. All failures and errors come from stale tests:
- 16 call `compute_constraint_params` with the old two-argument API.
- The rest refer to contact profiles that are no longer in `data/contacts.yaml` (`test`, `test2`, `contact1`, `suctioncup_kindlebox2_fortesting`) or to npz files that are not in the repo.
- `test_generate_twist` uses a removed function.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hungpham2511__rapid-transport.git
cd hungpham2511__rapid-transport
docker build --progress=plain -t osrr/hungpham2511__rapid-transport:demo .
docker run --rm --name osrr_rapidtransport osrr/hungpham2511__rapid-transport:demo
# options: -e DEMO_SKIP_TESTS=1, -e DEMO_SCENE=scenarios/<scene>.yaml
```

## Limitations / notes
- This is simulation only, in OpenRAVE with no physics: it checks that the planning and retiming pipeline works and that the contact constraint is enforced. It does not show that objects stay attached on a real robot. The real-robot mode (`-e 3`, ROS `denso_control`) needs the hardware.
- The contact constraint generated at run time has 53-60 vertices and 2317-2759 faces, against 3099 faces in the bundled file. It changes between runs (random sampling in ContactSimplifier), and the script's PA is 22 N while the bundled profile says 20 N. The demo uses the bundled paper constraint.
- The scenario `exp1` refers to a contact profile (`bigcup_bluenb_1608823082`) that is not in the repo. `test0` uses a different world and profiles; it was not tried.
- At start-up OpenRAVE reports "Object object2/object4 is in collision": the objects start overlapping in the bin. This is harmless, and the original code also only logs it.
- The paper's success-rate and cycle-time results on the real Denso were not reproduced. The 3x-limit study is an addition by this replication, not a paper experiment.
- No GPU used; the whole pipeline runs on CPU.
- Reviewer note (result changed from success to partial): the paper's main claim is experimental: critically fast pick-and-place on the real Denso robot, keeping objects attached with shorter cycle times than conservative baselines. This replication runs the planning and retiming pipeline with the contact-stability constraint in OpenRAVE without physics, so it does not check that the constraint keeps the objects attached, or the paper's success rates and cycle times. The algorithmic pipeline itself (constraint generation, TOPP-RA retiming under the contact constraint) works.
