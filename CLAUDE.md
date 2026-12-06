# CLAUDE.md

## What this is
rapid-transport (ICRA 2019, Pham & Pham, "Critically fast pick-and-place with
suction cups"): a Python 2 / OpenRAVE motion pipeline for transporting objects held
by a suction cup as fast as possible without losing them. Steps: (1) model the
suction cup contact (N point contacts with linearized friction + suction force),
compute the set of feasible contact wrenches with pycddlib (H-rep -> V-rep) and an
inner polyhedral approximation guided by a dynamic model (`ContactSimplifier`);
(2) plan a collision-free path (OpenRAVE BiRRT + ParabolicSmoother);
(3) retime it with TOPP-RA (toppra) under joint velocity/acceleration limits plus
the "object transportation" constraint: the wrench needed to move the object
(from its mass/inertia and the robot kinematics) must stay in the contact set.

## Layout
- `transport/` - `contact.py` (Contact, loads A,b coefficients), `solidobject.py`
  (object mass/inertia/attachment), `toppra_constraints.py`
  (`create_object_transporation_constraint`), `contact_simplifier.py`,
  `poly_contact/` (convex hulls, simplification), `profile_loading.py` (YAML
  "database" in `data/`), `console/` (`transport.paper` entry point: `pick-demo`,
  `simplify-contact`, `robust-experiment`).
- `scripts/generate_contact_constraint.py` - the contact constraint approximation;
  asks before saving `analytical_rigid1234.npz` in the cwd.
- `data/` - YAML profiles (contacts, objects, robots, trajectories),
  `data/contact_data/analytical_rigid1234.npz` (the paper's constraint),
  `data/scenarios/*.scenario.yaml` (pick-and-place scenes; exp2 = the filmed demo).
- `models/` - OpenRAVE worlds / Denso VS060 + FT sensor + suction cup models.
- `tests/` - pytest; several tests reference files that are not in the repo
  (`data/lab1.env.xml`, old profile ids).

## Build / run (native)
Ubuntu 16.04, OpenRAVE (crigroup/openrave-installation), toppra (README: 86cd270; the code actually needs >= 29c008f; needs
the hungpham2511/qpOASES fork Python bindings, ecos, cvxpy<1.0), then
`pip install -r requirements.txt; python setup.py develop`.
`transport.paper pick-demo --scene scenarios/exp2.scenario.yaml -m RUN` (paths are
relative to `data/`). `-e 3` sends trajectories to a real Denso via ROS (not used).

## Docker (replication)
- `Dockerfile`: ros:kinetic-ros-base-xenial + FCL 0.5.0 + OpenRAVE 7c5f5e27 built
  from source (same layers as the robotsp replication) + pip 20.3.4 for py2.7 with
  pinned numpy 1.16.6 / scipy 1.2.3 / cvxpy 0.4.11 / pycddlib 2.1.0 + qpOASES fork +
  toppra 0cb963e (README pins 86cd270, too old for the code's constraint API). IKFast for the suction-cup manipulators is generated at build
  time (`docker/prepare_ikfast.py`).
- `docker/run_demo.sh` (default CMD): pytest (informational), the contact
  constraint generation script, and `docker/pick_demo_headless.py` (pick-demo on
  exp2 in OpenRAVE simulation, auto-answers prompts, also retimes each transport
  path with kinematic limits only for comparison). Ends with `[demo] RESULT: PASS|FAIL`.
- `docker build --progress=plain -t osrr/hungpham2511__rapid-transport:demo .`
  `docker run --rm --name osrr_rapidtransport osrr/hungpham2511__rapid-transport:demo`
  Env: `DEMO_SCENE=scenarios/exp1.scenario.yaml`, `DEMO_SKIP_TESTS=1`.
