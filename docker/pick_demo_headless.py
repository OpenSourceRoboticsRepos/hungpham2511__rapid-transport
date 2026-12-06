#!/usr/bin/env python2
"""Headless driver for `transport.paper pick-demo` (PickAndPlaceDemo).

* answers the interactive raw_input() prompts automatically (mode RUN only
  stops to release the object, PRACTICE stops at every stage);
* wraps toppra.retime_active_joints_kinematics so that, for every transport
  motion retimed with the suction-cup contact-stability constraint, the same
  path is also retimed with kinematic (velocity/acceleration) limits only. The
  paper's point is that the contact-constrained retiming is the fastest motion
  that keeps the object stably held; the kinematic-only one is faster but
  violates the contact constraint.
"""
import sys
import time
import argparse
import __builtin__

import numpy as np
import toppra
import transport.console.pick_and_place as pp

parser = argparse.ArgumentParser()
parser.add_argument("--scene", default="scenarios/exp2.scenario.yaml")
parser.add_argument("--slowdown", type=float, default=1.0)
parser.add_argument("--fast_scale", type=float, default=3.0,
                    help="extra study: also retime each transport path with the robot's "
                         "velocity/acceleration limits multiplied by this factor")
args = parser.parse_args()

__builtin__.raw_input = lambda prompt="": (sys.stdout.write("[auto] " + prompt + " -> <Enter>\n"), "")[1]

_orig_retime = toppra.retime_active_joints_kinematics
records = []
fast_records = []


def retime_wrapper(traj, robot, *a, **kw):
    t0 = time.time()
    out = _orig_retime(traj, robot, *a, **kw)
    dt_contact = time.time() - t0
    if kw.get("additional_constraints"):
        kw_kin = dict(kw)
        kw_kin["additional_constraints"] = []
        out_kin = _orig_retime(traj, robot, *a, **kw_kin)
        d_c = out.GetDuration() if out is not None else float("nan")
        d_k = out_kin.GetDuration() if out_kin is not None else float("nan")
        records.append((d_c, d_k, dt_contact))
        print("[demo] transport retime: contact-constrained %.3f s, kinematic-only %.3f s "
              "(ratio %.2f), TOPP-RA w/ contact took %.3f s"
              % (d_c, d_k, d_c / d_k if d_k else float("nan"), dt_contact))
        # Same path with faster joints: does the suction-cup constraint bind?
        vlim, alim = robot.GetDOFVelocityLimits(), robot.GetDOFAccelerationLimits()
        try:
            robot.SetDOFVelocityLimits(vlim * args.fast_scale)
            robot.SetDOFAccelerationLimits(alim * args.fast_scale)
            f_c = _orig_retime(traj, robot, *a, **kw)
            f_k = _orig_retime(traj, robot, *a, **kw_kin)
        finally:
            robot.SetDOFVelocityLimits(vlim)
            robot.SetDOFAccelerationLimits(alim)
        f_c = f_c.GetDuration() if f_c is not None else float("nan")
        f_k = f_k.GetDuration() if f_k is not None else float("nan")
        fast_records.append((f_c, f_k))
        print("[demo]   with %.1fx joint vel/acc limits: contact-constrained %.3f s, "
              "kinematic-only %.3f s (ratio %.2f)" % (args.fast_scale, f_c, f_k, f_c / f_k))
    return out


toppra.retime_active_joints_kinematics = retime_wrapper
pp.toppra.retime_active_joints_kinematics = retime_wrapper

t0 = time.time()
demo = pp.PickAndPlaceDemo(load_path=args.scene, slowdown=args.slowdown, mode="RUN")

# In RUN mode check_continue() is only called right before an object is
# released at its goal. The scenario's goal poses of consecutive objects
# overlap (objects were taken off the destination zone between picks in the
# real experiment), so the simulated "operator" moves each placed object out
# of the workspace before the next object is processed.
_placed = []
_orig_check = demo.check_continue
_orig_verify = demo.verify_transform


def check_continue():
    grabbed = [b.GetName() for b in demo.get_robot().GetGrabbed()]
    _placed.extend(grabbed)
    return _orig_check()


def verify_transform(manip, T):
    while _placed:
        name = _placed.pop()
        body = demo.get_env().GetKinBody(name)
        T_away = body.GetTransform()
        T_away[:3, 3] = [5.0 + len(_placed), 5.0, 0.0]
        body.SetTransform(T_away)
        print("[demo] (operator) cleared placed object %s from the destination zone" % name)
    return _orig_verify(manip, T)


demo.check_continue = check_continue
demo.verify_transform = verify_transform
ok = demo.run()
print("[demo] scene %s: %d objects, run() returned %s in %.1f s"
      % (args.scene, len(demo._scenario["objects"]), ok, time.time() - t0))
n_ok = sum(1 for r in records if np.isfinite(r[0]))
print("[demo] %d/%d transport motions retimed with the contact constraint"
      % (n_ok, len(demo._scenario["objects"])))
if fast_records:
    fr = np.array(fast_records)
    print("[demo] fast-limit study: %d/%d paths slower with the contact constraint "
          "(mean ratio %.2f)" % (int(np.sum(fr[:, 0] > fr[:, 1] * 1.01)), len(fr),
                                 np.nanmean(fr[:, 0] / fr[:, 1])))
passed = ok and n_ok == len(demo._scenario["objects"])
print("[demo] PICK RESULT: %s" % ("PASS" if passed else "FAIL"))
sys.stdout.flush()
# OpenRAVE 0.9 may crash (SIGFPE) in its static destructors at interpreter exit:
# destroy the environment explicitly and leave with os._exit.
import os
demo.get_env().Destroy()
pp.orpy.RaveDestroy()
os._exit(0 if passed else 1)
