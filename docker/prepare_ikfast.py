#!/usr/bin/env python2
"""Build-time helper: generate (and cache in ~/.openrave) the IKFast
Transform6D solvers of the Denso suction-cup manipulators used by the
pick-and-place scenarios, so that the demo does not compile them at run time."""
import os
import time
import openravepy as orpy

MODEL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, "models")

env = orpy.Environment()
env.SetDebugLevel(orpy.DebugLevel.Warn)
for world in ["pick-exp1.env.xml", "caged_denso_ft_sensor_suction.env.xml"]:
    env.Reset()
    assert env.Load(os.path.join(MODEL_DIR, world)), world
    robot = env.GetRobot("denso") or env.GetRobots()[0]
    for manip_name in ["denso_suction_cup2", "denso_suction_cup"]:
        robot.SetActiveManipulator(manip_name)
        ikmodel = orpy.databases.inversekinematics.InverseKinematicsModel(
            robot, iktype=orpy.IkParameterization.Type.Transform6D)
        t0 = time.time()
        if not ikmodel.load():
            ikmodel.autogenerate()
        print("[prepare] IKFast %s/%s ready (%.1f s)" % (world, manip_name, time.time() - t0))
env.Destroy()
orpy.RaveDestroy()
