"""
go2_inspect_model.py - List everything inside the Go2 simulation model.

What it does
  Loads the model (by default exactly as go2_twin.py builds it: the original
  Menagerie files plus the twin's camera, IMU sensors, ball and LED) and writes
  tables of its joints, actuators, bodies (mass, centre of mass, inertia),
  sensors, cameras and collision geometries, plus a JSON summary.

Inputs   : MODEL_XML (Menagerie scene), USE_TWIN_ADDITIONS.
Outputs  : OUT_DIR/joints.csv, actuators.csv, bodies.csv, sensors.csv,
           cameras.csv, collision_geoms.csv, model_summary.json; a short
           summary printed to the terminal.
Limits   : reports what the MODEL says. These values come from Unitree's URDF via
           Menagerie and are not measured on your dog (no calibration yet).
Run      : python go2_inspect_model.py

Author: Emma L. D. Lieker, 2026-12-02, Version 1.0.0
"""
# =============================================================================
# MASTER VALUES
# =============================================================================
MODEL_XML          = "mujoco_menagerie/unitree_go2/scene.xml"   # relative = next to this script
USE_TWIN_ADDITIONS = True               # True = model as go2_twin.py runs it; False = Menagerie only
OUT_DIR            = "data/results/model_inspection"            # relative = next to this script
# =============================================================================

import os
import csv
import json

import numpy as np
import mujoco

_HERE = os.path.dirname(os.path.abspath(__file__))
_MODEL = MODEL_XML if os.path.isabs(MODEL_XML) else os.path.join(_HERE, MODEL_XML)
_OUT = OUT_DIR if os.path.isabs(OUT_DIR) else os.path.join(_HERE, OUT_DIR)
_JOINT_TYPES = {0: "free", 1: "ball", 2: "slide", 3: "hinge"}


def name(m, objtype, i):
    return mujoco.mj_id2name(m, objtype, i) or f"<unnamed {i}>"


def write(fname, header, rows):
    with open(os.path.join(_OUT, fname), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def main():
    if USE_TWIN_ADDITIONS:
        import go2_twin
        m = go2_twin.build_model()
    else:
        m = mujoco.MjModel.from_xml_path(_MODEL)
    os.makedirs(_OUT, exist_ok=True)
    J, B, G = mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_GEOM

    joints = []
    for i in range(m.njnt):
        joints.append([name(m, J, i), _JOINT_TYPES.get(int(m.jnt_type[i]), m.jnt_type[i]),
                       name(m, B, m.jnt_bodyid[i]), *np.round(m.jnt_axis[i], 4),
                       bool(m.jnt_limited[i]), *np.round(m.jnt_range[i], 4),
                       round(float(m.dof_damping[m.jnt_dofadr[i]]), 4),
                       round(float(m.dof_frictionloss[m.jnt_dofadr[i]]), 4),
                       round(float(m.dof_armature[m.jnt_dofadr[i]]), 4)])
    write("joints.csv", ["joint", "type", "body", "axis_x", "axis_y", "axis_z", "limited",
                         "range_lo_rad", "range_hi_rad", "damping", "frictionloss", "armature"], joints)

    acts = []
    for i in range(m.nu):
        acts.append([name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i), name(m, J, m.actuator_trnid[i, 0]),
                     float(m.actuator_gear[i, 0]), *np.round(m.actuator_ctrlrange[i], 3),
                     bool(m.actuator_forcelimited[i]), *np.round(m.actuator_forcerange[i], 3)])
    write("actuators.csv", ["actuator", "joint", "gear", "ctrl_lo", "ctrl_hi", "force_limited",
                            "force_lo", "force_hi"], acts)

    bodies = []
    for i in range(m.nbody):
        bodies.append([name(m, B, i), name(m, B, m.body_parentid[i]), round(float(m.body_mass[i]), 4),
                       *np.round(m.body_ipos[i], 4), *np.round(m.body_inertia[i], 6)])
    write("bodies.csv", ["body", "parent", "mass_kg", "com_x", "com_y", "com_z",
                         "inertia_xx", "inertia_yy", "inertia_zz"], bodies)

    sensors = []
    for i in range(m.nsensor):
        sensors.append([name(m, mujoco.mjtObj.mjOBJ_SENSOR, i), mujoco.mjtSensor(m.sensor_type[i]).name,
                        int(m.sensor_dim[i]), float(m.sensor_noise[i])])
    write("sensors.csv", ["sensor", "type", "dim", "noise"], sensors)

    cams = [[name(m, mujoco.mjtObj.mjOBJ_CAMERA, i), name(m, B, m.cam_bodyid[i]),
             *np.round(m.cam_pos[i], 4), round(float(m.cam_fovy[i]), 2)] for i in range(m.ncam)]
    write("cameras.csv", ["camera", "body", "pos_x", "pos_y", "pos_z", "fovy_deg"], cams)

    geoms = []
    for i in range(m.ngeom):
        if m.geom_contype[i] or m.geom_conaffinity[i]:
            geoms.append([name(m, G, i), mujoco.mjtGeom(m.geom_type[i]).name, name(m, B, m.geom_bodyid[i]),
                          *np.round(m.geom_size[i], 4), *np.round(m.geom_friction[i], 4)])
    write("collision_geoms.csv", ["geom", "type", "body", "size_1", "size_2", "size_3",
                                  "friction_slide", "friction_torsion", "friction_roll"], geoms)

    robot = [i for i in range(m.nbody) if name(m, B, i) not in ("world", "ball")]
    summary = {
        "model": _MODEL, "twin_additions": USE_TWIN_ADDITIONS, "mujoco": mujoco.__version__,
        "timestep_s": float(m.opt.timestep), "nq": int(m.nq), "nv": int(m.nv), "nu": int(m.nu),
        "n_joints": int(m.njnt), "n_bodies": int(m.nbody), "n_sensors": int(m.nsensor),
        "robot_mass_kg": round(float(sum(m.body_mass[i] for i in robot)), 3),
        "gravity": [float(x) for x in m.opt.gravity],
        "integrator": mujoco.mjtIntegrator(m.opt.integrator).name,
        "cone": mujoco.mjtCone(m.opt.cone).name, "impratio": float(m.opt.impratio),
        "keyframes": [name(m, mujoco.mjtObj.mjOBJ_KEY, i) for i in range(m.nkey)],
    }
    with open(os.path.join(_OUT, "model_summary.json"), "w") as fh:
        json.dump(summary, fh, indent=2)

    print(json.dumps(summary, indent=2))
    print(f"\n{len(acts)} actuators:")
    for a in acts:
        print(f"  {a[0]:<10} -> {a[1]:<16} torque {a[3]:+7.2f} .. {a[4]:+7.2f} Nm")
    print(f"\nTables written to {_OUT}")


if __name__ == "__main__":
    main()
