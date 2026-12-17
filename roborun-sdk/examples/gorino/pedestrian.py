"""Optional moving visual fixture. Only the renderer has access to the trajectory."""
import mujoco
import numpy as np


def pedestrian(scene, t):
    # A slow walker moving down the lane. Reverse direction at the far end.
    phase = t % 50
    x = 1.18 + .042*min(phase, 50-phase)
    y = .24*np.sin(.34*t)
    heading = np.arctan2(.0816*np.cos(.34*t), .042 if phase < 25 else -.042)
    c, s = np.cos(heading), np.sin(heading)
    rotation = np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def capsule(a, b, radius, color):
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.ones(3), np.zeros(3),
                           np.eye(3).ravel(), np.array([*color,1],np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, radius,
                             rotation @ a + [x,y,0], rotation @ b + [x,y,0])
        scene.ngeom += 1
    coat, trousers, skin = (.94,.43,.08), (.2,.43,.67), (.68,.43,.29)
    capsule([0,0,.97],[0,0,1.29],.185,coat)
    capsule([0,0,1.55],[0,0,1.61],.103,skin)
    for sign in (-1,1):
        v = .105*sign
        step = sign*.06*np.sin(3*t)
        lift = max(0.,sign*.035*np.cos(3*t))
        hip, knee, ankle = [0,v,.90], [step/2+lift,v,.49], [step,v,.10+lift]
        capsule(hip,knee,.088,trousers)
        capsule(knee,ankle,.065,trousers)
        capsule([step-.035,v,.05+lift],[step+.10,v,.05+lift],.049,(.1,.11,.14))
        capsule([0,2*v,1.32],[-step,2*v,.87],.063,coat)
        capsule([-step,2*v,.86],[-step,2*v,.80],.043,skin)
