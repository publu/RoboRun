"""Optional moving visual fixture. Only the renderer has access to the trajectory."""
import mujoco
import numpy as np


def pedestrian(scene, t, *, outbound=False):
    # Keep the solo fixture nearby. The crossing course continues down the lane.
    phase = t % 50
    x = 1.18 + .042*(t if outbound else min(phase, 50-phase))
    y = .24*np.sin(.34*t)
    heading = np.arctan2(.0816*np.cos(.34*t), .042 if outbound or phase < 25 else -.042)
    c, s = np.cos(heading), np.sin(heading)
    rotation = np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def capsule(a, b, radius, color):
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.ones(3), np.zeros(3),
                           np.eye(3).ravel(), np.array([*color,1],np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, radius,
                             rotation @ a + [x,y,0], rotation @ b + [x,y,0])
        # MuJoCo renders depth via the segmentation pass. Explicitly include
        # every fixture capsule in both passes, including reused scene slots.
        g.segid = scene.ngeom
        g.category = mujoco.mjtCatBit.mjCAT_DECOR
        g.objtype = mujoco.mjtObj.mjOBJ_UNKNOWN
        g.objid = -1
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


def passerby(scene, t, lateral, offset=-.38, color=(.15,.88,.30), *, outbound=False):
    """A second independently colored figure, added only to the rendered view."""
    start = scene.ngeom
    pedestrian(scene, t, outbound=outbound)
    for i in range(start, scene.ngeom):
        geom = scene.geoms[i]
        geom.pos[:2] += [offset, lateral]
        if color is not None:
            geom.rgba[:3] = color


def crossing(scene, t):
    """Two visible walkers, one passing across the line of sight every 12 s."""
    pedestrian(scene, t, outbound=True)
    passerby(scene, t, -.63*np.tanh(2*np.cos(t*np.pi/12)), outbound=True)
