"""Render live MuJoCo course frames with target and measured ground tracks."""
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .locomotion import pose
from .physics import PhysicsRobot


def font(size, bold=False):
    for family in (('Arial Bold.ttf', 'DejaVuSans-Bold.ttf') if bold else ('Arial.ttf', 'DejaVuSans.ttf')):
        try:
            return ImageFont.truetype(family, size)
        except OSError:
            pass
    return ImageFont.load_default()


def record(assets, cases, out):
    from .courses import run
    robot = PhysicsRobot(assets, head=True)
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = .83, 122, -21
    options = mujoco.MjvOption()
    options.geomgroup[:] = [1, 1, 1, 0, 0, 0]
    accent, white, muted = '#57e0c6', '#fafafc', '#aabacc'
    labels = dict(lane='Straight line', reverse='Reverse', left='Step left', right='Step right',
                  pivot='Pivot & unwind', slalom='S-turn', shuttle='Out & back', brake='Stop & restart',
                  traction='Lower friction', nudge='Lateral nudge')
    small, body, title = font(15), font(18, True), font(30, True)
    movie = subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24',
                              '-s','960x480','-r','25','-i','-','-c:v','libx264','-crf','17','-pix_fmt','yuv420p',
                              '-movflags','+faststart',str(out/'courses.mp4')], stdin=subprocess.PIPE)
    track = []

    def frame(r, case, drive, state, k, ticks):
        if k == 0:
            track.clear()
        current = pose(r)
        track.append(current[:2])
        if k % 2:
            return
        camera.lookat[:] = [*(drive.start[:2]+drive.reference(ticks*.02)[:2])*.5, .17]
        render.update_scene(r.data, camera=camera, scene_option=options)
        scene = render.scene
        # Render-only 10 cm ground grid. No collision geometry is added.
        for axis in range(2):
            for i in range(-10, 11):
                geom = scene.geoms[scene.ngeom]
                xyz, size = np.array([0., 0., .0002]), np.array([1., 1., .0001])
                xyz[axis], size[axis] = i*.1, .00065
                mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_BOX, size, xyz, np.eye(3).ravel(),
                                   np.array([.31,.36,.42,1],np.float32))
                scene.ngeom += 1
        image = Image.new('RGB',(960,480),'#101a26')
        image.paste(Image.fromarray(render.render()))
        d = ImageDraw.Draw(image)
        def label(x,y,text,f=small,color=white):
            d.text((x,y),text,font=f,fill=color)
        label(664,22,'GORINO   /   M3.2     •     MUJOCO',small,accent)
        label(664,54,labels[case['name']],title)
        phase = 'Braking' if k >= ticks else 'Walking'
        if r.data.xfrc_applied[r.root,1]:
            phase = 'Nudge'
        label(664,103,phase,body)
        label(860,104,f'{(k+1)*.02:.2f} s',body,accent)
        d.rectangle((664,141,935,304),fill='#19283a')
        end = drive.reference(ticks*.02)
        center = (end[:2]+drive.start[:2])/2
        def point(xy):
            return tuple([800,222]+(xy-center)*[850,-850])
        for offset in range(-1,2):
            d.line((800+offset*85,141,800+offset*85,304),fill='#304055')
            d.line((664,222+offset*80,935,222+offset*80),fill='#304055')
        d.line([point(drive.reference(t)[:2]) for t in np.linspace(0,ticks*.02,40)],fill='#ffbb64',width=4)
        if len(track)>1:
            d.line([point(p) for p in track],fill=accent,width=3)
        for p,color in [(end,'#ffbb64'),(current,accent)]:
            x,y = point(p[:2])
            d.ellipse((x-4,y-4,x+4,y+4),fill=color)
            d.line((x,y,x+21*np.cos(p[2]),y-21*np.sin(p[2])),fill=color,width=3)
        label(664,315,'Requested',small,'#ffbb64')
        label(784,315,'Measured',small,accent)
        for i,(name,value) in enumerate([('Trunk tilt',f"{np.degrees(state['tilt_rad']):.1f}°"),
                                         ('Base speed',f"{state['base_speed_m_s']:.3f} m/s"),
                                         ('Friction',f"{case['friction']:.2f}")]):
            label(664,355+34*i,name,small,muted)
            label(832,354+34*i,value,body)
        d.rectangle((0,475,639,479),fill='#344355')
        d.rectangle((0,475,639*min(1,(k+1)/ticks),479),fill=accent)
        movie.stdin.write(image.tobytes())

    try:
        with mujoco.Renderer(robot.model, height=480, width=640) as render:
            for case in cases:
                run(robot, case, frame=frame)
    finally:
        robot.close()
        movie.stdin.close()
        if movie.wait():
            raise RuntimeError('Could not encode locomotion video')
