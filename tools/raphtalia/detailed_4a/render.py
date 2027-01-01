"""Cycles inspection. Actual hand at Julia FK with a free-space shoulder pose,
or an unchanged 3V view of the entire hand against the hakama."""
from pathlib import Path
import sys
import bpy
import numpy as np
from mathutils import Matrix,Vector
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'detailed_3v'))
from contacts import setup,views
from anatomy import SIDES

def deltas(path):
    return {r.split()[0]:np.array(r.split()[1:],float).reshape(4,4) for r in path.read_text().splitlines()}


def free(path,lateral,tmp):
    finger=deltas(path)
    with tmp.open('w') as out:
        for name,mat in lateral.items():
            if name.startswith('c_') and not name.startswith('c_tail'):
                mat=lateral[SIDES[int('.r_' in name)][3]]@finger[name]
            print(name,*mat.ravel(),file=out)
    views.julia_pose(tmp)


def render(work,folder,out,tag,mode):
    obj,arm=setup()
    lateral=deltas(work/'samples/lateral.txt')
    scene=bpy.context.scene
    cam=views.studio(640,1.)
    scene.render.resolution_x=scene.render.resolution_y=640
    scene.cycles.samples=5
    prefs=bpy.context.preferences.addons['cycles'].preferences
    try:
        prefs.compute_device_type='OPTIX'
        prefs.refresh_devices()
        if any(d.type=='OPTIX' for d in prefs.devices):
            for d in prefs.devices:
                d.use=d.type=='OPTIX'
            scene.cycles.device='GPU'
            scene.cycles.samples=12
    except TypeError:
        pass
    scene.render.film_transparent=False
    scene.render.image_settings.color_mode='RGB'
    def save(label):
        scene.render.filepath=str(out/(tag+'_'+label+'.png'))
        bpy.ops.render.render(write_still=True)
    if mode in ('cloth','left'):
        for name,az in [('static',-40),('wristR739',-30),('wristR360',-76),('relaxR314',-40)]:
            for shape in ['off','rest','open','partial','oppose']:
                key=name+'_'+shape
                views.julia_pose(folder/(key+'.txt'))
                left=mode=='left'
                a=np.deg2rad(48 if left else az)
                focus=Vector(((.26 if name.startswith('wrist') else .18) if left else -.18,-.02,.825))
                v=Vector((np.sin(a),-np.cos(a),0))
                cam.data.ortho_scale=.31
                cam.location=focus+v*2
                cam.rotation_euler=(-v).to_track_quat('-Z','Y').to_euler()
                save(key)
        return
    poses=['bind','rest','open','partial','oppose']
    if tag=='B':
        poses+=['oldRest','oldOpen','oldOpp']
    if mode=='base':
        poses=['bind','oldRest','oldOpen','oldOpp']
    if mode=='calibrated':
        poses=['rest','open','partial','oppose']
    if mode=='defect':
        poses=['jointL19','jointL17','freeL19']
    for name in poses:
        free(folder/(name+'.txt'),lateral,work/('free_'+tag+'.txt'))
        for s in (0,1):
            if s and mode=='calibrated':
                continue
            if s and mode=='defect':
                continue
            hand=arm.pose.bones[SIDES[s][3]]
            y=(hand.tail-hand.head).normalized()
            rot=hand.matrix@hand.bone.matrix_local.inverted()
            y0=(hand.bone.tail_local-hand.bone.head_local).normalized()
            radial=rot.to_3x3()@y0.cross(Vector((1,0,0))).normalized()
            palmar=(1-2*s)*y.cross(radial)
            focus=hand.head+y*.074+palmar*.018-radial*.004
            for label,v in [('palm',palmar),('back',-palmar),('side',radial),('edge',-radial)]:
                cam.data.ortho_scale=.185
                cam.location=focus+v*.27
                cam.rotation_euler=Matrix([y.cross(v),y,v]).transposed().to_euler()
                save(name+'_'+'LR'[s]+'_'+label)


if __name__=='__main__':
    w,d,out,tag,mode=sys.argv[sys.argv.index('--')+1:]
    Path(out).mkdir(exist_ok=True,parents=True)
    render(Path(w),Path(d),Path(out).resolve(),tag,mode)
