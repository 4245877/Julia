"""Paired Cycles renders and offline comparison. No runtime pose synthesis."""
import csv
import json
import re
import math
from pathlib import Path
import sys

# Identifier, label, pose, azimuth, orthographic size and optional centre.
VIEWS = [
    ('bind','Привязка','bind',0,1.78),
    ('relaxed','Relaxed Idle','relaxed',0,1.78),
    ('back','Relaxed · со спины','relaxed',180,1.78),
    ('side','Relaxed · профиль','relaxed',90,1.78),
    ('idle','Idle · такт 400','idle',0,1.78),
    ('tick472','К Ready · такт 472','tick472',0,1.78),
    ('ready','Ready · такт 800','ready',0,1.78),
    ('tick872','Из Ready · такт 872','tick872',0,1.78),
    ('resumed','Idle · такт 1200','resumed',0,1.78),
    ('torso','Поворот и наклон','torso',28,1.78),
    ('look','Волосы и плечи','look',-28,.88,0,-.015,1.265),
    ('armpit','Подмышка и прядь','relaxed',98,.75,.055,.02,1.11),
    ('rCuff','Правая манжета','relaxed',-57,.72,-.17,.01,.95),
    ('lCuff','Левая манжета','relaxed',43,.72,.17,.01,.95),
    ('forward50','Вперёд · 50°','forward50',53,1.85),
    ('forward','Вперёд · 100°','forward',53,2.01,0,-.07,.91),
    ('lateral','В стороны · 78°','lateral',0,1.87,0,0,.87),
    ('upper','Поворот плеч','upper',0,1.3,0,0,1.01),
    ('extend','Разгибание локтей','extend',-25,1.31,0,0,1.05),
    ('elbows50','Локти · 42,5°','elbows50',-46,1.24,0,0,1.07),
    ('elbows','Локти · 85°','elbows',-59,1.21,0,0,1.12),
    ('rElbow','Правый локоть · 85°','elbows',-32,.89,-.17,-.06,1.124),
    ('roll','Предплечья · +60° / −60°','roll',0,1.32,0,0,1.04),
    ('reverse','Предплечья · −60° / +60°','reverse',0,1.26,0,0,1.04),
    ('wrist','Движение запястий','wrist',-19,1.12,0,0,.98),
    ('reach','Две цели IK','reach',26,1.78),
    ('rReach','Рукава при IK','reach',-18,1.1,0,-.04,1.128),
    ('belt','Пояс и боковые складки','relaxed',24,.93,0,-.04,.88),
    ('shiftL','Перенос таза влево','shiftL',0,1.78),
    ('shiftR','Перенос таза вправо','shiftR',0,1.78),
    ('legL50','Левое колено · 27,5°','legL50',80,1.2,0,-.05,.55),
    ('legL','Левое колено · 55°','legL',80,1.2,0,-.05,.55),
    ('legR50','Правое колено · 27,5°','legR50',-80,1.2,0,-.05,.55),
    ('legR','Правое колено · 55°','legR',-80,1.2,0,-.05,.55),
    ('fold','Центральная складка','legL',11,1.2,0,-.05,.55),
    ('step','Проба шага · L','step',82,1.2,0,-.05,.55),
    ('stepR','Проба шага · R','stepR',-82,1.2,0,-.05,.55),
    ('author','Авторская · с коррекцией',3,70,2.11,0,0,.963),
    ('raw','Авторская · без коррекции',3,70,2.11,0,0,.963),
    ('fingers','Сгиб пальцев',4,0,.96,0,0,.94),
    ('heel','Подъём пяток',5,76,.58,0,-.035,.2),
]


def render(folder, poses, height, subset):
    import bpy
    from mathutils import Vector
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'detailed_2a'))
    import views
    from scene import BODY, RIG
    folder.mkdir(parents=True,exist_ok=True)
    s = bpy.context.scene
    views.arm = arm = bpy.data.objects[RIG]
    prefs = bpy.context.preferences.addons['cycles'].preferences
    prefs.refresh_devices()
    if any(d.type=='OPTIX' for d in prefs.devices):
        prefs.compute_device_type = 'OPTIX'
        for d in prefs.devices:
            d.use = d.type=='OPTIX'
        s.cycles.device = 'GPU'
    cam = views.studio(height,1.)
    s.render.resolution_x = height
    s.cycles.samples = 6
    for name,label,pose,angle,size,*point in sorted(VIEWS, key=lambda v:isinstance(v[2],str)):
        if subset and name not in subset:
            continue
        if isinstance(pose,int):
            s.frame_set(pose)
            for obj in s.objects:
                if obj.name in (BODY,'Hair.Back','Hair.Side.L','Hair.Side.R') and obj.data.shape_keys:
                    obj.data.shape_keys.key_blocks[1].mute = name=='raw'
        else:
            s.frame_set(1)
            arm.animation_data_clear()
            views.julia_pose(poses/(pose+'.txt'))
        center = Vector(point or (0,0,.823))
        az = math.radians(angle)
        cam.location = center + Vector((math.sin(az),-math.cos(az),0))*4
        cam.rotation_euler = (center-cam.location).to_track_quat('-Z','Y').to_euler()
        cam.data.ortho_scale = size
        s.render.filepath = str(folder/(name+'.png'))
        bpy.ops.render.render(write_still=True)


def gallery(folder, work):
    def read(label):
        with (work/(label+'.csv')).open() as stream:
            rows = {row['pose']:row for row in csv.DictReader(stream)}
        log = (work/(label.lower()+'.log')).read_bytes()
        text = log.decode('utf-16' if log.startswith(b'\xff\xfe') else 'utf-8-sig')
        for name,bad in re.findall(r'(\w+) area50=(\d+)',text):
            rows[name]['a50'] = bad
        for row in rows.values():
            row['hair'] = sum(int(row['Hair.'+key]) for key in ('Back','Side.L','Side.R'))
        return rows
    a,b = read('A'),read('B')
    assert len(a)==len(b)==77 and a.keys()==b.keys()
    pairs = {}
    for key,_,pose,*_ in VIEWS:
        for d in ('A','B'):
            if not (folder/'Views'/d/(key+'.png')).exists():
                raise FileNotFoundError((d,key))
        test = key if isinstance(pose,int) else pose
        if test not in a:
            assert test in ('fingers','heel')
            continue
        pairs[test] = {k:[int(m[test][k]) for m in (a,b)] for k in
                       ('a50','p23','p43','p03','p02','selfL','selfR','p33','hair') if k in a[test]}
    html = Path(__file__).with_name('gallery.html').read_text(encoding='utf8')
    html = html.replace('__VIEWS__',json.dumps(VIEWS,ensure_ascii=False))
    html = html.replace('__METRICS__',json.dumps(pairs))
    (folder/'Compare.html').write_text(html,encoding='utf8')


if __name__=='__main__':
    if '--' in sys.argv:
        folder,poses,height,*subset = sys.argv[sys.argv.index('--')+1:]
        render(Path(folder).resolve(), Path(poses).resolve(), int(height),subset)
    else:
        gallery(Path(sys.argv[1]),Path(sys.argv[2]))
