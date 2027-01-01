"""Build two comparison plates and one offline viewer from the measured Blender projections."""
import base64
import json
import shutil
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

SCENE = {
    'source':'v9 · исходная сцена', 'author':'2А · авторская поза', 'authorFront':'Авторская поза спереди',
    'bind':'2А · поза привязки', 'front':'Свободная стойка', 'side':'Сбоку', 'back':'Сзади',
    'quarter':'Три четверти', 'fingerBase':'Кисти до сгибания', 'fingers':'Сгибание пальцев', 'heel':'Подъём пяток',
}
JULIA = {
    'relaxed':'Стойка по командам', 'look':'Поворот и наклон головы', 'torso':'Поворот и наклон корпуса',
    'forward':'Подъём рук вперёд', 'lateral':'Подъём рук в стороны', 'upper':'Вращение плеч',
    'elbows':'Сгибание локтей', 'extend':'Разгибание локтей', 'roll':'Предплечья +60° / −60°',
    'reverse':'Предплечья −60° / +60°', 'wrist':'Движение запястий',
    'legL':'Сгибание левой ноги', 'legR':'Сгибание правой ноги', 'step':'Проба шага',
    'shiftL':'Смещение влево', 'shiftR':'Смещение вправо', 'idle':'Idle · такт 400',
    'ready':'Ready · такт 800','resumed':'Idle · такт 1200','reach':'IK обоих запястий',
}
INK, TEAL, PAPER = '#162e38', '#116861', '#f5f6f4'


def overlay(folder, name, size):
    # Supersample the measured segments. The auxiliary bones intentionally overlap
    # the main chains, so only show the latter and the digit branches.
    layer = Image.new('RGBA',tuple(x*2 for x in size))
    draw = ImageDraw.Draw(layer)
    points = json.loads((folder/(name+'.json')).read_text())
    unit = size[1]/1350*2
    joints = []
    for bone,(a,b) in points.items():
        if 'twist' in bone or bone in ('root','Skeleton_4_rootJoint','lock.R','tail','c_tail_00.x_0178'):
            continue
        finger = bone.startswith('c_')
        color = '#ffd080' if finger else '#72ffe9'
        v = tuple(round(2*x) for x in a+b)
        for stroke,width in ((INK,5 if finger else 11),(color,2.3 if finger else 6)):
            draw.line(v,fill=stroke,width=round(width*unit))
        joints.append((v[:2],3 if finger else 8,color))
    for (x,y),radius,color in reversed(joints):
        r = radius*unit
        draw.ellipse((x-r,y-r,x+r,y+r),fill=color,outline=INK,width=round(unit*(1 if radius==3 else 2.6)))
    return layer.resize(size,Image.Resampling.LANCZOS)


def plate(folder, dest, bones):
    if bones:
        entries = [('source','v9 · исходные 21 кость'),('author','2А · авторская поза'),
                   ('bind','2А · поза привязки'),('front','2А · свободная стойка')]
        title = 'Скелет и три исходные позы'
        note = 'Бирюзовым показаны основные цепи, золотым — пальцы. Вспомогательные кости скрыты.'
    else:
        entries = [('front','Спереди'), ('side','Сбоку'), ('back','Сзади'), ('quarter','Три четверти')]
        title = 'Свободная стойка'
        note = 'Кадр 2   /   Relaxed Idle     •     Ортографическая проекция     •     Предварительные веса тела и одежды'
    canvas = Image.new('RGB',(3680,1720),PAPER)
    d = ImageDraw.Draw(canvas)
    def label(pos,text,n,bold=False,color=INK,anchor='lt'):
        font = ImageFont.truetype('segoeuib.ttf' if bold else 'segoeui.ttf',n)
        d.text(pos,text,color,font=font,anchor=anchor)
    label((80,46),'JULIA    /    DETAILED    2А',36,True,TEAL)
    label((80,102),title,68,True)
    label((3600,147),'61 кость     /     20 суставов     /     46 координат',41,False,TEAL,'rm')
    d.line((80,202,3600,202),'#b9c8c7',3)
    for i,(key,caption) in enumerate(entries):
        image = Image.open(folder/(key+'.png')).convert('RGBA')
        if bones:
            image = Image.alpha_composite(image,overlay(folder,key,image.size))
        left = 40+900*i
        canvas.paste(image,(left,218),image)
        label((left+450,1590),caption,44,True,anchor='mm')
        if i:
            d.line((left,265,left,1519),'#d3dddb',2)
    label((1840,1666),note,34,False,TEAL,'mm')
    canvas.save(dest/('Skeletons.png' if bones else 'Views.png'))


HTML = """<!doctype html><html lang="ru"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Julia · Detailed 2А</title>
<style>
*{box-sizing:border-box} body{margin:0 auto;padding:20px 3%;max-width:1500px;background:#f5f6f4;color:#162e38;font:16px/1.4 'Segoe UI',sans-serif}
header,nav{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
strong,small{color:#116861;font-weight:650;letter-spacing:.07em}
h1{font-size:clamp(22px,3.2vw,34px);margin:0} nav{margin:12px 0;justify-content:start}
button,select,label{background:white;color:inherit;font:inherit;border:1px solid #becbc8;border-radius:6px;padding:6px 12px;cursor:pointer}
button:hover,label:has(:checked){background:#116861;color:white}
input{accent-color:#116861} main{display:grid;grid-template-columns:1fr 1fr;gap:1vw}
article{min-width:0;text-align:center;background:#e7eceb;border-radius:10px;overflow:hidden}
select{width:100%;font-weight:600;border-radius:8px 8px 0 0}
figure{position:relative;margin:0 auto;width:min(100%,46vh);aspect-ratio:2/3}
img{position:absolute;inset:0;width:100%;height:100%}
main:has(+p) small{display:block;padding:5px 0 10px}
body:has(#big:checked) figure{width:100%}body:not(:has(#rig:checked)) img+img{display:none}
p{font-size:14px;color:#415a60;margin:10px 0}
@media(max-width:640px){body{padding:10px}button,select,label{font-size:14px;padding:6px}small{font-size:11px}nav{gap:5px}}
</style>
<header><div><strong>JULIA &nbsp; / &nbsp; DETAILED &nbsp; 2А</strong><h1>Сравнение поз</h1></div>
<div><label><input id="rig" type="checkbox" checked> Скелет</label> <label><input id="big" type="checkbox"> Крупнее</label></div></header>
<nav></nav><main></main>
<p>Основные цепи показаны бирюзовым, пальцы — золотым. Выберите любые два вида в списках над изображениями.</p>
<p>Все виды отрисованы в Blender. Для проб Julia использованы фактические матрицы из BodyInstance.
Веса одежды предварительные. Шаг и смещение таза проверялись кинематически.</p>
<script>
const data=__DATA__;
const panes=['Слева','Справа'].map(label=>{
  const a=document.createElement('article');
  a.innerHTML='<select></select><figure><img><img alt=""></figure><small></small>';
  const select=a.querySelector('select'), [image,bones]=a.querySelectorAll('img');
  select.setAttribute('aria-label',label);
  for(const [name,entry] of Object.entries(data))select.add(new Option(entry.title,name));
  function show(name){
    const e=data[name];select.value=name;image.alt=e.title;
    image.src='data:image/png;base64,'+e.frame;
    bones.src='data:image/png;base64,'+e.bones;
    a.querySelector('small').textContent=e.origin;
  }
  select.onchange=()=>show(select.value);
  document.querySelector('main').append(a);
  return show;
});
for(const [title,l,r] of [
  ['Скелеты','source','author'],['Стойка','authorFront','front'],['Привязка','bind','front'],
  ['Ракурсы','side','quarter'],['Подъём рук','forward','lateral'],['Скручивание','roll','reverse'],
  ['Пальцы','fingerBase','fingers'],['Ноги','legL','step'],['Опоры','shiftL','shiftR'],['Idle и Ready','idle','ready']]){
  const b=document.createElement('button');
  b.textContent=title;b.onclick=()=>{panes[0](l);panes[1](r)};
  document.querySelector('nav').append(b);
}
document.querySelector('nav button').click();
</script></html>"""


def gallery(folder,dest):
    from io import BytesIO
    data = {}
    for name,title in (SCENE|JULIA).items():
        path = folder/(name+'.png')
        buf = BytesIO()
        with Image.open(path) as image:
            overlay(folder,name,image.size).save(buf,format='PNG')
        data[name] = dict(title=title,origin='Julia · BodyInstance' if name in JULIA else
                          ('Blender · v9' if name=='source' else 'Blender · Detailed 2А'),
                          frame=base64.b64encode(path.read_bytes()).decode(),
                          bones=base64.b64encode(buf.getvalue()).decode())
    (dest/'Compare.html').write_text(HTML.replace('__DATA__',json.dumps(data)),encoding='utf-8')


if __name__=='__main__':
    src,dst = map(Path,sys.argv[1:])
    dst.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(src/'Bones.csv',dst/'Bones.csv')
    for show_bones in [True,False]:
        plate(src,dst,show_bones)
    gallery(src,dst)
