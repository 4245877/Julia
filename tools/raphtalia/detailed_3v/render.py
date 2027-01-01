"""Same Cycles cameras, lights and checks as the earlier garment comparison."""
from pathlib import Path
import sys
HERE = Path(__file__).resolve().parent
BENDS = [
    ('L34','Левое бедро · 34°','bends/L34',0,1.18,0,-.06,.56),
    ('L34detail','34° · передняя складка','bends/L34',0,.26,.05,-.18,.718),
    ('L7','Левое бедро · скручивание 7°','bends/L7',45,1.18,0,-.06,.56),
    ('L7detail','7° · крупно','bends/L7',45,.26,.054,-.178,.706),
    ('R4','Правое бедро · вторая ось −4°','bends/R4',-45,1.18,0,-.06,.56),
    ('R4detail','−4° · крупно','bends/R4',-45,.26,-.051,-.158,.728),
    ('R6','Вторая ось −6° · спереди','bends/R4+2',0,.40,-.05,-.16,.72),
    ('Rback','Обратный ход · 90%','bends/R4back90',0,.40,-.05,-.16,.72),
    ('L36','Левое бедро · 36°','bends/L34+2',78,1.16,0,-.06,.55),
    ('shift','Перенос влево · вид сзади','samples/shiftL',180,.83,0,0,.59),
    ('finger','Relaxed · правые пальцы','samples/relaxed',-40,.42,-.19,-.05,.87),
    ('bent','Relaxed · сгиб справа','motion/mix_relaxed_legR',-40,.42,-.19,-.05,.87)
]


STEPS = [
    ('wrist','Кисть у складки · 480','cycles/wristR_480',-76,.38,-.185,-.02,.823),
    ('twist','Поворот · 1 224','cycles/wristR_1224',-63,.38,-.185,-.02,.823),
    ('twist2','Поворот · 960','cycles/wristR_960',-63,.38,-.185,-.02,.823),
    ('fstep','Relaxed · 1 656','cycles/relaxR_1656',-40,.42,-.19,-.05,.87),
    ('start','Стойка · 0','cycles/calmL_0',78,1.14,0,-.06,.532),
    ('upL','Подъём слева · 360','cycles/calmL_360',78,1.14,0,-.06,.532),
    ('moveL','Вынос слева · 480','cycles/calmL_480',78,1.14,0,-.06,.532),
    ('downL','Касание слева · 672','cycles/calmL_672',78,1.14,0,-.06,.532),
    ('loadL','Две опоры · 960','cycles/calmL_960',78,1.14,0,-.06,.532),
    ('backL','Обратный ход · 1 488','cycles/calmL_1488',78,1.14,0,-.06,.532),
    ('finish','Возврат · 1 992','cycles/calmL_1992',78,1.14,0,-.06,.532),
    ('upR','Подъём справа · 360','cycles/calmR_360',-78,1.14,0,-.06,.532),
    ('moveR','Вынос справа · 480','cycles/calmR_480',-78,1.14,0,-.06,.532),
    ('downR','Касание справа · 672','cycles/calmR_672',-78,1.14,0,-.06,.532),
    ('loadR','Две опоры · 960','cycles/calmR_960',-78,1.14,0,-.06,.532),
    ('backR','Обратный ход · 1 488','cycles/calmR_1488',-78,1.14,0,-.06,.532),
    ('front','Передние складки · 480','cycles/calmL_480',0,1.08,0,-.04,.5),
    ('rear','Задняя кромка · 360','cycles/calmL_360',180,1.08,0,-.04,.5),
    ('rearR','Задняя кромка · 480','cycles/calmR_480',180,1.08,0,-.04,.5),
    ('replayL','Левая рука · 29/91','cycles/armL_480',38,1.77,0,0,.814),
    ('replayR','Правая рука · 66/164','cycles/armR_672',-37,1.77,0,0,.814),
    ('sleeve','Лента и пояс · 672','cycles/armR_672',-136,.93,-.105,0,1.),
    ('gap','Край рукава · 672','cycles/armR_672',-9,.24,-.095,-.002,1.029),
    ('hair','Пряди и рукав · 75/151','reach/r75_151',-92,.93,-.18,0,1.)
]


NEAR = [
    ('peak','Поворот · 739','cycles/wristR_739',-30,.34,-.180,-.02,.825),
    ('reverse','На возврате · 1 229','cycles/wristR_1229',-30,.34,-.180,-.02,.825),
    ('under','Под кистью · 480','cycles/wristR_480',-30,.34,-.180,-.02,.825),
]
TRIAL = NEAR + [v for v in BENDS+STEPS if v[0] in ('bent','wrist','twist','fstep')]
FOLDS = [
    ('foldR','Перед касанием · 610','cycles/calmR_610',0,.31,-.01,-.23,.683),
    ('foldRv','Та же складка · 1 358','cycles/calmR_1358',0,.31,-.01,-.23,.683),
    ('testR','Вынос 80 мм · 818','holdout/shortR_818',0,.31,-.01,-.23,.683),
    ('testRear','Вынос 80 мм · сзади · 818','holdout/shortR_818',180,.78,0,0,.55),
    ('relaxPeak','Relaxed · 314','cycles/relaxR_314',-40,.42,-.19,-.05,.87)
]

def render(work,tag,frames):
    sys.path.insert(0,str(HERE))
    import contacts
    import review
    contacts.setup()
    review.VIEWS = []
    for key,title,path,*params in frames:
        group, pose = path.split('/')
        file = work/(group+tag)/(pose+'.txt')
        assert file.read_bytes() == (work/(group+'A')/file.name).read_bytes()
        review.VIEWS.append((key,title,group+tag+'/'+pose,*params))
    review.render(work/'images'/tag,work,896,[])


if __name__=='__main__':
    work,tag,mode=sys.argv[sys.argv.index('--')+1:]
    render(Path(work),tag,dict(bends=BENDS,steps=STEPS,near=NEAR,trial=TRIAL,folds=FOLDS)[mode])
