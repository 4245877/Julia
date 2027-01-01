"""Detailed v9 only. Coordinates below are in avatar mm, Blender axes (+X left, -Y front).
The two frames of each bone are rigid transforms, independent of exported FBX units.
"""
import numpy as np

MM = 1650 / .1907
X, Y, Z = np.eye(3)
ZERO = np.zeros(3)
ROOT, PELVIS, LUMBAR, THORAX, CHEST, NECK, HEAD, TAIL = (
    'Skeleton_4_rootJoint', 'root.x_01', 'spine_01.x_014', 'spine_02.x_015',
    'spine_03.x_016', 'neck.x_017', 'head.x_018', 'c_tail_00.x_0178')
SIDES = (
    ('shoulder.l_0157', 'arm_stretch.l_0158', 'forearm_stretch.l_0159', 'hand.l_0160',
     'thigh_stretch.l_02', 'leg_stretch.l_03', 'foot.l_04', 'toes_01.l_05',
     'arm_twist.l_0177', 'forearm_twist.l_0176', 'thigh_twist.l_07'),
    ('shoulder.r_0136', 'arm_stretch.r_0137', 'forearm_stretch.r_0138', 'hand.r_0139',
     'thigh_stretch.r_08', 'leg_stretch.r_09', 'foot.r_010', 'toes_01.r_011',
     'arm_twist.r_0156', 'forearm_twist.r_0135', 'thigh_twist.r_013'))
# Sections of the two actual hand surfaces, not the open hands of Original.
# Rows run from MCP through PIP and DIP to tip (thumb CMC/MCP/IP/tip).
LANDMARKS = np.array([
    [[[480,203,1217],[504,198,1226],[519,207,1227],[533,226,1225]],
     [[508,226,1244],[536,238,1252],[553,250,1259],[567,263,1265]],
     [[516,235,1231],[542,242,1237],[561,252,1242],[580,266,1250]],
     [[513,235,1214],[540,225,1215],[548,214,1209],[545,199,1200]],
     [[507,228,1199],[529,231,1201],[538,220,1197],[533,207,1190]]],
    [[[27,-184,1495],[55,-194,1487],[76,-210,1484],[98,-226,1485]],
     [[67,-175,1524],[92,-183,1528],[111,-196,1519],[127,-213,1505]],
     [[70,-193,1537],[95,-200,1531],[113,-211,1520],[124,-229,1505]],
     [[67,-208,1538],[86,-211,1533],[103,-222,1517],[114,-235,1506]],
     [[59,-218,1537],[79,-225,1534],[91,-228,1523],[100,-233,1511]]]], dtype=float)


def fingers(i):
    for digit, base in zip(('thumb','index','middle','ring','pinky'), (161,173,170,167,164)):
        for_id = [base+j-21*i for j in range(3)]
        if digit == 'index' and not i:
            for_id[2] = 155
        yield [f'c_{digit}{j+1}.{"lr"[i]}_0{n}' for j,n in enumerate(for_id)]


def unit(v):
    return v / np.linalg.norm(v)


def basis(y, z):
    y = unit(y)
    x = unit(np.cross(y, z))
    return np.column_stack((x, y, np.cross(x, y)))


def turn(axis, degrees):
    x, y, z = unit(axis)
    k = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    a = np.radians(degrees)
    return np.eye(3) + np.sin(a)*k + (1-np.cos(a))*k@k


def swing(a, b):
    a, b = unit(a), unit(b)
    return turn(np.cross(a,b), np.degrees(np.arccos(np.clip(a@b, -1, 1))))


def hinge(a, guide, b, upper, lower):
    """Nearest point to guide on the intersection circle of two segment spheres."""
    v = unit(b-a)
    d = np.linalg.norm(b-a)
    x = (upper**2 - lower**2 + d*d)/(2*d)
    pole = guide-a-v@ (guide-a)*v
    return a + x*v + unit(pole)*np.sqrt(upper**2 - x*x)


def smooth(x):
    u = np.clip(x, 0., 1.)
    return u*u*(3-2*u)


def matrix(r, p):
    m = np.eye(4)
    m[:3,:3], m[:3,3] = r, p
    return m


class Rig:
    def __init__(self, eyes):
        self.bind, self.art, self.parent, self.length = {}, {}, {}, {}
        self.hands, self.feet = [], []
        self.add(ROOT, None, ZERO, Z*80, ZERO, np.eye(3))
        # Symmetric shoulders and hips after removing the two different girdle rotations.
        self.hips = np.array([[131,-101,890],[-57,-34,870]], float)
        self.shoulders = np.array([[95,62,1299],[-64,-88,1331]], float)
        hp, sh = self.hips.mean(0), self.shoulders.mean(0)
        for pair, name in ((self.hips,'pelvis'), (self.shoulders,'chest')):
            across = unit(pair[0]-pair[1])
            back = unit(np.cross(Z, across))
            setattr(self, name, np.column_stack([across,back,np.cross(across,back)]))
        # Rigid head. Level the canthi and use the bridge-to-chin profile for pitch.
        across = unit(eyes[0]-eyes[1])
        back = unit(np.cross(Z,across))
        face = np.column_stack([across,back,np.cross(across,back)]) @ turn(X, 6)
        chest_base = sh-self.chest@np.array([0.,0.,86.])
        self.hip_height = 852.
        self.pelvis = self.pelvis@turn(X,6)
        pelvis = Z*self.hip_height
        lumbar = np.array([0.,0.,984.])
        l0 = hp+self.pelvis@(lumbar-pelvis)
        t0 = np.array([13.,-61.,1120.])
        thorax = lumbar + Z*np.linalg.norm(t0-l0)
        chest = thorax + Z*np.linalg.norm(chest_base-t0)
        self.shoulder_height = chest[2]+86
        neck = chest + [0,-2,134]
        skull = neck + [0,-14,54]
        n0 = chest_base + self.chest@(neck-chest)
        bend = turn(Z,80)@turn(X,3)
        reach = bend@(skull-neck)
        bend = swing(reach,reach+across*8)@bend
        self.add(PELVIS, ROOT, pelvis, lumbar, hp, self.pelvis)
        self.add(LUMBAR, PELVIS, lumbar, thorax, l0, swing(Z,t0-l0)@turn(Z,1))
        self.add(THORAX, LUMBAR, thorax, chest, t0, swing(Z,chest_base-t0)@turn(Z,22))
        self.add(CHEST, THORAX, chest, neck, chest_base, self.chest)
        self.add(NECK, CHEST, neck, skull, n0, bend)
        self.add(HEAD, NECK, skull, skull+Z*164, n0+bend@(skull-neck), face)
        self.add(TAIL, PELVIS, [0,91,982], [0,247,841], hp+self.pelvis@[0,91,130], self.pelvis)
        # A single hanging lock sweeps across the raised right sleeve in v9.
        # Counter-rotate it around its root to separate the two in the low A pose.
        pivot = np.array([-88,-97,1380.])
        target = np.array([4,-155,-335.])
        R = face@swing(target,[-313,88,-221])@turn(target,24)
        self.add('lock.R',HEAD,pivot,pivot+target,n0+bend@(skull-neck)+face@(pivot-skull),R)
        for i in range(2):
            self.arm(i)
            self.leg(i)

    def add(self, name, parent, head, end, sculpt, rotation, normal=None):
        head, end, sculpt = np.array(head,float), np.array(end,float), np.array(sculpt,float)
        v = end-head
        if normal is None:
            normal = -Y if abs(unit(v)@Y) < .9 else Z
        frame = basis(v, normal)
        self.parent[name] = parent
        self.bind[name] = matrix(frame, head)
        self.art[name] = matrix(rotation@frame, sculpt)
        self.length[name] = np.linalg.norm(v)

    def arm(self, i):
        clav, arm, fore, hand, _, _, _, _, at, ft, _ = SIDES[i]
        s = 1-2*i
        a = self.shoulders[i]
        w = np.array(([454,195,1204], [0,-182,1502])[i],float)
        e = hinge(a, ([274,142,1208],[-181,-146,1497])[i], w, 213,191)
        sc = np.array([s*25,-19,self.shoulder_height+12])
        shoulder = np.array([s*np.linalg.norm(self.shoulders[0]-self.shoulders[1])/2,0,self.shoulder_height])
        # Low A bind. The carrying plane is forward, independent of cloth.
        u = turn(Y,-s*19)@(-Z)
        f = turn(np.cross(u,-Y),7)@u
        elbow = shoulder + u*213
        wrist = elbow + f*191
        clav0 = self.shoulders.mean(0) + self.chest@(sc-Z*self.shoulder_height)
        self.add(clav, CHEST, sc, shoulder, clav0, self.chest)
        # In both configurations the positive hinge rotates the wrist towards the pole.
        pole = np.cross(e-a,w-e)
        ru = basis(e-a,pole)@basis(u,np.cross(u,f)).T
        rf = basis(w-e,pole)@basis(f,np.cross(u,f)).T
        self.add(arm, clav, shoulder, elbow, a, ru)
        self.add(fore, arm, elbow, wrist, e, rf)
        self.add(at, arm, shoulder, (elbow+shoulder)*.5, a, swing(self.chest@u,e-a)@self.chest)
        self.add(ft, fore, elbow, (elbow+wrist)*.5, e, rf)
        landmarks = LANDMARKS[i]
        d = landmarks[2,0]-w
        radial = landmarks[1,0]-landmarks[4,0]
        # Dorsal surface points outwards, thumb points forwards.
        dorsal = s*np.cross(radial,d)
        hb = basis(f,s*X)
        rh = basis(d,dorsal)@hb.T
        local = (landmarks-w)@rh + wrist
        self.add(hand,fore,wrist,local[2,0],w,rh,s*X)
        for chain, line, ref in zip(fingers(i), local, landmarks):
            for k, name in enumerate(chain):
                self.add(name, chain[k-1] if k else hand, line[k], line[k+1], ref[k], rh, hb[:,2])
        self.hands.append((a,e,w))

    def leg(self, i):
        _, _, _, _, thigh, shin, foot, toe, _, _, twist = SIDES[i]
        s = 1-2*i
        a = self.hips[i]
        w = np.array(([182,-57,119],[-210,137,133])[i],float)
        e = hinge(a, ([166,-56,509],[-87,43,510])[i], w,381,395)
        hip = np.array([s*np.linalg.norm(self.hips[0]-self.hips[1])/2,0.,self.hip_height])
        # Slight positive knee flexion gives LegSupport a definite branch.
        ankle = np.array([s*116.,4.,[80.56734,79.81374][i]])
        knee = hinge(hip, hip+np.array([s*8,-52,-380]), ankle,381,395)
        ru = swing(self.pelvis@(knee-hip),e-a)@self.pelvis
        rs = swing(self.pelvis@(ankle-knee),w-e)@self.pelvis
        self.add(thigh,PELVIS,hip,knee,a,ru)
        self.add(twist,thigh,hip,(hip+knee)*.5,a,ru)
        self.add(shin,thigh,knee,ankle,e,rs)
        # Rear platform and toe surface have different slopes in the sculpt.
        heading = turn(Z, [-5,-41][i])
        flat = turn(Z, s*6)
        sole = heading@turn(Y,[1.116012,-1.036478][i])
        rear = sole@turn(X,[26.098823,37.430708][i])@flat.T
        tip = sole@turn(X,[10,14][i])@flat.T
        ball = ankle - flat@Y*86 + Z*(25-ankle[2])
        toe0 = w+rear@(ball-ankle)
        self.add(foot,shin,ankle,ball,w,rear,Z)
        self.add(toe,foot,ball,ball-flat@Y*64,toe0,tip,Z)
        self.feet.append((a,e,w,heading,flat))

    def skin(self):
        return {k:self.art[k]@np.linalg.inv(b) for k,b in self.bind.items()}
