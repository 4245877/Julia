"""Preliminary v9 weights. Keep the source topology, isolate regions by material and old skin."""
import numpy as np
from anatomy import PELVIS, LUMBAR, THORAX, CHEST, NECK, HEAD, TAIL, SIDES, LANDMARKS, fingers, smooth


def hand_weights(rig, i, p):
    """Blend the phalanges near shared webs instead of tearing fused finger surfaces."""
    _, e, w = rig.hands[i]
    fore, hand = SIDES[i][2:4]
    candidates = {}
    t = (p-w)@(w-e)/191.
    hand_part = smooth((t+19)/35)
    for chain, line in zip(fingers(i), LANDMARKS[i]):
        for name, start, end in zip(chain,line,line[1:]):
            v = end-start
            u = np.clip((p-start)@v / (v@v),0,1)
            dist2 = ((p-start-u[:,None]*v)**2).sum(1)
            candidates[name] = np.exp(-dist2/92.)
    h = np.column_stack(list(candidates.values())).sum(1)
    # Reserve the proximal palm for the wrist, even near the thumb CMC.
    palm = np.exp(-np.maximum(0,t-52)**2/120.) + 1e-12
    result = {fore:1-hand_part, hand:hand_part*palm/(palm+h)}
    for k, value in candidates.items():
        result[k] = value*hand_part/(palm+h)
    return result


def body_weights(rig, p, old, material):
    # Tiny mislabelled islands on the collar and inside the waistband.
    material[(material==1)&(p[:,2]>1100)] = 2
    material[(material==4)&(abs(p[:,0])<12)] = 3
    material[(material==0)&(p[:,2]<1460)&(p[:,0]<200)] = 2
    n = len(p)
    z = p[:,2]
    W = {}

    def put(name, indices, w):
        if name not in W:
            W[name] = np.zeros(n, 'f4')
        W[name][indices] += w

    cloth = (material == 2) | (material == 3)
    core = np.ones(n)
    for i, suffix in enumerate(('.L','.R')):
        clav,arm,fore,hand,thigh,shin,foot,toe,at,ft,tt = SIDES[i]
        a,e,w = rig.hands[i]
        mask = sum(old[name+suffix] for name in ('clavicle','upper_arm','forearm','hand'))
        total = np.clip(mask,0,1)
        sel = (total>0)&cloth
        core[sel] -= total[sel]
        # The deep hanging part has no arm surface. Use its original mask for
        # the two sides and the measured cross sections along the upper seam.
        u = (p[sel]-a)@(e-a)/213**2
        t = (p[sel]-e)@(w-e)/191**2
        blend = smooth((u+.20)/.52)
        flex = smooth((t+.23)/.48) if not i else old['forearm.R'][sel]
        if i:
            blend = np.maximum(blend,flex)
        twist = smooth((u-.04)/.82)
        roll = smooth((t-.08)/.88)
        level = total[sel]
        put(clav,sel,level*(1-blend))
        put(at,sel,level*blend*(1-flex)*(1-twist))
        put(arm,sel,level*blend*(1-flex)*twist)
        put(ft,sel,level*blend*flex*(1-roll))
        put(fore,sel,level*blend*flex*roll)

        sel = (material==0)&(np.where(i,p[:,0]<200,p[:,0]>200))&(z> (1460 if i else 1100))
        for name, weight in hand_weights(rig,i,p[sel]).items():
            put(name,sel,weight)

        hip,knee,ankle,heading,_ = rig.feet[i]
        # The two leg islands include most of each thigh up to the waist.
        sel = (material==4)&np.where(i,p[:,0]<45,p[:,0]>=45)
        h = z[sel]
        pelvis = smooth((h-679)/141)
        upper = smooth((h-knee[2]+56)/112)
        distal = smooth((h-575)/158)
        shoe = 1-smooth((h-ankle[2]+21)/77)
        t = -(p[sel]-ankle)@heading[:,1]
        front = smooth((t-[25,9][i])/46)
        put(PELVIS,sel,pelvis)
        put(tt,sel,(1-pelvis)*upper*distal)
        put(thigh,sel,(1-pelvis)*upper*(1-distal))
        put(shin,sel,(1-upper)*(1-shoe))
        put(foot,sel,shoe*(1-front))
        put(toe,sel,shoe*front)
        sel = (material==3)
        # The folded front panel nearly touches the left leg in the sculpture.
        # Follow the nearest knee across the fold, fading into the common panel.
        q = p[sel]
        width = 198+138*(1-smooth((q[:,2]-330)/340))
        left = smooth(.5+(q[:,0]-20-.26*q[:,1])/width)
        side = left if not i else 1-left
        front = smooth((105-q[:,1])/195)
        waist = smooth((q[:,2]-679)/141)
        local = smooth((q[:,2]-486)/186)
        common = (.47+.49*front)*(1-local)
        # Ease off away from the leg, especially along the free hem.
        center = np.column_stack([np.interp(q[:,2],[ankle[2],knee[2],hip[2]],
                                            [ankle[c],knee[c],hip[c]]) for c in (0,1)])
        far = smooth((np.linalg.norm(q[:,:2]-center,axis=1)-105)/214)
        amount = ((1-.68*far)*common+local)*(1-waist)*side
        shank = 1-smooth((q[:,2]-knee[2]+169)/336)
        twist = smooth((q[:,2]-575)/158)
        put(tt,sel,amount*(1-shank)*twist)
        put(thigh,sel,amount*(1-shank)*(1-twist))
        put(shin,sel,amount*shank)
        core[sel] -= amount

    fur = material==1
    put(TAIL,fur,old['tail'][fur])
    put(PELVIS,fur,1-old['tail'][fur])
    # A continuous turn through the waist. Keep the belt on the pelvis.
    levels = [PELVIS, LUMBAR, THORAX, CHEST]
    centres = [1040,1125,1190,1260]
    neck = old['head']+old['neck']
    core = np.clip(core,0,1)
    for k,name in enumerate(levels):
        weight = np.interp(z,centres,np.eye(4)[k])
        put(name,cloth,(core*(1-neck)*weight)[cloth])
    for name, source in ((NECK,'neck'),(HEAD,'head')):
        put(name,cloth,(core*old[source])[cloth])
    return W


def inverse_skin(rig, positions, weights):
    """Invert the *blended* affine transform for each point. Four influences as in Julia."""
    keys = list(weights)
    all_w = np.column_stack(list(weights.values()))
    ids = np.argsort(-all_w,axis=1,kind='stable')[:,:4]
    w = np.take_along_axis(all_w,ids,axis=1)
    w[w<1e-5] = 0
    if w.sum(1).min() < .001:
        raise ValueError('Unassigned vertices')
    w /= w.sum(1)[:,None]
    motions = rig.skin()
    matrices = np.array([motions[k][:3] for k in keys])
    blend = np.einsum('nk,nkij->nij',w,matrices[ids])
    linear = blend[:,:,:3]
    det = np.linalg.det(linear)
    print('skin',len(w),'det',det.min(),'minimum at',positions[det.argmin()])
    if det.min() <= .001:
        raise ValueError('Unsafe inverse skin')
    bind = np.linalg.solve(linear,(positions-blend[:,:,3])[:,:,None])[:,:,0]
    return bind,linear,keys,ids,w
