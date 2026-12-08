"""Round 2 — fitted ceramic shells, integrated back, garment volume and helmet."""
import sys, importlib, bpy, math, os
P=r'C:\Users\Juan\Documents\vscode_projects\freerun\tools'
if P not in sys.path:sys.path.insert(0,P)
import freerun_refine_utils as U;importlib.reload(U)
from freerun_refine_utils import *
from mathutils.bvhtree import BVHTree
C=coll('R2 · Surface-fitted shells')
remove_prefix('R2 ','Shoulder · floating cap','Forearm · white shell','Thigh · floating ceramic panel','Shin · ceramic greave','Knee · white patella','Back · floating scapula','Chest · split ceramic','Abdomen · articulated rib','Hip · ceramic wing','Chest · inset boundary','Back · compact spine battery','Back · ceramic spine cover','Back · vent','Belt · woven hip band','R1 · scapular yoke','R1 · lumbar yoke','Helmet ·','Visor ·')
body,bodyverts,tree=body_tree()

# The original topology/weights remain intact; garment smoothing is adjustable.
group=body.vertex_groups.get('Garment anatomy relaxation') or body.vertex_groups.new(name='Garment anatomy relaxation')
for v,p in zip(body.data.vertices,bodyverts):
    w=1.0 if .64<p.z<1.53 and abs(p.x)<.245 else 0
    if w:group.add([v.index],w,'REPLACE')
sm=body.modifiers.get('Technical suit volume relaxation') or body.modifiers.new('Technical suit volume relaxation','SMOOTH')
sm.factor=.65;sm.iterations=5;sm.vertex_group=group.name
body.modifiers.move(list(body.modifiers).index(sm),0)
di=body.modifiers.get('Technical suit textile thickness') or body.modifiers.new('Technical suit textile thickness','DISPLACE')
di.strength=.0025;di.mid_level=0;di.vertex_group=group.name
body.modifiers.move(list(body.modifiers).index(di),1)

def torso_sampler(s,back,offset):
    def sample(p):
        x,z=p;origin=Vector((s*x,.6 if back else -.6,z));d=Vector((0,-1 if back else 1,0))
        hit,_,_,_=tree.ray_cast(origin,d,1.2)
        y=hit.y if hit is not None else (.13 if back else -.1)
        return (s*x,y+(offset if back else -offset),z)
    return sample

def body_patch(name,outline,s,back,offset=.012,material=WHITE,depth=.007):
    return projected_panel(name,outline,torso_sampler(s,back,offset),(0,1 if back else -1,0),material,C,bone='DEF-spine.003' if max(p[1] for p in outline)>1.3 else 'DEF-spine',depth=depth)

def limb_patch(name,a,b,outline,bone,offset=.012,material=WHITE):
    a,b=Vector(a),Vector(b);z=(b-a).normalized();front=Vector((0,-1,0));front=(front-z*front.dot(z)).normalized();u=z.cross(front).normalized()
    def sample(p):
        t,angle=p
        if 'thigh' in name:angle=angle*.68-(1 if a.x>0 else -1)*.25
        elif 'forearm' in name:angle*=1.7
        elif 'deltoid' in name:angle*=1.45
        c=a.lerp(b,t);n=front*cos(angle)+u*sin(angle)
        hit,_,_,_=tree.ray_cast(c+n*.001,n,.17)
        radius=(hit-c).dot(n) if hit is not None else .055
        radius=max(.028,min(.14,radius))
        return c+n*(radius+offset)
    return projected_panel(name,outline,sample,front,material,C,bone=bone,depth=.007)

for side,s in [('L',1),('R',-1)]:
    # Rounded pectoral and scapular shells share actual body curvature and skin weights.
    chest=[(.018,1.505),(.092,1.527),(.156,1.507),(.174,1.463),(.149,1.384),(.089,1.344),(.025,1.373),(.016,1.444)]
    back=[(.045,1.49),(.113,1.527),(.172,1.514),(.183,1.46),(.16,1.37),(.117,1.306),(.067,1.344),(.043,1.413)]
    body_patch('R2 '+side+' · pectoral isolation pad',chest,s,False,.005,RUBBER,.004)
    body_patch('R2 '+side+' · pectoral ceramic',chest,s,False,.015,WHITE,.009)
    body_patch('R2 '+side+' · scapular isolation pad',back,s,True,.006,RUBBER,.005)
    body_patch('R2 '+side+' · swept scapular ceramic',back,s,True,.017,WHITE,.009)
    # A thin rolled medial edge gives the shell a tooled, continuous perimeter.
    sampler=torso_sampler(s,True,.023)
    tube('R2 '+side+' · scapular medial rolled lip',[sampler((.046,z)) for z in [1.418,1.445,1.47,1.489]],.0025,WHITE,C,'DEF-spine.003')
    ua='DEF-upper_arm.'+side;fa='DEF-forearm.'+side;th='DEF-thigh.'+side;sh='DEF-shin.'+side;foot='DEF-foot.'+side
    shoulder=rig.data.bones[ua].head_local.copy();elbow=rig.data.bones[fa].head_local.copy();wrist=rig.data.bones['DEF-hand.'+side].head_local.copy()
    hip=rig.data.bones[th].head_local.copy();knee=rig.data.bones[sh].head_local.copy();ankle=rig.data.bones[foot].head_local.copy()
    limb_patch('R2 '+side+' · trimmed deltoid cap',shoulder,elbow,[(.12,-1.35),(.11,.2),(.17,1.27),(.29,1.41),(.42,.64),(.39,-.75),(.29,-1.47)],ua,.012)
    limb_patch('R2 '+side+' · asymmetrical forearm shell',elbow,wrist,[(.12,-1.15),(.14,.55),(.23,1.18),(.66,1.24),(.81,.55),(.76,-.85),(.6,-1.26),(.24,-1.3)],fa,.016)
    limb_patch('R2 '+side+' · swept thigh shell',hip,knee,[(.19,-1.42),(.18,.73),(.27,1.65),(.6,1.63),(.76,.67),(.73,-.72),(.61,-1.59),(.3,-1.64)],th,.012)
    limb_patch('R2 '+side+' · tapered shin shell',knee,ankle,[(.14,-1.53),(.12,.62),(.22,1.77),(.66,1.58),(.82,.61),(.78,-.8),(.6,-1.67),(.25,-1.75)],sh,.013)
    limb_patch('R2 '+side+' · floating knee ceramic',hip,knee,[(.83,-.78),(.82,.45),(.91,.97),(1.05,.65),(1.09,-.55),(.96,-1.05)],th,.016)
    # A molded hip shell integrates the harness into the waist, rather than forming a fin.
    body_patch('R2 '+side+' · curved cobalt hip casting',[(.137,1.061),(.173,1.086),(.202,1.06),(.212,1.001),(.181,.961),(.145,.988)],s,True,.018,BLUE,.011)

# One curved spine bridge replaces the battery slab and crossbars.
body_patch('R2 · spine bridge',[(-.035,1.486),(.035,1.486),(.041,1.435),(.033,1.302),(-.033,1.302),(-.041,1.435)],1,True,.018,WHITE,.008)

# Continuous belt samples the pelvis circumference.
vs=[];N=72
for z in [1.002,1.022,1.042]:
    for i in range(N):
        a=i*2*pi/N;n=Vector((sin(a),cos(a),0));c=Vector((0,.02,z));hit,_,_,_=tree.ray_cast(c+n*.38,-n,.45)
        p=hit+n*.01 if hit is not None else c+n*.15
        vs.append(p)
fs=[]
for j in range(2):
    for i in range(N):fs.append((j*N+i,j*N+(i+1)%N,(j+1)*N+(i+1)%N,(j+1)*N+i))
ob=mesh('R2 · body-fitted continuous belt',vs,fs,RUBBER,C,smooth=True)
so=ob.modifiers.new('Belt construction thickness','SOLIDIFY');so.thickness=.008;so.offset=0
inherit_body_weights(ob,tree,body)
# Three padded abdomen panels lie on the garment, without sawtooth floating ribs.
padded=NAVY.copy();padded.name='R2 | navy padded technical textile'
rgb=[((int('22304D'[i:i+2],16)/255+.055)/1.055)**2.4 for i in (0,2,4)]
padded.diffuse_color=(*rgb,1);padded.node_tree.nodes.get('Principled BSDF').inputs['Base Color'].default_value=(*rgb,1)
for i,(za,zb) in enumerate([(1.245,1.302),(1.18,1.237),(1.116,1.172)]):
    body_patch('R2 · padded abdomen '+str(i),[(-.107,za+.014),(-.094,zb),(.094,zb),(.107,za+.014),(.082,za),(-.082,za)],1,False,.008,padded,.004)

# Broader swept spars with genuine triangular lightening windows.
for side,s in [('L',1),('R',-1)]:
    remove_prefix('R1 '+side+' · swept scapular spar','R1 '+side+' · swept iliac spar')
    for label,a,b,width,bone in [('upper',(s*.178,.174,1.501),(s*.204,.168,1.278),.063,'DEF-spine.003'),('lower',(s*.204,.168,1.278),(s*.196,.13,1.045),.045,'DEF-spine.001')]:
        a,b=Vector(a),Vector(b);x,n,z=axes(a,b,(0,1,0));c=(a+b)/2;L=(b-a).length
        outer=[c+x*u+z*v for u,v in [(-width/2,-L/2+.011),(0,-L/2),(width/2,-L/2+.011),(width/2,L/2-.011),(0,L/2),(-width/2,L/2-.011)]]
        tri=[Vector((-.014,-L*.28)),Vector((.015,-L*.2)),Vector((-.008,L*.29))]
        outline=rounded_outline(tri,.14,2);inner=[c+x*p.x+z*p.y for p in outline]
        ob=ring_panel('R2 '+side+' · swept triangular '+label+' spar',outer,inner,n,.014,BLUE,C,None,.0028)
        inherit_body_weights(ob,tree,body,True)

# Purpose-built helmet with an actual recessed visor opening.
HEAD='DEF-spine.006'
rings=[(1.6,.057,.109,.089),(1.625,.084,.129,.107),(1.665,.101,.137,.121),(1.72,.106,.14,.132),(1.775,.103,.135,.132),(1.824,.085,.109,.117),(1.856,.047,.058,.068),(1.868,.002,.003,.003)]
def helmet_point(z,a,offset=0):
    for lo,hi in zip(rings[:-1],rings[1:]):
        if lo[0]<=z<=hi[0]:
            t=(z-lo[0])/(hi[0]-lo[0]);rx=lo[1]*(1-t)+hi[1]*t;rf=lo[2]*(1-t)+hi[2]*t;rb=lo[3]*(1-t)+hi[3]*t;break
    else:rx,rf,rb=.1,.13,.13
    ry=rf if cos(a)>=0 else rb
    return Vector(((rx+offset)*sin(a),.015-(ry+offset)*cos(a),z))
vs=[];N=96
for z,_,_,_ in rings:
    vs.extend(helmet_point(z,i*2*pi/N) for i in range(N))
fs=[]
for j in range(len(rings)-1):
    for i in range(N):
        ang=(i+.5)*2*pi/N;af=(ang+pi)%(2*pi)-pi
        if 1.665<=rings[j][0] and rings[j+1][0]<=1.775 and abs(af)<math.radians(75):continue
        fs.append((j*N+i,j*N+(i+1)%N,(j+1)*N+(i+1)%N,(j+1)*N+i))
fs.extend([tuple(reversed(range(N))),tuple((len(rings)-1)*N+i for i in range(N))])
mesh('R2 · tooled helmet impact shell',vs,fs,NAVY,C,HEAD,smooth=True)
vs=[]
for j in range(13):
    z=1.665+j*.11/12
    for i in range(49):vs.append(helmet_point(z,-math.radians(75)+i*math.radians(150)/48,-.004))
fs=[]
for j in range(12):
    for i in range(48):k=j*49+i;fs.append((k,k+1,k+50,k+49))
mesh('R2 · recessed continuous visor',vs,fs,GLASS,C,HEAD,smooth=True)
for z in [1.665,1.775]:tube('R2 · visor gasket',[helmet_point(z,-math.radians(75)+i*math.radians(150)/64,.001) for i in range(65)],.003,RUBBER,C,HEAD)
for a in [-math.radians(75),math.radians(75)]:tube('R2 · visor side gasket',[helmet_point(z,a,.001) for z in [1.665,1.69,1.72,1.75,1.775]],.003,RUBBER,C,HEAD)
# Chin bar extends forward from the visor opening, with a continuous two-level lip.
for z,r in [(1.638,.0045),(1.65,.0025)]:tube('R2 · shaped chin bar',[helmet_point(z,a,.012) for a in [-1.25+i*2.5/48 for i in range(49)]],r,NAVY if z<1.64 else SEAM,C,HEAD)
# Small aerodynamic crest: curved strips over the crown, not a helmet-sized primitive.
for x in [-.015,.015]:
    pts=[(x,-.09,1.797),(x,-.045,1.846),(x,.016,1.871),(x,.072,1.846),(x,.112,1.805)]
    tube('R2 · crown crest edge',pts,.0025,SEAM,C,HEAD)
for side,s in [('L',1),('R',-1)]:
    c=Vector((s*.106,.032,1.724))
    cyl('R2 '+side+' · cobalt comms housing',c,.0375,.022,(s,0,0),BLUE,C,HEAD,48,.002)
    cyl('R2 '+side+' · ear module inset',c+Vector((s*.013,0,0)),.028,.005,(s,0,0),NAVY,C,HEAD,48,.001)
    torus('R2 '+side+' · ear seal',c+Vector((s*.016,0,0)),(s,0,0),.026,.0015,DARK,C,HEAD)
    panel('R2 '+side+' · white antenna tab',[(s*.119,.045,1.753),(s*.119,.057,1.781),(s*.119,.078,1.786),(s*.119,.078,1.762)],(s,0,0),.007,WHITE,C,HEAD,.003)

# Conform the final shell surface to the evaluated garment in the inspection pose.
# This corrects local B-bone curvature without letting hard shells inherit finger/hip weights.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get();evbody=body.evaluated_get(dg)
posedtree=BVHTree.FromPolygons([evbody.matrix_world@v.co for v in evbody.data.vertices],[list(p.vertices) for p in evbody.data.polygons])
for ob in C.objects:
    if ob.type!='MESH' or not ob.vertex_groups:continue
    if any(w in ob.name for w in ['helmet','visor','ear ','comms','antenna','crest','chin bar','rolled lip','spar','continuous belt']):continue
    bone=ob.vertex_groups[0].name
    if bone not in rig.pose.bones:continue
    transform=rig.matrix_world@rig.pose.bones[bone].matrix@rig.data.bones[bone].matrix_local.inverted();inv=transform.inverted()
    offset=.006 if 'isolation pad' in ob.name else .0135
    if 'padded abdomen' in ob.name:offset=.0075
    for v in ob.data.vertices:
        wp=transform@v.co;hit,normal,idx,distance=posedtree.find_nearest(wp)
        if hit is not None and distance<.14:v.co=inv@(hit+normal*offset)
    ob.data.update()

# Guarantee the requested visible shoulder clearance at the strap surface.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get();clearances={}
for side in ('L','R'):
    cap=bpy.data.objects['R2 '+side+' · trimmed deltoid cap'].evaluated_get(dg)
    capvs=[cap.matrix_world@v.co for v in cap.data.vertices];captree=BVHTree.FromPolygons(capvs,[list(p.vertices) for p in cap.data.polygons])
    for ob in scene.objects:
        if ob.type=='MESH' and ob.name.startswith('R1 '+side+' · continuous arm webbing'):
            for v in ob.data.vertices:
                hit,normal,idx,distance=captree.find_nearest(v.co)
                if hit is not None and distance<.019:
                    delta=v.co-hit
                    if delta.length<.0001:delta=normal
                    if delta.dot(normal)<0:delta=normal
                    v.co=hit+delta.normalized()*.020
            ob.data.update()
    strip=bpy.data.objects['R1 '+side+' · continuous arm webbing']
    clearances[side]=min(captree.find_nearest(v.co)[3] for v in strip.data.vertices)
scene['R2 shoulder clearance m']=str(clearances)
result={'round':2,'render':save_render(2),'shoulder_clearance_m':clearances,'changes':['Body-projected ceramic panels on the retained skeleton','Relaxed technical suit volume','Curved hip/spine integration and triangular frame cutouts','Recessed visor helmet and cobalt comms pods']}
