"""Round 3 — clean tooling surfaces and a coherent mechanical hardware family."""
import sys, importlib, bpy, math, ast, os
P=r'C:\Users\Juan\Documents\vscode_projects\freerun\tools'
if P not in sys.path:sys.path.insert(0,P)
import freerun_refine_utils as U;importlib.reload(U)
from freerun_refine_utils import *
from mathutils.bvhtree import BVHTree
C=coll('R3 · Refined mechanics and tooling')
THREAD=mat('10 |')
remove_prefix('R3 ','Elbow ·','Knee · cobalt hinge','Knee · exposed axle','Belt · front buckle','Belt · buckle inset')
for ob in list(scene.objects):
    if ob.name.startswith('R2 ') and any(w in ob.name for w in ['pectoral','scapular','isolation pad','rolled lip','deltoid','forearm shell','thigh shell','shin shell','knee ceramic','hip casting','spine bridge','spar']):
        bpy.data.objects.remove(ob,do_unlink=True)
remove_prefix('R1 L · spar flex','R1 R · spar flex','R1 L · junction','R1 R · junction','R1 L · hip yoke','R1 R · hip yoke','R1 L · hip isolation','R1 R · hip isolation')

def bind(ob,bone):
    ob.vertex_groups.new(name=bone).add(list(range(len(ob.data.vertices))),1,'REPLACE');ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
    ar=ob.modifiers.new('Rigid source skeleton attachment','ARMATURE');ar.object=rig

def clean_limb(name,a,b,t0,t1,angle,radii,bone):
    a,b=Vector(a),Vector(b);z=(b-a).normalized();f=Vector((0,-1,0));f=(f-z*f.dot(z)).normalized();u=z.cross(f).normalized();vs=[];NX=48;NY=12
    def radius(t):
        for r0,r1 in zip(radii[:-1],radii[1:]):
            if r0[0]<=t<=r1[0]:
                q=(t-r0[0])/(r1[0]-r0[0]);return r0[1]*(1-q)+r1[1]*q,r0[2]*(1-q)+r1[2]*q
        return radii[0][1:] if t<radii[0][0] else radii[-1][1:]
    for j in range(NY+1):
        q=j/NY
        for i in range(NX+1):
            theta=-angle+2*angle*i/NX
            # Scalloped proximal edge and swept distal tip form one clean tooled outline.
            start=t0+.045*(abs(theta)/angle)**2
            end=t1-.075*(abs(theta)/angle)**2+.013*sin(theta*1.7)
            t=start*(1-q)+end*q;rx,ry=radius(t)
            n=u*sin(theta)*rx+f*cos(theta)*ry
            vs.append(a.lerp(b,t)+n)
    fs=[]
    for j in range(NY):
        for i in range(NX):
            k=j*(NX+1)+i;fs.append((k,k+1,k+NX+2,k+NX+1))
    ob=mesh(name,vs,fs,WHITE,C,smooth=True)
    so=ob.modifiers.new('Uniform 6 mm molded ceramic','SOLIDIFY');so.thickness=.006;so.offset=0
    be=ob.modifiers.new('Continuous tooling edge','BEVEL');be.width=.0015;be.segments=3
    bind(ob,bone)
    # A dark, slightly inset rear seal makes the layered construction readable.
    edge=[vs[NY*(NX+1)+i] for i in range(NX+1)]
    tube(name+' · distal seal',edge,.0017,DARK,C,bone)
    return ob

def smooth_torso(name,outline,s,back,material=WHITE,thick=.008):
    def sample(p):
        x,z=p
        if back:y=.183+.012*cos((z-1.42)*pi/.3)-.22*abs(x)
        else:y=-.131-.008*cos((z-1.42)*pi/.28)+.28*abs(x)
        return (s*x,y,z)
    return projected_panel(name,outline,sample,(0,1 if back else -1,0),material,C,bone='DEF-spine.003',depth=thick)

def roundframe(name,c,z,n,w,h,material=STEEL,depth=.006):
    c=Vector(c);z=Vector(z).normalized();n=Vector(n);n=(n-z*n.dot(z)).normalized();x=n.cross(z).normalized()
    def rect(ww,hh,r):return [(-ww/2+r,-hh/2),(ww/2-r,-hh/2),(ww/2,-hh/2+r),(ww/2,hh/2-r),(ww/2-r,hh/2),(-ww/2+r,hh/2),(-ww/2,hh/2-r),(-ww/2,-hh/2+r)]
    outer=[c+x*a+z*b for a,b in rect(w,h,.007)];inner=[c+x*a+z*b for a,b in rect(w-.012,h-.014,.004)]
    ring_panel(name,outer,inner,n,depth,material,C,None,.0015)
    return x,n,z

def stitch_box(name,c,z,n,w=.026,h=.035):
    c=Vector(c);z=Vector(z).normalized();n=Vector(n);n=(n-z*n.dot(z)).normalized();x=n.cross(z).normalized();c+=n*.0025
    corners=[c-x*w/2-z*h/2,c+x*w/2-z*h/2,c+x*w/2+z*h/2,c-x*w/2+z*h/2]
    pairs=list(zip(corners,corners[1:]+corners[:1]))+[(corners[0],corners[2]),(corners[1],corners[3])]
    for k,(a,b) in enumerate(pairs):
        count=max(4,int((b-a).length/.003))
        for i in range(count):tube(name+' · stitch '+str(k)+'-'+str(i),[a.lerp(b,i/count),a.lerp(b,(i+.62)/count)],.00045,DARK,C,sides=5)

for side,s in [('L',1),('R',-1)]:
    ua='DEF-upper_arm.'+side;fa='DEF-forearm.'+side;th='DEF-thigh.'+side;sh='DEF-shin.'+side;foot='DEF-foot.'+side
    shoulder=rig.data.bones[ua].head_local.copy();elbow=rig.data.bones[fa].head_local.copy();wrist=rig.data.bones['DEF-hand.'+side].head_local.copy()
    hip=rig.data.bones[th].head_local.copy();knee=rig.data.bones[sh].head_local.copy();ankle=rig.data.bones[foot].head_local.copy()
    clean_limb('R3 '+side+' · formed deltoid cap',shoulder,elbow,.07,.45,2.14,[(0,.086,.091),(.15,.089,.093),(.45,.071,.077)],ua)
    clean_limb('R3 '+side+' · formed forearm shell',elbow,wrist,.14,.83,2.05,[(.1,.077,.086),(.3,.08,.089),(.65,.063,.078),(.9,.052,.065)],fa)
    clean_limb('R3 '+side+' · formed thigh shell',hip,knee,.2,.77,1.36,[(.15,.101,.121),(.38,.099,.12),(.6,.089,.11),(.8,.071,.091)],th)
    clean_limb('R3 '+side+' · formed shin shell',knee,ankle,.15,.82,1.65,[(.1,.066,.088),(.3,.078,.099),(.6,.063,.08),(.86,.046,.06)],sh)
    clean_limb('R3 '+side+' · patella shield',hip,knee,.88,1.09,.92,[(.85,.068,.084),(1,.07,.09),(1.1,.055,.077)],th)
    smooth_torso('R3 '+side+' · swept back monocoque',[(.047,1.48),(.103,1.532),(.165,1.518),(.184,1.455),(.151,1.355),(.111,1.316),(.058,1.357),(.046,1.423)],s,True)
    smooth_torso('R3 '+side+' · formed pectoral',[(.018,1.499),(.09,1.523),(.156,1.49),(.166,1.436),(.128,1.365),(.065,1.348),(.017,1.386)],s,False)
    # A single stiff spar with two open windows replaces the B-bone segmented ladder.
    for prefix in ['R1 '+side+' · spar channel webbing','R1 '+side+' · contoured thigh rail','R1 '+side+' · contoured shin rail','R1 '+side+' · continuous outer leg and sole webbing']:remove_prefix(prefix)
    sections=[(1.515,s*.166,.159,.062),(1.385,s*.18,.16,.061),(1.255,s*.181,.143,.05),(1.125,s*.179,.124,.045),(1.042,s*.176,.12,.054)]
    vs=[]
    for z,cx,cy,w in sections:
        vs.extend([(cx-w/2,cy-.007,z),(cx+w/2,cy-.007,z),(cx+w/2,cy+.007,z),(cx-w/2,cy+.007,z)])
    fs=[(3,2,1,0),(16,17,18,19)]
    for j in range(4):
        for i in range(4):fs.append((j*4+i,j*4+(i+1)%4,(j+1)*4+(i+1)%4,(j+1)*4+i))
    spar=mesh('R3 '+side+' · monolithic swept load spar',vs,fs,BLUE,C)
    for k,tri in enumerate([[(s*.15,1.476),(s*.181,1.43),(s*.154,1.365)],[(s*.166,1.235),(s*.187,1.19),(s*.162,1.127)]]):
        cutter=panel('R3 temporary window',[(x,.15,z) for x,z in tri],(0,1,0),.18,None,C)
        bpy.ops.object.select_all(action='DESELECT');spar.select_set(True);bpy.context.view_layer.objects.active=spar
        mod=spar.modifiers.new('Triangular machined lightening window '+str(k),'BOOLEAN');mod.operation='DIFFERENCE';mod.solver='EXACT';mod.object=cutter
        bpy.ops.object.modifier_apply(modifier=mod.name);bpy.data.objects.remove(cutter,do_unlink=True)
    be=spar.modifiers.new('Continuous anodized spar edge','BEVEL');be.width=.003;be.segments=3;bind(spar,'DEF-spine.003')
    # Curved hip mounting plate and actual cam adjuster.
    hipc=Vector((s*.19,.131,1.037));hipworld=point(hipc,'DEF-spine')
    outer=[(s*x,y,z) for x,y,z in [(.15,.107,1.074),(.181,.12,1.088),(.213,.12,1.052),(.21,.105,1.008),(.179,.101,.988),(.15,.104,1.016)]]
    panel('R3 '+side+' · hip load casting',outer,(s,.3,0),.017,BLUE,C,'DEF-spine',.006)
    n=direction((0,1,0),'DEF-spine').normalized();zd=direction((0,0,1),'DEF-spine').normalized();x,n,zd=roundframe('R3 '+side+' · hip cam frame',hipworld+n*.009,zd,n,.058,.058,BLUE,.008)
    cyl('R3 '+side+' · cam barrel',hipworld+n*.012,.007,.043,x,DARK,C,segments=32)
    for d in (-1,1):cyl('R3 '+side+' · cam pin',hipworld+x*d*.028+n*.012,.004,.006,x,STEEL,C,segments=16)
    bar('R3 '+side+' · ceramic cam lever',hipworld+n*.022-zd*.015,hipworld+n*.027+zd*.022,.018,.006,WHITE,C,normal=n,bevel=.002)
    # Frame channel follows the outer edge, leaving each window visible.
    startguide=point((s*.245,.161,1.568),'DEF-spine.003')
    torso_rest=[((s*.187,.177,1.495),'DEF-spine.003'),((s*.199,.177,1.37),'DEF-spine.003'),((s*.198,.158,1.255),'DEF-spine.003'),((s*.195,.138,1.10),'DEF-spine.003'),(hipc,'DEF-spine')]
    torso_pts=[startguide]+[point(p,b) for p,b in torso_rest]
    webbing_strip('R3 '+side+' · guided torso load webbing',torso_pts,[n]*len(torso_pts),C)
    # Articulated clevis family: white boss, cobalt links, navy pin and physical stop.
    for joint,p,a,b,upperbone,lowerbone,rad,upL,loL in [('elbow',elbow,shoulder,wrist,'DEF-upper_arm.'+side+'.001',fa,.014,.06,.07),('knee',knee,hip,ankle,th+'.001',sh,.022,.11,.09)]:
        out=Vector((s,0,0));center=p+out*(.066 if joint=='elbow' else .077)
        d0=(p-a).normalized();d1=(b-p).normalized()
        for label,aa,bb,bone in [('upper',center-d0*upL,center,upperbone),('lower',center,center+d1*loL,lowerbone)]:
            aa,bb=Vector(aa),Vector(bb);along=(bb-aa).normalized();across=out.cross(along).normalized();w=.029 if joint=='elbow' else .036
            outline=[aa-across*w*.32,aa+across*w*.32,aa+along*.01+across*w*.5,bb+across*w*.5,bb+along*.009,bb-across*w*.5,aa+along*.01-across*w*.5]
            panel('R3 '+side+' · '+joint+' '+label+' clevis',outline,out,.005,BLUE,C,bone,.003)
        cyl('R3 '+side+' · '+joint+' white pivot boss',center+out*.005,rad,.017,out,WHITE,C,lowerbone,40,.002)
        torus('R3 '+side+' · '+joint+' pin seal',center+out*.016,out,rad*.66,.0015,DARK,C,lowerbone)
        cyl('R3 '+side+' · '+joint+' recessed pin',center+out*.017,rad*.42,.005,out,NAVY,C,lowerbone,12,.0008)
        stop=center+Vector((0,.018,-.012))
        box('R3 '+side+' · '+joint+' travel stop',stop,(.012,.011,.008),DARK,C,lowerbone,.0015)
    # Ankle pivot and a full-width D ring mechanically join shin webbing to footplate.
    out=Vector((s,0,0));ap=ankle+out*.062+Vector((0,-.015,.026));aw=point(ap,foot);an=direction(out,foot).normalized()
    cyl('R3 '+side+' · ankle pivot boss',ap,.018,.014,out,BLUE,C,foot,40,.002)
    fastener('R3 '+side+' · ankle pivot pin',ap+out*.01,out,C,foot,.004)
    az=direction((0,0,1),foot).normalized();ax,an,az=roundframe('R3 '+side+' · ankle D-ring',aw+an*.014,az,an,.048,.042,STEEL,.006)
    # A wrapped heel cup replaces the unbroken rubber heel block silhouette.
    vs=[];N=32
    for z,rx,ry in [(.052,.053,.058),(.105,.055,.057),(.157,.044,.047)]:
        for i in range(N+1):
            a=-1.85+3.7*i/N;vs.append((s*.135+rx*sin(a),.084+ry*cos(a),z))
    fs=[]
    for j in range(2):
        for i in range(N):k=j*(N+1)+i;fs.append((k,k+1,k+N+2,k+N+1))
    cup=mesh('R3 '+side+' · molded heel and ankle cup',vs,fs,WHITE,C,foot,smooth=True)
    so=cup.modifiers.new('Reinforced heel cup','SOLIDIFY');so.thickness=.006
    # Curved outer rails and strap follow sampled limb radii, with physical keepers.
    _,_,bt=body_tree()
    routes=[];normals=[]
    for label,a,b,bone,ts in [('thigh',hip,knee,th,[.16,.33,.5,.68,.88]),('shin',knee,ankle,sh,[.1,.28,.48,.68,.91])]:
        restpoints=[]
        for t in ts:
            c=a.lerp(b,t);hit,_,_,_=bt.ray_cast(c+out*.001,out,.15)
            radius=(hit-c).dot(out) if hit is not None else .065
            restpoints.append(c+out*(max(.035,min(.11,radius))+.016))
        # A continuous four-sided rail follows the contour instead of five independent boxes.
        rv=[]
        for i,p in enumerate(restpoints):
            tangent=(restpoints[min(i+1,4)]-restpoints[max(0,i-1)]).normalized();width=tangent.cross(out).normalized()
            rv += [p+width*w+out*d for w,d in [(-.022,-.005),(.022,-.005),(.022,.005),(-.022,.005)]]
        rf=[(3,2,1,0),(16,17,18,19)]
        for j in range(4):
            for i in range(4):rf.append((j*4+i,j*4+(i+1)%4,(j+1)*4+(i+1)%4,(j+1)*4+i))
        mesh('R3 '+side+' · '+label+' contoured load channel',rv,rf,BLUE,C,bone,.0025)
        world=[point(p+out*.009,bone) for p in restpoints]
        routes.extend(world);normals.extend([direction(out,bone)]*len(world))
        c=world[2];dz=world[3]-world[1];nn=direction(out,bone).normalized()
        xx,nn,zz=roundframe('R3 '+side+' · '+label+' keeper',c+nn*.005,dz,nn,.049,.021,DARK,.004)
    sole_outer=point((s*.2,.035,.04),foot);sole_down=point((s*.199,.035,-.026),foot);sole_inner=point((s*.106,.035,-.026),foot)
    route=[hipworld]+routes+[aw,sole_outer,sole_down,sole_inner]
    normals=[n]+normals+[an,an,direction((0,0,-1),foot),direction((0,0,-1),foot)]
    webbing_strip('R3 '+side+' · kept leg-to-sole webbing',route,normals,C)
    # Six fold-back anchors per side, with real dashed box-X geometry.
    old=ast.literal_eval(scene['R1 strap routes'])[side]
    anch=Vector(old['arm'][0]);armz=Vector(old['arm'][1])-anch;armn=direction((s,0,0),fa)
    for label,c,zz,nn in [('winch',anch+armz.normalized()*.026,armz,armn),('shoulder',Vector(old['arm'][-1])+(Vector(old['torso'][1])-Vector(old['arm'][-1])).normalized()*.022,Vector(old['torso'][1])-Vector(old['arm'][-1]),n),('hip',hipworld+(routes[0]-hipworld).normalized()*.028,routes[0]-hipworld,n),('ankle',aw+(sole_outer-aw).normalized()*.015,sole_outer-aw,an),('sole outer',sole_down+(sole_inner-sole_down).normalized()*.023,sole_inner-sole_down,direction((0,0,-1),foot)),('sole inner',sole_inner+(sole_down-sole_inner).normalized()*.014,sole_down-sole_inner,direction((0,0,-1),foot))]:
        stitch_box('R3 '+side+' · '+label+' box X',c,zz,nn)

smooth_torso('R3 · curved spine bridge',[(-.033,1.485),(.033,1.485),(.034,1.445),(.028,1.319),(-.028,1.319),(-.034,1.445)],1,True)

# Dense strap sampling makes the visible clearance check meaningful over faces, not just vertices.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get();gaps={}
for side in ('L','R'):
    cap=bpy.data.objects['R3 '+side+' · formed deltoid cap'].evaluated_get(dg)
    capTree=BVHTree.FromPolygons([cap.matrix_world@v.co for v in cap.data.vertices],[list(p.vertices) for p in cap.data.polygons])
    strip=bpy.data.objects['R1 '+side+' · continuous arm webbing'];source=list(strip.data.vertices);points=[];normals=[]
    for i in range(0,len(source)-2,2):
        l0,r0,l1,r1=[source[j].co.copy() for j in [i,i+1,i+2,i+3]]
        count=max(2,int(((l1+r1-l0-r0)*.5).length/.008))
        for j in range(count):
            t=j/count;left=l0.lerp(l1,t);right=r0.lerp(r1,t);c=(left+right)/2;w=(right-left).normalized()
            d=((l1+r1)-(l0+r0)).normalized();normal=w.cross(d).normalized()
            for iteration in range(4):
                tests=[c-w*.018,c,c+w*.018];closest=min((capTree.find_nearest(p) for p in tests),key=lambda h:h[3])
                hit,nn,idx,dist=closest
                if dist>=.02:break
                # Move the whole strap cross-section out, preserving its industrial flat width.
                c+=nn*(.021-dist)
            points.append(c);normals.append(normal)
    points.append((source[-2].co+source[-1].co)/2);normals.append(normals[-1])
    remove_prefix('R1 '+side+' · continuous arm webbing')
    webbing_strip('R3 '+side+' · clear shoulder arm webbing',points,normals,C)
    gaps[side]=min(capTree.find_nearest(p)[3] for p in points)
scene['R3 sampled shoulder centerline clearance m']=str(gaps)

# Dedicated inspection cameras reveal the outlet and shoulder routing for the next review.
main=scene.camera
def detail_camera(name,location,target,scale,path):
    data=bpy.data.cameras.new(name);ob=bpy.data.objects.new(name,data);coll('06 · Inspection studio').objects.link(ob)
    ob.location=location;ob.rotation_euler=(Vector(target)-ob.location).to_track_quat('-Z','Y').to_euler();data.type='ORTHO';data.ortho_scale=scale;ob.hide_set(True)
    scene.camera=ob;scene.render.filepath=path;bpy.ops.render.render(write_still=True);return ob
folder=os.path.join(OUT,'rounds','round-3');os.makedirs(folder,exist_ok=True)
outlet=Vector(scene['R1 cable outlet']);detail_camera('Winch and shoulder inspection',outlet+Vector((1.1,1,.5)),outlet+Vector((0,.19,-.09)),1.0,os.path.join(folder,'winch-detail.png'))
detail_camera('Front and far boot inspection',(3.5,-4,2.6),(0,-.06,1.5),2.35,os.path.join(folder,'front-detail.png'))
scene.camera=main
result={'round':3,'render':save_render(3),'shoulder_centerline_gaps_m':gaps,'changes':['Clean continuous tooled shell surfaces','One-piece swept spars with visible windows','Articulated clevises, cam adjusters, keepers and ankle D-rings','Twelve box-X stitched anchors','Winch and front inspection cameras']}
