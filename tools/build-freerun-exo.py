"""FreeRun EXO-01 inspection model, built over the supplied MaleBase Rigify asset.
Run inside the connected Blender instance. Source asset is never overwritten.
"""
import bpy, math, os
from mathutils import Vector, Matrix
from math import sin, cos, pi

ROOT = r'C:\Users\Juan\Documents\vscode_projects\freerun'
OUT = os.path.join(ROOT, 'art', 'freerun-exo')
os.makedirs(OUT, exist_ok=True)
scene = bpy.data.scenes.get('FREERUN — EXO 01')
if scene is None:
    scene = bpy.data.scenes.new('FREERUN — EXO 01')
bpy.context.window.scene = scene
rig = bpy.data.objects.get('rig')
body = bpy.data.objects.get('Body_Geo')
if body is None:
    path = os.path.join(ROOT, 'male-base-full-rig', 'MaleBase(Blender4.2)', 'MaleBase(Blender4.2)', 'MaleBaseRig(Rigify).blend')
    with bpy.data.libraries.load(path, link=False) as (src, dst):
        dst.objects = ['Body_Geo', 'rig']
    base = bpy.data.collections.new('01 · Original base + rig')
    scene.collection.children.link(base)
    for ob in dst.objects:
        base.objects.link(ob)
    rig, body = bpy.data.objects['rig'], bpy.data.objects['Body_Geo']
if bpy.context.object and bpy.context.object.mode != 'OBJECT':
    bpy.ops.object.mode_set(mode='OBJECT')

def collection(name):
    col = bpy.data.collections.new(name)
    scene.collection.children.link(col)
    return col

armor = collection('02 · Ceramic armor shells')
frame = collection('03 · Cobalt load frame + hinges')
hardware = collection('04 · Winches + hardware')
webbing = collection('05 · Loaded webbing + cable')
studio = collection('06 · Inspection studio')
helmet = collection('07 · Helmet + visor')

def linear(v):
    return v / 12.92 if v <= .04045 else ((v + .055) / 1.055) ** 2.4

def material(name, hexcolor, metal=0, rough=.42):
    rgb = tuple(linear(int(hexcolor[i:i+2],16)/255) for i in (0,2,4))
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*rgb,1)
    m.use_nodes = True
    bs = m.node_tree.nodes.get('Principled BSDF')
    bs.inputs['Base Color'].default_value = (*rgb,1)
    bs.inputs['Metallic'].default_value = metal
    bs.inputs['Roughness'].default_value = rough
    return m

white = material('01 | Ceramic white · F7F9FC','F7F9FC',.15,.28)
blue = material('02 | Anodized cobalt · 315CFF','315CFF',.38,.29)
yellow = material('03 | Signal yellow webbing · FFE500','FFE500',0,.67)
navy = material('04 | Ink navy technical suit · 17223B','17223B',0,.78)
rubber = material('05 | Graphite elastomer','111824',.03,.68)
steel = material('06 | Brushed titanium','9BAAB5',.78,.31)
darksteel = material('07 | Gunmetal fasteners','374253',.7,.32)
glass = material('08 | Ink navy visor · 17223B','17223B',.62,.17)
seam = material('09 | Suit seam tape','2C3B55',0,.72)
thread = material('10 | Yellow reinforcement stitching','BDAF27',0,.8)
cyan = material('11 | Pale status indicators','B0E8FF',.3,.24)
# A subtle fabric grain; material base colors remain portable in GLB.
nt = navy.node_tree
noise = nt.nodes.new('ShaderNodeTexNoise'); noise.inputs['Scale'].default_value=370
bump = nt.nodes.new('ShaderNodeBump'); bump.inputs['Strength'].default_value=.14; bump.inputs['Distance'].default_value=.00045
nt.links.new(noise.outputs['Fac'],bump.inputs['Height'])
nt.links.new(bump.outputs['Normal'],nt.nodes.get('Principled BSDF').inputs['Normal'])
body.data = body.data.copy()
body.data.materials.clear(); body.data.materials.append(navy)
for p in body.data.polygons:
    p.material_index=0; p.use_smooth=True
body['source_asset']='MaleBaseRig(Rigify).blend / Body_Geo; original topology and skin weights retained'
headgroup=body.vertex_groups.get('Covered by enclosed helmet') or body.vertex_groups.new(name='Covered by enclosed helmet')
headverts=[v.index for v in body.data.vertices if (body.matrix_basis@v.co).z>1.601]
headgroup.add(headverts,1,'REPLACE')
mask=body.modifiers.get('Hide head inside enclosed helmet') or body.modifiers.new('Hide head inside enclosed helmet','MASK')
mask.vertex_group=headgroup.name;mask.invert_vertex_group=True
rig.hide_set(False)
for pb in rig.pose.bones:
    pb.location=(0,0,0)
    pb.rotation_mode='QUATERNION'; pb.rotation_quaternion=(1,0,0,0)
    pb.scale=(1,1,1)
rig.location=(0,0,0);rig.rotation_euler=(0,0,0)
bpy.context.view_layer.update()

def link(ob,col):
    for c in list(ob.users_collection): c.objects.unlink(ob)
    col.objects.link(ob)

def finish(ob,name,mat,col,bone=None,bevel=0,smooth=False):
    ob.name=name; link(ob,col)
    if mat: ob.data.materials.append(mat)
    if smooth and ob.type=='MESH':
        for p in ob.data.polygons: p.use_smooth=True
    if bevel:
        b=ob.modifiers.new('Machined edge radii','BEVEL'); b.width=bevel;b.segments=3
    if bone:
        # Rigid weights allow the retained character rig to drive each component.
        if ob.type=='MESH':
            ob.vertex_groups.new(name=bone).add(list(range(len(ob.data.vertices))),1,'REPLACE')
            a=ob.modifiers.new('Follow source skeleton','ARMATURE');a.object=rig
            ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
        else:
            world=ob.matrix_world.copy();ob.parent=rig;ob.parent_type='BONE';ob.parent_bone=bone
            ob.matrix_world=world
    return ob

def mesh(name,verts,faces,mat,col,bone=None,bevel=0,smooth=False):
    me=bpy.data.meshes.new(name);me.from_pydata(verts,[],faces);me.update()
    ob=bpy.data.objects.new(name,me);col.objects.link(ob)
    return finish(ob,name,mat,col,bone,bevel,smooth)

def box(name,center,size,mat,col,bone=None,bevel=.004,rotation=None):
    bpy.ops.mesh.primitive_cube_add(size=1,location=center)
    ob=bpy.context.object
    if rotation: ob.rotation_mode='QUATERNION';ob.rotation_quaternion=rotation
    ob.scale=size
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    return finish(ob,name,mat,col,bone,bevel)

def cyl(name,center,radius,depth,axis,mat,col=hardware,bone=None,vertices=24):
    axis=Vector(axis).normalized()
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices,radius=radius,depth=depth,location=center)
    ob=bpy.context.object;ob.rotation_mode='QUATERNION';ob.rotation_quaternion=Vector((0,0,1)).rotation_difference(axis)
    return finish(ob,name,mat,col,bone,.0015,True)

def bar(name,a,b,width,depth,mat,col,bone=None,normal=(0,1,0),bevel=.003):
    a,b=Vector(a),Vector(b);z=(b-a).normalized()
    y=Vector(normal);y=(y-z*y.dot(z)).normalized();x=y.cross(z).normalized()
    q=Matrix((x,y,z)).transposed().to_quaternion()
    return box(name,(a+b)*.5,(width,depth,(b-a).length),mat,col,bone,bevel,q)

def tube(name,points,radius,mat,col,bone=None):
    # Mesh tubes, so every detail is exported without curve dependencies.
    points=[Vector(p) for p in points];verts=[];n=8
    for i,p in enumerate(points):
        tangent=(points[min(i+1,len(points)-1)]-points[max(0,i-1)]).normalized()
        u=tangent.cross(Vector((0,0,1)))
        if u.length<.05:u=tangent.cross(Vector((0,1,0)))
        u.normalize();v=tangent.cross(u).normalized()
        verts += [p+radius*(u*cos(j*2*pi/n)+v*sin(j*2*pi/n)) for j in range(n)]
    faces=[]
    for i in range(len(points)-1):
        for j in range(n):faces.append((i*n+j,i*n+(j+1)%n,(i+1)*n+(j+1)%n,(i+1)*n+j))
    faces += [tuple(reversed(range(n))),tuple((len(points)-1)*n+j for j in range(n))]
    return mesh(name,verts,faces,mat,col,bone,smooth=True)

def plate(name,outline,normal,thick,mat,col=armor,bone=None,bevel=.004):
    n=Vector(normal).normalized()*thick/2;outline=[Vector(p) for p in outline];k=len(outline)
    vs=[p-n for p in outline]+[p+n for p in outline]
    fs=[tuple(reversed(range(k))),tuple(range(k,2*k))]
    fs += [(i,(i+1)%k,(i+1)%k+k,i+k) for i in range(k)]
    return mesh(name,vs,fs,mat,col,bone,bevel)

def bolt(name,p,normal,bone,col=hardware,r=.005):
    p=Vector(p);n=Vector(normal).normalized()
    cyl(name+' · countersunk seat',p,r*1.35,.002,n,darksteel,col,bone,16)
    cyl(name+' · hex pin',p+n*.0016,r,.003,n,steel,col,bone,6)

def buckle(name,center,direction,width=.055,length=.045,normal=(0,1,0),bone=None):
    c=Vector(center);z=Vector(direction).normalized();n=Vector(normal);n=(n-z*n.dot(z)).normalized();x=n.cross(z).normalized()
    for side in (-1,1):
        bar(name+' · side',c+x*side*width/2-z*length/2,c+x*side*width/2+z*length/2,.006,.008,steel,hardware,bone,n,.0015)
        bar(name+' · crossbar',c+z*side*length/2-x*width/2,c+z*side*length/2+x*width/2,.006,.008,steel,hardware,bone,n,.0015)
    bar(name+' · locking roller',c-x*width/2,c+x*width/2,.006,.009,darksteel,hardware,bone,n,.0015)

def ellipsoid(name,center,scale,mat,col,bone):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=48,ring_count=24,location=center)
    ob=bpy.context.object;ob.scale=scale
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    return finish(ob,name,mat,col,bone,0,True)

def shell(name,a,b,rings,theta,mat,bone,col=armor):
    # Longitudinal shell with variable radii and a deliberately open underside.
    a,b=Vector(a),Vector(b);axis=(b-a).normalized()
    f=Vector((0,-1,0));f=(f-axis*f.dot(axis)).normalized();u=axis.cross(f).normalized()
    verts=[];steps=20
    for t,rx,ry in rings:
        c=a.lerp(b,t)
        for i in range(steps+1):
            ang=theta[0]+(theta[1]-theta[0])*i/steps
            verts.append(c+u*(rx*sin(ang))+f*(ry*cos(ang)))
    faces=[]
    for k in range(len(rings)-1):
        for j in range(steps):
            v=k*(steps+1)+j;faces.append((v,v+1,v+steps+2,v+steps+1))
    ob=mesh(name,verts,faces,mat,col,None,0,True)
    so=ob.modifiers.new('Shell wall thickness','SOLIDIFY');so.thickness=.008
    be=ob.modifiers.new('Soft ceramic lip','BEVEL');be.width=.003;be.segments=3
    if bone:
        ob.vertex_groups.new(name=bone).add(list(range(len(verts))),1,'REPLACE')
        mod=ob.modifiers.new('Follow source skeleton','ARMATURE');mod.object=rig
        ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
    return ob

HEAD='DEF-spine.006';CHEST='DEF-spine.003';HIPS='DEF-spine'
# Helmet: enclosed shell, curved wraparound lens, rim and exposed side pivots.
verts=[];faces=[];hrings=[(1.611,.059,.095),(1.631,.084,.125),(1.686,.104,.133),(1.749,.106,.133),(1.805,.091,.111),(1.849,.055,.067),(1.864,.003,.004)]
for z,rx,ry in hrings:
    verts += [(rx*sin(i*2*pi/48),.016-ry*cos(i*2*pi/48),z) for i in range(48)]
for j in range(len(hrings)-1):
    for i in range(48):faces.append((j*48+i,j*48+(i+1)%48,(j+1)*48+(i+1)%48,(j+1)*48+i))
faces.extend([tuple(reversed(range(48))),tuple((len(hrings)-1)*48+i for i in range(48))])
mesh('Helmet · enclosed impact shell',verts,faces,navy,helmet,HEAD,0,True)
def helmet_radius(z):
    for (z0,x0,y0),(z1,x1,y1) in zip(hrings[:-1],hrings[1:]):
        if z0<=z<=z1:
            t=(z-z0)/(z1-z0);return x0+(x1-x0)*t,y0+(y1-y0)*t
    return .1,.13
verts=[];faces=[]
for j in range(9):
    lat=-.46+j*.88/8
    z=1.724+.139*sin(lat);rx,ry=helmet_radius(z)
    for i in range(33):
        ang=-1.24+i*2.48/32
        verts.append(((rx+.003)*sin(ang),.016-(ry+.005)*cos(ang),z))
for j in range(8):
    for i in range(32):
        k=j*33+i;faces.append((k,k+1,k+34,k+33))
mesh('Visor · uninterrupted wraparound lens',verts,faces,glass,helmet,HEAD,0,True)
for lat,label in [(-.46,'lower seal'),(.42,'brow seal')]:
    z=1.724+.139*sin(lat);rx,ry=helmet_radius(z)
    pts=[((rx+.004)*sin(t),.016-(ry+.007)*cos(t),z) for t in [-1.25+i*2.5/48 for i in range(49)]]
    tube('Visor · '+label,pts,.0045,rubber,helmet,HEAD)
# Subtle pale lens reflection is geometry, not an image pasted onto the model.
tube('Visor · narrow reflection',[(-.071,-.081,1.768),(-.052,-.103,1.773),(-.025,-.116,1.776)],.0014,steel,helmet,HEAD)
for s in (-1,1):
    cyl('Helmet · comms ring',(s*.103,.018,1.735),.041,.014,(s,0,0),rubber,helmet,HEAD)
    cyl('Helmet · titanium rim',(s*.112,.018,1.735),.034,.009,(s,0,0),steel,helmet,HEAD)
    cyl('Helmet · cobalt receiver',(s*.118,.018,1.735),.029,.008,(s,0,0),navy,helmet,HEAD)
    for dz in (-.032,.032):bolt('Helmet hinge',(s*.102,.032,1.735+dz),(s,0,0),HEAD,helmet,.003)
    plate('Helmet · temple tab',[(s*.09,.031,1.785),(s*.088,.058,1.805),(s*.079,.078,1.791),(s*.099,.057,1.765)],(s,0,0),.009,white,helmet,HEAD)
    tube('Helmet · shell seam',[(s*.053,.065,1.842),(s*.083,.092,1.803),(s*.096,.107,1.743)],.0014,seam,helmet,HEAD)
    plate('Helmet · jaw guard',[(s*.079,-.048,1.659),(s*.06,-.075,1.627),(s*.03,-.104,1.63),(s*.04,-.11,1.65)],(s,-1,0),.01,navy,helmet,HEAD)
shell('Collar · flexible neck seal',(0,.036,1.566),(0,.02,1.628),[(0,.068,.064),(.3,.073,.068),(1,.067,.067)],(-pi,pi),rubber,'DEF-spine.005',helmet)

# Torso shells leave the sides flexible and keep a slim athletic outline.
for s in (-1,1):
    outline=[(s*.022,-.075,1.525),(s*.115,-.07,1.535),(s*.182,-.056,1.479),(s*.16,-.098,1.364),(s*.086,-.127,1.321),(s*.021,-.131,1.36)]
    plate('Chest · split ceramic '+str(s),outline,(0,-1,0),.018,white,armor,CHEST,.009)
    tube('Chest · inset boundary',[(s*.045,-.143,1.381),(s*.095,-.14,1.353),(s*.143,-.115,1.383)],.0035,darksteel,armor,CHEST)
    bolt('Chest quick-release',(s*.151,-.099,1.449),(0,-1,0),CHEST)
    # Scapular shells, backpack and open cobalt side truss.
    plate('Back · floating scapula',[(s*.035,.163,1.525),(s*.138,.171,1.519),(s*.187,.149,1.45),(s*.167,.16,1.343),(s*.084,.163,1.312),(s*.038,.17,1.39)],(0,1,0),.024,white,armor,CHEST,.009)
    bar('Frame · shoulder mast',(s*.178,.196,1.496),(s*.203,.186,1.247),.034,.025,blue,frame,CHEST)
    bar('Frame · swept diagonal',(s*.181,.196,1.368),(s*.231,.177,1.028),.03,.024,blue,frame,'DEF-spine.002')
    bar('Frame · hip fork',(s*.231,.177,1.028),(s*.147,.165,1.067),.038,.026,blue,frame,HIPS)
    bar('Frame · lower return',(s*.147,.165,1.067),(s*.131,.178,1.208),.025,.025,blue,frame,'DEF-spine.001')
    bar('Frame · triangular cross brace',(s*.131,.178,1.208),(s*.203,.186,1.247),.022,.025,blue,frame,'DEF-spine.002')
    for x,y,z in [(s*.179,.214,1.46),(s*.202,.204,1.267),(s*.224,.196,1.057),(s*.151,.185,1.083)]:bolt('Frame captive bolt',(x,y,z),(0,1,0),CHEST if z>1.3 else HIPS)
    # Guide sits BESIDE the shoulder, separated from the white cap by air.
    bar('Shoulder guide · outrigger',(s*.178,.195,1.498),(s*.34,.192,1.506),.023,.024,blue,frame,CHEST)
    buckle('Shoulder · frame-mounted fairlead',(s*.34,.189,1.506),(0,0,1),.065,.047,(0,1,0),CHEST)
    cyl('Shoulder · guide axle',(s*.34,.189,1.506),.011,.066,(1,0,0),darksteel,frame,CHEST)

box('Back · compact spine battery',(0,.184,1.359),(.104,.061,.235),rubber,frame,CHEST,.013)
box('Back · ceramic spine cover',(0,.222,1.384),(.078,.017,.19),white,armor,CHEST,.008)
for z in [1.32,1.34,1.36]: box('Back · vent',(0,.233,z),(.047,.004,.006),darksteel,hardware,CHEST,.001)
for i in range(4):
    z=1.28-i*.051
    plate('Abdomen · articulated rib '+str(i),[(-.122,-.112,z+.02),(-.059,-.142,z+.025),(.059,-.142,z+.025),(.122,-.112,z+.02),(.11,-.115,z-.014),(0,-.146,z-.025),(-.11,-.115,z-.014)],(0,-1,0),.008,seam,armor,'DEF-spine.002' if i<2 else 'DEF-spine.001',.003)
box('Belt · front buckle',(0,-.142,1.016),(.073,.021,.054),steel,hardware,HIPS,.004)
box('Belt · buckle inset',(0,-.155,1.016),(.05,.006,.032),darksteel,hardware,HIPS,.003)
for s in (-1,1):
    bar('Belt · woven hip band',(s*.04,-.119,1.019),(s*.18,.005,1.022),.045,.012,rubber,armor,HIPS)
    plate('Hip · ceramic wing',[(s*.167,.013,1.073),(s*.205,.03,1.037),(s*.202,.077,.968),(s*.16,.096,.948),(s*.146,.051,.994)],(s,0,0),.016,white,armor,HIPS,.005)

limbs={}
for side,s in [('L',1),('R',-1)]:
    def pt(x,y,z):return Vector((s*x,y,z))
    shoulder=pt(.199427,.077961,1.454859);elbow=pt(.373505,.091513,1.26473);wrist=pt(.539592,-.015017,1.111061)
    hip=pt(.112301,.031772,.963595);knee=pt(.1238,.03733,.539216);ankle=pt(.131674,.089495,.085609)
    ua='DEF-upper_arm.'+side;fa='DEF-forearm.'+side;th='DEF-thigh.'+side;sh='DEF-shin.'+side;foot='DEF-foot.'+side;hand='DEF-hand.'+side
    limbs[side]=(shoulder,elbow,wrist,hip,knee,ankle)
    shell('Shoulder · floating cap '+side,shoulder,elbow,[(0,.071,.071),(.12,.092,.093),(.43,.079,.081),(.48,.068,.071)],(-2.02,2.02),white,ua)
    shell('Upper arm · flex sleeve '+side,shoulder,elbow,[(.5,.068,.07),(.55,.073,.074),(.85,.055,.06),(.9,.052,.059)],(-pi,pi),seam,ua)
    # Forearm rail is dorsal; the enclosed winch nests under the arm.
    shell('Forearm · cobalt cradle '+side,elbow,wrist,[(.06,.059,.067),(.16,.067,.072),(.72,.052,.061),(.91,.042,.049)],(-2.13,2.13),blue,fa,frame)
    shell('Forearm · white shell '+side,elbow,wrist,[(.13,.073,.086),(.23,.078,.09),(.67,.065,.079),(.82,.056,.068)],(-1.25,1.25),white,fa)
    shell('Wrist · compression cuff '+side,elbow,wrist,[(.86,.043,.049),(.89,.049,.053),(1,.044,.047)],(-pi,pi),rubber,fa)
    # Under-brace winch: long, slim casing, cobalt spine, wrist-facing outlet.
    axis=(wrist-elbow).normalized();under=Vector((0,.058,0));center=elbow.lerp(wrist,.54)+under
    z=axis; y=Vector((0,1,0));y=(y-z*y.dot(z)).normalized();x=y.cross(z).normalized();q=Matrix((x,y,z)).transposed().to_quaternion()
    box('Winch '+side+' · cobalt mounting spine',center-y*.006,(.063,.028,.208),blue,hardware,fa,.006,q)
    box('Winch '+side+' · enclosed low-profile casing',center+y*.015,(.057,.042,.18),white,hardware,fa,.008,q)
    box('Winch '+side+' · dark service inset',center+y*.038,(.032,.003,.071),navy,hardware,fa,.002,q)
    outlet=elbow.lerp(wrist,.92)+under+y*.008
    cyl('Winch '+side+' · cable outlet surround',outlet,.012,.014,axis,darksteel,hardware,fa)
    cyl('Winch '+side+' · dark cable outlet',outlet+axis*.008,.0065,.016,axis,rubber,hardware,fa)
    for t in (.21,.72):
        c=elbow.lerp(wrist,t)+under+y*.04
        bolt('Winch '+side+' · service screw',c,y,fa,r=.0035)
    # Outer spine-to-webbing saddle, clearly separate from the open glove.
    saddle=elbow.lerp(wrist,.62)+Vector((s*.062,.008,0))
    bar('Winch '+side+' · strap spine bridge',center,saddle,.023,.019,blue,hardware,fa,(0,1,0))
    buckle('Winch '+side+' · webbing anchor',saddle,axis,.055,.042,(s,0,0),fa)
    ellipsoid('Elbow · flexible pad '+side,elbow+Vector((0,.038,0)),(.057,.041,.054),rubber,armor,fa)
    cyl('Elbow · outer hinge '+side,elbow+Vector((s*.06,0,0)),.033,.013,(s,0,0),darksteel,frame,fa)
    cyl('Elbow · hinge pin '+side,elbow+Vector((s*.069,0,0)),.015,.009,(s,0,0),steel,hardware,fa)
    # Gloves retain the original individual fingers and their skinning.
    shell('Glove · metacarpal shield '+side,wrist,pt(.598,-.058,1.049),[(.04,.034,.03),(.28,.044,.032),(.72,.035,.028)],(-1.2,1.2),navy,hand)
    for t in (.21,.29,.37):
        c=shoulder.lerp(elbow,t)
        # Narrow dark seams on upper arm, visible at the cap's opening.
        if t==.37: shell('Arm · joint rib '+side,shoulder,elbow,[(.69,.06,.065),(.72,.062,.066)],(-pi,pi),rubber,ua)
    shell('Thigh · upper compression band '+side,hip,knee,[(.12,.088,.106),(.2,.089,.104)],(-pi,pi),rubber,th)
    shell('Thigh · floating ceramic panel '+side,hip,knee,[(.2,.098,.123),(.28,.1,.125),(.63,.084,.117),(.71,.072,.1)],(-1.1,1.1),white,th)
    shell('Knee · flexible gasket '+side,hip,knee,[(.85,.059,.078),(.91,.062,.077),(1.04,.06,.071)],(-pi,pi),rubber,th)
    shell('Knee · white patella '+side,knee+Vector((0,-.006,.065)),knee+Vector((0,-.006,-.071)),[(0,.043,.071),(.18,.062,.087),(.68,.059,.084),(1,.034,.064)],(-1.15,1.15),white,sh)
    cyl('Knee · cobalt hinge '+side,knee+Vector((s*.069,0,0)),.035,.015,(s,0,0),blue,frame,sh)
    cyl('Knee · exposed axle '+side,knee+Vector((s*.081,0,0)),.015,.011,(s,0,0),steel,hardware,sh)
    shell('Shin · ceramic greave '+side,knee,ankle,[(.15,.061,.085),(.25,.076,.097),(.69,.056,.069),(.87,.044,.056)],(-1.3,1.3),white,sh)
    shell('Shin · lower cuff '+side,knee,ankle,[(.78,.047,.058),(.87,.044,.052)],(-pi,pi),rubber,sh)
    bar('Thigh · outer cobalt rail '+side,hip+Vector((s*.099,.035,-.08)),knee+Vector((s*.074,.026,.067)),.027,.023,blue,frame,th,(s,0,0))
    bar('Shin · outer cobalt rail '+side,knee+Vector((s*.075,.018,-.054)),ankle+Vector((s*.058,.012,.034)),.026,.023,blue,frame,sh,(s,0,0))
    for center,axisn,bn in [(hip+Vector((s*.105,0,-.07)),(s,0,0),th),(ankle+Vector((s*.059,0,.03)),(s,0,0),sh)]:bolt('Leg rail pin '+side,center,axisn,bn)
    # Full sculpted boot shell plus separate reinforced under-sole plate and tread.
    x0=s*.135
    boot_outline=[(x0-.058,-.15,.035),(x0-.061,-.108,.066),(x0-.047,.044,.097),(x0-.039,.127,.089),(x0+.039,.136,.083),(x0+.059,.063,.071),(x0+.059,-.104,.06),(x0+.044,-.15,.038)]
    plate('Boot · graphite body '+side,boot_outline,(0,0,1),.052,rubber,armor,foot,.012)
    box('Boot · heel block '+side,(x0,.105,.041),(.106,.09,.078),navy,armor,foot,.012)
    plate('Boot · white toe cap '+side,[(x0-.057,-.154,.063),(x0+.047,-.154,.063),(x0+.059,-.108,.079),(x0+.044,-.058,.083),(x0-.05,-.058,.083),(x0-.061,-.108,.079)],(0,0,1),.013,white,armor,foot,.006)
    sole=[(x0-.061,-.163,-.009),(x0+.049,-.163,-.009),(x0+.066,-.129,-.009),(x0+.061,.132,-.009),(x0+.038,.151,-.009),(x0-.045,.148,-.009),(x0-.063,.12,-.009),(x0-.067,-.12,-.009)]
    plate('Footplate · load-bearing titanium sole '+side,sole,(0,0,1),.018,steel,frame,foot,.005)
    box('Footplate · cobalt central keel '+side,(x0,-.002,-.022),(.031,.271,.012),blue,frame,foot,.003)
    for yi in [-.135,-.092,-.049,.005,.054,.107]:
        for dx in [-.042,.042]:box('Boot · segmented traction lug '+side,(x0+dx,yi,-.026),(.029,.031,.013),rubber,armor,foot,.003)
    for yy in (-.126,.115):bolt('Footplate · captive sole bolt '+side,(x0,yy,-.033),(0,0,-1),foot,r=.004)
    buckle('Footplate · outer strap anchor '+side,(x0+s*.069,.042,.027),(0,0,1),.055,.046,(s,0,0),foot)
    bar('Footplate · outer stirrup '+side,(x0+s*.069,.042,-.011),(x0+s*.069,.042,.071),.021,.016,blue,frame,foot,(s,0,0))

# Save design metadata directly in the inspectable artifact.
scene['Design']='FreeRun EXO-01 | lightweight industrial rope-swing exoskeleton'
scene['Palette']='#F7F9FC / #315CFF / #FFE500 / #17223B'
scene['Model notes']='Original MaleBase body topology and Rigify rig. Separate fitted armor and winches. Loaded webbing is authored for the displayed swing pose.'
scene['Load path']='Cable outlet → enclosed under-forearm winch → outer-forearm webbing saddle → shoulder-side fairlead → cobalt side frame → outer hip → knee guide → under-sole footplate.'

# Pose using the asset's existing FK controls, without rebuilding its skeleton.
def aim(control,direction):
    pb=rig.pose.bones[control]
    bpy.context.view_layer.update()
    m=pb.matrix.copy();cur=m.to_3x3()@Vector((0,1,0))
    delta=cur.rotation_difference(Vector(direction).normalized())
    m=delta.to_matrix().to_4x4()@m;m.translation=pb.head
    pb.matrix=m;bpy.context.view_layer.update()

for side in ('L','R'):
    rig.pose.bones['upper_arm_parent.'+side]['IK_FK']=1.0
    rig.pose.bones['thigh_parent.'+side]['IK_FK']=1.0
bpy.context.view_layer.update()
aim('upper_arm_fk.L',(.13,-.98,.14));aim('forearm_fk.L',(.03,-.997,.07));aim('hand_fk.L',(.0,-.97,.24))
aim('upper_arm_fk.R',(-.34,-.88,-.18));aim('forearm_fk.R',(-.10,-.97,.23));aim('hand_fk.R',(.0,-.96,.28))
aim('thigh_fk.L',(.24,-.78,-.58));aim('shin_fk.L',(.13,-.92,-.37));aim('foot_fk.L',(.03,-.15,.98))
aim('thigh_fk.R',(-.72,-.67,-.05));aim('shin_fk.R',(-.2,.55,-.81));aim('foot_fk.R',(-.2,-.5,.84))
# Roll the nearer foot outward so the reinforced underside can be inspected.
pb=rig.pose.bones['foot_fk.L'];bpy.context.view_layer.update()
axis=(pb.matrix.to_3x3()@Vector((0,1,0))).normalized()
rest=rig.data.bones['DEF-foot.L'].matrix_local
current=(rig.pose.bones['DEF-foot.L'].matrix.to_3x3()@rest.to_3x3().inverted()@Vector((0,0,-1))).normalized()
desired=Vector((1,-.2,0));desired=(desired-axis*desired.dot(axis)).normalized()
current=(current-axis*current.dot(axis)).normalized()
angle=math.atan2(axis.dot(current.cross(desired)),current.dot(desired))
m=Matrix.Rotation(angle,4,axis)@pb.matrix;m.translation=pb.head;pb.matrix=m
bpy.context.view_layer.update()
# Whole-character lean gives the suspended posture while preserving rig controls.
rig.rotation_euler=(-.33,0,-.16)
rig.location=(0,0,.36)
bpy.context.view_layer.update()

def posed(p,bone):
    return rig.matrix_world @ rig.pose.bones[bone].matrix @ rig.data.bones[bone].matrix_local.inverted() @ Vector(p)

def ribbon(name,points,width=.034,normal=(0,1,0),stitch=True):
    pts=[Vector(p) for p in points];vs=[];sides=[]
    # Independent strip segments keep each loaded span straight and flat.
    for i in range(len(pts)-1):
        a,b=pts[i],pts[i+1];d=(b-a).normalized();n=Vector(normal)
        n=(n-d*n.dot(d)).normalized();w=d.cross(n).normalized()*width/2
        vs.extend([a-w,a+w,b+w,b-w]);sides.append((a,b,w,n))
    fs=[(4*i,4*i+1,4*i+2,4*i+3) for i in range(len(pts)-1)]
    ob=mesh(name,vs,fs,yellow,webbing)
    so=ob.modifiers.new('Industrial woven belt thickness','SOLIDIFY');so.thickness=.003
    be=ob.modifiers.new('Soft webbing edge','BEVEL');be.width=.001;be.segments=2
    for i,(a,b,w,n) in enumerate(sides):
        for s in (-1,1):tube(name+' · woven edge',[a+w*s*.88+n*.0019,b+w*s*.88+n*.0019],.00065,thread,webbing)
        if stitch and (b-a).length>.08:
            # Box-X reinforcement at the strap anchor.
            d=(b-a).normalized();c=a+d*.027
            tube(name+' · anchor box',[c-w*.72+n*.002,c+w*.72+n*.002,c+w*.72+d*.031+n*.002,c-w*.72+d*.031+n*.002,c-w*.72+n*.002],.0008,thread,webbing)
            tube(name+' · X stitch',[c-w*.72+n*.002,c+w*.72+d*.031+n*.002],.0008,thread,webbing)
            tube(name+' · X stitch',[c+w*.72+n*.002,c-w*.72+d*.031+n*.002],.0008,thread,webbing)
    return ob

outlets={}
for side,s in [('L',1),('R',-1)]:
    shoulder,elbow,wrist,hip,knee,ankle=limbs[side]
    fa='DEF-forearm.'+side;th='DEF-thigh.'+side;sh='DEF-shin.'+side;foot='DEF-foot.'+side
    anchor=posed(elbow.lerp(wrist,.62)+Vector((s*.068,.008,0)),fa)
    guide=posed((s*.34,.189,1.506),CHEST)
    ribbon('Load strap '+side+' · winch to shoulder-side fairlead',[anchor,guide],.036,(s,0,.25))
    frame_mid=posed((s*.211,.216,1.229),'DEF-spine.002')
    hipguide=posed((s*.235,.205,1.032),HIPS)
    ribbon('Load strap '+side+' · frame to hip',[guide,frame_mid,hipguide],.036,(0,1,0))
    thighguide=posed(hip+Vector((s*.112,.035,-.08)),th)
    kneeguide=posed(knee+Vector((s*.089,.026,0)),sh)
    anklepoint=posed(ankle+Vector((s*.068,.012,.032)),sh)
    sole=posed((s*.204,.042,.027),foot)
    ribbon('Load strap '+side+' · outer leg to footplate',[hipguide,thighguide,kneeguide,anklepoint,sole],.036,(s,0,0))
    # Small visible rollover under the plate closes the load path.
    under=posed((s*.174,.042,-.04),foot)
    ribbon('Load strap '+side+' · under-sole return',[sole,under],.036,(0,1,0),False)
    for label,p,d,n in [('Hip adjuster',hipguide,frame_mid-hipguide,(0,1,0)),('Knee guide',kneeguide,anklepoint-kneeguide,(s,0,0))]:
        buckle(label+' '+side,p,d,.055,.045,n)
    axis=(wrist-elbow).normalized();y=Vector((0,1,0));y=(y-axis*y.dot(axis)).normalized()
    outlet=elbow.lerp(wrist,.92)+Vector((0,.058,0))+y*.008+axis*.02
    outlets[side]=posed(outlet,fa)

# A single taut line visibly exits the extended forearm's underside outlet.
start=outlets['L'];end=start+Vector((.12,-2.15,1.02))
tube('Cable · taut winch line',[start,end],.0042,darksteel,webbing)
# Fine helical surface geometry makes the line readable as cable up close.
axis=(end-start).normalized();u=axis.cross(Vector((0,0,1))).normalized();v=axis.cross(u)
pts=[]
for i in range(641):
    t=i/640;angle=t*2*pi*88
    pts.append(start.lerp(end,t)+.0039*(u*cos(angle)+v*sin(angle)))
tube('Cable · braided outer strand',pts,.0007,steel,webbing)

# Studio, inspection camera, and uncluttered viewport.
world=bpy.data.worlds.new('FreeRun · soft slate studio');world.use_nodes=True
world.node_tree.nodes['Background'].inputs[0].default_value=(.105,.13,.18,1)
world.node_tree.nodes['Background'].inputs[1].default_value=.65;scene.world=world
def area_light(name,loc,energy,size,color):
    data=bpy.data.lights.new(name,'AREA');data.energy=energy;data.shape='DISK';data.size=size;data.color=color
    ob=bpy.data.objects.new(name,data);studio.objects.link(ob);ob.location=loc
    ob.rotation_euler=(Vector((0,0,1.35))-ob.location).to_track_quat('-Z','Y').to_euler()
    return ob
area_light('Key · large softbox',(3,-4,5),700,4,(.84,.91,1))
area_light('Rim · cool strip',(-3,2,4),950,3,(.6,.74,1))
area_light('Fill · warm softbox',(1,3,1.7),450,3,(1,.91,.75))
camdata=bpy.data.cameras.new('FreeRun · three-quarter inspection');cam=bpy.data.objects.new(camdata.name,camdata);studio.objects.link(cam)
cam.location=(4.5,2.1,2.6);target=Vector((0,-.03,1.5));cam.rotation_euler=(target-cam.location).to_track_quat('-Z','Y').to_euler()
camdata.type='ORTHO';scene.camera=cam
scene.render.engine='BLENDER_EEVEE';scene.render.resolution_x=1400;scene.render.resolution_y=1050;scene.render.resolution_percentage=100
# Fit every part of both boots; the cable is allowed to continue out of frame.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get();q=cam.rotation_euler.to_quaternion();projected=[]
for ob in scene.objects:
    if ob.type=='MESH' and not ob.name.startswith('Cable'):
        ev=ob.evaluated_get(dg)
        projected.extend(q.inverted()@(ev.matrix_world@v.co-target) for v in ev.data.vertices)
x0=min(p.x for p in projected);x1=max(p.x for p in projected);y0=min(p.y for p in projected);y1=max(p.y for p in projected)
target+=q@Vector(((x0+x1)/2,(y0+y1)/2,0));cam.location=target+q@Vector((0,0,5))
camdata.ortho_scale=max(x1-x0,(y1-y0)*scene.render.resolution_x/scene.render.resolution_y)*1.22
scene.render.image_settings.file_format='PNG';scene.render.film_transparent=False
scene.view_settings.view_transform='Standard';scene.view_settings.exposure=-.65
scene.render.filepath=os.path.join(OUT,'freerun-exo-inspection.png')
rig.hide_set(True)
for ob in studio.objects:ob.hide_set(True)
for area in bpy.context.screen.areas:
    if area.type=='VIEW_3D':
        area.spaces.active.region_3d.view_rotation=cam.rotation_euler.to_quaternion()
        area.spaces.active.region_3d.view_location=target
        area.spaces.active.region_3d.view_distance=camdata.ortho_scale*1.12
        area.spaces.active.region_3d.view_perspective='ORTHO'
        area.spaces.active.shading.type='MATERIAL'
        area.spaces.active.shading.studiolight_rotate_z=.45
        area.spaces.active.overlay.show_overlays=False
        area.spaces.active.clip_end=100
scene.unit_settings.system='METRIC'
bpy.ops.object.select_all(action='DESELECT')
body.select_set(True);bpy.context.view_layer.objects.active=body
bpy.context.view_layer.update()
# Self-contained native file; the source asset on disk remains unchanged.
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT,'freerun-exo.blend'),compress=True)
result={'output':OUT,'objects':len(scene.objects),'armor_meshes':len(armor.objects),'winch_outlet':list(start),'scene':scene.name}
