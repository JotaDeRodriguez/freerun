"""Round 4 — tensioned webbing, coaxial winch, coherent surface and textile language."""
import sys, importlib, bpy, math, ast, os
P=r'C:\Users\Juan\Documents\vscode_projects\freerun\tools'
if P not in sys.path:sys.path.insert(0,P)
import freerun_refine_utils as U;importlib.reload(U)
from freerun_refine_utils import *
from mathutils.bvhtree import BVHTree
C=coll('R4 · Surface language and textiles')
remove_prefix('R4 ')
body,bodyverts,bodytree=body_tree()

def bind(ob,bone):
    ob.vertex_groups.new(name=bone).add(list(range(len(ob.data.vertices))),1,'REPLACE');ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
    ar=ob.modifiers.new('Original source skeleton','ARMATURE');ar.object=rig

def rgb(hexcolor):
    vals=[int(hexcolor[i:i+2],16)/255 for i in (0,2,4)]
    return tuple(v/12.92 if v<.04045 else ((v+.055)/1.055)**2.4 for v in vals)

def setup_material(m,color,rough,metal):
    bs=m.node_tree.nodes.get('Principled BSDF');m.diffuse_color=(*rgb(color),1)
    bs.inputs['Base Color'].default_value=m.diffuse_color;bs.inputs['Roughness'].default_value=rough;bs.inputs['Metallic'].default_value=metal
    return bs
bs=setup_material(WHITE,'F7F9FC',.35,.04);bs.inputs['Coat Weight'].default_value=.3;bs.inputs['Coat Roughness'].default_value=.28
bs=setup_material(BLUE,'315CFF',.3,.6);bs.inputs['Anisotropic'].default_value=.3
setup_material(YELLOW,'FFE500',.75,0)
setup_material(NAVY,'17223B',.85,0)
setup_material(RUBBER,'1A1D24',.9,0)
setup_material(STEEL,'788796',.25,1)

# Real fine-scale shader relief; ceramic stays noise-free.
for material,scale,strength,distance in [(YELLOW,950,.2,.00023),(NAVY,1150,.16,.00017)]:
    nt=material.node_tree;bs=nt.nodes.get('Principled BSDF')
    coord=nt.nodes.new('ShaderNodeTexCoord')
    wave=nt.nodes.new('ShaderNodeTexWave');wave.wave_type='BANDS';wave.bands_direction='DIAGONAL';wave.inputs['Scale'].default_value=scale
    wave.inputs['Distortion'].default_value=.12 if material==YELLOW else .35
    bump=nt.nodes.new('ShaderNodeBump');bump.inputs['Strength'].default_value=strength;bump.inputs['Distance'].default_value=distance
    nt.links.new(coord.outputs['Generated'],wave.inputs['Vector']);nt.links.new(wave.outputs['Color'],bump.inputs['Height']);nt.links.new(bump.outputs['Normal'],bs.inputs['Normal'])

# Back yokes are broad rounded tools, without pointed wing tips or a separate white center shard.
remove_prefix('R3 L · swept back monocoque','R3 R · swept back monocoque','R3 · curved spine bridge')
for side,s in [('L',1),('R',-1)]:
    outline=[(.04,1.495),(.07,1.522),(.145,1.515),(.172,1.478),(.157,1.345),(.131,1.326),(.061,1.343),(.039,1.375)]
    def sample(p,s=s):
        x,z=p;return (s*x,.183+.012*cos((z-1.42)*pi/.3)-.22*x,z)
    projected_panel('R4 '+side+' · rounded scapular yoke',outline,sample,(0,1,0),WHITE,C,bone='DEF-spine.003',depth=.006)
    # One inset outline groove; no arbitrary panel scribbles.
    inset=[Vector((x,z)) for x,z in outline];center=sum(inset,Vector((0,0)))/len(inset)
    line=[sample(center.lerp(p,.79)) for p in rounded_outline(inset,.23,5)];line.append(line[0])
    tube('R4 '+side+' · yoke recessed perimeter',[(x,y+.004,z) for x,y,z in line],.00075,NAVY,C,'DEF-spine.003',sides=6)
bar('R4 · cobalt spinal bridge',(-.02,.185,1.42),(.02,.185,1.42),.037,.012,BLUE,C,'DEF-spine.003',(0,1,0),.005)

# Trim the caps to leave an outer load channel; retain a single straight taut strap span.
routes=ast.literal_eval(scene['R1 strap routes'])
for side,s in [('L',1),('R',-1)]:
    cap=bpy.data.objects['R3 '+side+' · formed deltoid cap'];ua='DEF-upper_arm.'+side;fa='DEF-forearm.'+side;foot='DEF-foot.'+side
    a=rig.data.bones[ua].head_local.copy();b=rig.data.bones[fa].head_local.copy();z=(b-a).normalized();front=Vector((0,-1,0));front=(front-z*front.dot(z)).normalized();u=z.cross(front)
    # Keep every vertex at its designed axial/radial location while narrowing the shoulder cap.
    if not cap.get('R4 trim applied',False):
        for v in cap.data.vertices:
            p=v.co-a;t=p.dot(z);rad=p-z*t;oldtheta=math.atan2(rad.dot(u),rad.dot(front));r=rad.length
            theta=oldtheta*(1.18/2.14);v.co=a+z*t+(u*sin(theta)+front*cos(theta))*r
        cap['R4 trim applied']=True
    cap.data.update()
    remove_prefix('R3 '+side+' · formed deltoid cap · distal seal','R3 '+side+' · clear shoulder arm webbing')
    route=routes[side];start=Vector(route['arm'][0]);guide=Vector(route['arm'][-4]);d=(guide-start).normalized()
    widthaxis=direction((1,0,0),'DEF-spine.003');widthaxis=(widthaxis-d*widthaxis.dot(d)).normalized();normal=widthaxis.cross(d).normalized()
    pts=[start.lerp(guide,i/16) for i in range(17)]
    # Roller wrap has a constant width direction and no folded corrective geometry.
    pts.extend(Vector(p) for p in route['arm'][-3:])
    webbing_strip('R4 '+side+' · taut flat shoulder webbing',pts,[normal]*len(pts),C,.036)
    # Casing centerline follows the tapered mounting spine exactly.
    remove_prefix('R1 '+side+' · formed D-section winch casing','R1 '+side+' · recessed drum band','R1 '+side+' · service hatch','R1 '+side+' · flush outlet bezel','R1 '+side+' · recessed cable bore','R1 '+side+' · service fastener')
    elbow=rig.data.bones[fa].head_local.copy();wrist=rig.data.bones['DEF-hand.'+side].head_local.copy();axis=(wrist-elbow).normalized()
    n=rig.data.bones['DEF-hand.'+side].matrix_local.to_3x3()@Vector((0,0,1));n=(n-axis*n.dot(axis)).normalized()
    if direction(n,fa).z>0:n=-n
    x=n.cross(axis).normalized()
    def fitted(p):
        hit,_,_,_=bodytree.ray_cast(p+n*.24,-n,.26);r=(hit-p).dot(n) if hit is not None else .042
        return p+n*(max(.025,min(.07,r))+.005)
    c0=fitted(elbow+axis*.035);c1=fitted(wrist-axis*.024);L=(c1-c0).length
    rings=[(0,.039,.022),(.018,.051,.033),(L*.63,.051,.033),(L-.016,.039,.026),(L,.031,.021)]
    vs=[]
    for t,w,h in rings:
        q=t/L;c=c0.lerp(c1,q)+n*(.019-.01*q)
        profile=[(-w/2,-h/2),(w/2,-h/2),(w/2,h*.05),(w*.38,h*.38),(w*.17,h/2),(-w*.17,h/2),(-w*.38,h*.38),(-w/2,h*.05)]
        vs.extend(c+x*u+n*v for u,v in profile)
    fs=[tuple(reversed(range(8))),tuple(32+i for i in range(8))]
    for j in range(4):
        for i in range(8):fs.append((j*8+i,j*8+(i+1)%8,(j+1)*8+(i+1)%8,(j+1)*8+i))
    mesh('R4 '+side+' · tapered coaxial winch housing',vs,fs,WHITE,C,fa,.0025)
    # Recessed cobalt spool service band with exactly three vent slots.
    p=c0.lerp(c1,.44)+n*.023
    bar('R4 '+side+' · spool service band',p-axis*.015,p+axis*.015,.053,.019,BLUE,C,fa,n,.003)
    for i in (-1,0,1):
        q=p+axis*i*.006+n*.011
        bar('R4 '+side+' · spool vent',q-x*.01,q+x*.01,.0025,.0015,NAVY,C,fa,n,.001)
    # Two saddle clamps merge the spine into the forearm cradle.
    for t in (.25,.7):
        center=elbow.lerp(wrist,t);hit,_,_,_=bodytree.ray_cast(center+n*.23,-n,.25);r=(hit-center).dot(n)+.008 if hit is not None else .053
        vs=[];N=32
        for q in (-.007,.007):
            for i in range(N+1):
                theta=-1.85+3.7*i/N;vs.append(center+axis*q+(n*cos(theta)+x*sin(theta))*r)
        fs=[(i,i+1,i+N+2,i+N+1) for i in range(N)]
        ob=mesh('R4 '+side+' · integrated winch saddle',vs,fs,BLUE,C,fa,smooth=True)
        so=ob.modifiers.new('Cobalt saddle wall','SOLIDIFY');so.thickness=.004
    # The hollow conical mouth, cable, and internal rollers share the same exact axis.
    T=rig.matrix_world@rig.pose.bones[fa].matrix@rig.data.bones[fa].matrix_local.inverted();inv=T.inverted()
    if side=='L':mouth=inv@Vector(scene['R1 cable outlet']);bore_axis=(inv.to_3x3()@Vector(scene['R1 cable direction'])).normalized()
    else:mouth=c1+axis*.018+n*.009;bore_axis=(axis+n*.13).normalized()
    nx=bore_axis.cross(n).normalized();ny=bore_axis.cross(nx).normalized();vs=[];N=48
    for t,ro in [(-.019,.016),(.008,.0105)]:
        for r in (ro,.006):
            vs.extend(mouth+bore_axis*t+r*(nx*cos(i*2*pi/N)+ny*sin(i*2*pi/N)) for i in range(N))
    fs=[]
    for i in range(N):
        j=(i+1)%N;fs.extend([(i,j,2*N+j,2*N+i),(N+i,3*N+i,3*N+j,N+j),(i,N+i,N+j,j),(2*N+i,2*N+j,3*N+j,3*N+i)])
    mesh('R4 '+side+' · hollow coaxial outlet nose',vs,fs,WHITE,C,fa,.001,True)
    torus('R4 '+side+' · dark outlet lip',mouth+bore_axis*.007,bore_axis,.0076,.0017,NAVY,C,fa)
    for sign in (-1,1):cyl('R4 '+side+' · cable feed roller',mouth-bore_axis*.003+nx*sign*.009,.0048,.012,ny,NAVY,C,fa,24,.0005)
    if side=='L':
        scene['Final cable mouth world']=list(T@(mouth+bore_axis*.008));scene['Final cable axis world']=list((T.to_3x3()@bore_axis).normalized())
    # A single small yellow direction chevron, visible on the service casing.
    c=c0.lerp(c1,.72)+n*.031
    tube('R4 '+side+' · winch yellow chevron',[c-axis*.006-x*.005,c+axis*.002,c-axis*.006+x*.005],.0012,YELLOW,C,fa)
    # No separate castle-like tread blocks: recessed low rubber bars stay inside the outsole.
    remove_prefix('R1 '+side+' · bonded traction chevron')
    for yi in (-.126,-.075,-.021,.034,.087):
        box('R4 '+side+' · integral outsole tread',(s*.135,yi,-.019),(.082,.022,.008),RUBBER,C,foot,.003)
    plate=bpy.data.objects['R1 '+side+' · embedded sole plate']
    if not plate.get('R4 inset applied',False):
        for v in plate.data.vertices:v.co.x=s*.135+(v.co.x-s*.135)*.79
        plate['R4 inset applied']=True
    plate.data.update()
    # Two restrained instep straps make the full boot profile readable.
    for yi,zz in [(-.032,.121),(.032,.15)]:
        points=[(s*.135-.047,yi,zz-.025),(s*.135-.03,yi,zz),(s*.135+.03,yi,zz),(s*.135+.047,yi,zz-.025)]
        tube('R4 '+side+' · boot instep strap',points,.004,DARK,C,foot,sides=8)
    # One cobalt index tick per knee boss.
    knee=rig.data.bones['DEF-shin.'+side].head_local.copy()+Vector((s*.099,0,0))
    bar('R4 '+side+' · knee index tick',knee+Vector((0,-.004,.012)),knee+Vector((0,-.004,.02)),.002,.0015,BLUE,C,'DEF-shin.'+side,(s,0,0),.0004)

# Uniform wall thickness, not open single-sided paper.
for ob in scene.objects:
    if ob.name.startswith('R3 ') and 'formed' in ob.name or ob.name.startswith('R3 ') and 'patella' in ob.name:
        for m in ob.modifiers:
            if m.type=='SOLIDIFY':m.thickness=.004;m.offset=0

# The intended four grooves use the existing tooling grid, seated 0.8 mm into the surface.
for side in ('L','R'):
    for label,row,colidx in [('forearm',10,None),('thigh',None,24),('shin',2,None)]:
        ob=bpy.data.objects['R3 '+side+' · formed '+label+' shell'];bone=ob.vertex_groups[0].name
        a=rig.data.bones[bone].head_local.copy();z=(rig.data.bones[bone].tail_local-a).normalized()
        ids=[row*49+i for i in range(7,42)] if row is not None else [j*49+colidx for j in range(3,10)]
        pts=[]
        for i in ids:
            p=ob.data.vertices[i].co.copy();rad=p-a-z*(p-a).dot(z)
            if rad.length:p+=rad.normalized()*.0022
            pts.append(p)
        tube('R4 '+side+' · '+label+' tooling groove',pts,.00075,NAVY,C,bone,sides=6)

# Flatlock construction seams are projected onto the evaluated textile, independent of hard shells.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get();ev=body.evaluated_get(dg)
posed=BVHTree.FromPolygons([ev.matrix_world@v.co for v in ev.data.vertices],[list(p.vertices) for p in ev.data.polygons])
def seam_on_garment(name,restpoints,bones):
    samples=[]
    for i in range(len(restpoints)-1):
        for j in range(10):
            t=j/10;p=Vector(restpoints[i]).lerp(Vector(restpoints[i+1]),t);wp=point(p,bones[min(i,len(bones)-1)])
            hit,n,idx,d=posed.find_nearest(wp)
            if hit is not None:samples.append(hit+n*.0017)
    for offset in (-.0012,.0012):
        tube(name+' · flatlock',[(p.x+offset,p.y,p.z) for p in samples],.0006,SEAM,C,sides=6)
for side,s in [('L',1),('R',-1)]:
    seam_on_garment('R4 '+side+' · raglan seam',[(s*.055,.08,1.577),(s*.121,.097,1.523),(s*.168,.067,1.453),(s*.171,.018,1.367)],['DEF-spine.003']*3)
    seam_on_garment('R4 '+side+' · torso side seam',[(s*.171,.018,1.367),(s*.148,.008,1.23),(s*.148,.018,1.098),(s*.161,.023,1.025)],['DEF-spine.002','DEF-spine.001','DEF-spine'])
    seam_on_garment('R4 '+side+' · rear thigh seam',[(s*.124,.114,.9),(s*.123,.124,.77),(s*.127,.109,.62)],['DEF-thigh.'+side]*2)
seam_on_garment('R4 · center back zip',[(0,.108,1.584),(0,.169,1.5),(0,.157,1.4),(0,.143,1.3)],['DEF-spine.003']*3)

# Small part number, converted to real mesh for portable inspection.
font=bpy.data.fonts.load(r'C:\Windows\Fonts\bahnschrift.ttf',check_existing=True)
for side,s in [('L',1),('R',-1)]:
    curve=bpy.data.curves.new('Part number','FONT');curve.body='FR / 01-'+side;curve.font=font;curve.size=.0065;curve.align_x='CENTER';curve.extrude=.00005
    ob=bpy.data.objects.new('R4 '+side+' · yoke part number',curve);C.objects.link(ob);ob.location=(s*.103,.178,1.38);ob.rotation_euler=(pi/2,0,pi)
    ob.data.materials.append(NAVY)
    bpy.ops.object.select_all(action='DESELECT');ob.select_set(True);bpy.context.view_layer.objects.active=ob;bpy.ops.object.convert(target='MESH')
    ob=bpy.context.object;bpy.ops.object.transform_apply(location=True,rotation=True,scale=True);bind(ob,'DEF-spine.003')

# Controlled lighting reveals white curvature and keeps the original palette as shader base colors.
scene.view_settings.view_transform='AgX'
try:scene.view_settings.look='AgX - Medium High Contrast'
except (TypeError,ValueError):pass
scene.view_settings.exposure=-.3
scene.world.node_tree.nodes['Background'].inputs[1].default_value=.15
for ob in scene.objects:
    if ob.type=='LIGHT':
        if ob.name.startswith('Key'):ob.data.energy=430;ob.data.size=3.5
        elif ob.name.startswith('Fill'):ob.data.energy=140;ob.data.size=3.0
        elif ob.name.startswith('Rim'):ob.data.energy=600;ob.data.size=2.8

# Updated macro looks directly into the nose rather than hiding it behind the cuff.
main=scene.camera;folder=os.path.join(OUT,'rounds','round-4');os.makedirs(folder,exist_ok=True)
macro=bpy.data.objects.get('Winch and shoulder inspection');q=Vector(scene['Final cable mouth world']);ax=Vector(scene['Final cable axis world'])
macro.location=q+ax*.8+Vector((.65,.05,-.13));macro.rotation_euler=(q+Vector((0,.1,-.04))-macro.location).to_track_quat('-Z','Y').to_euler();macro.data.ortho_scale=.64
scene.camera=macro;scene.render.filepath=os.path.join(folder,'winch-detail.png');bpy.ops.render.render(write_still=True)
front=bpy.data.objects.get('Front and far boot inspection');scene.camera=front;scene.render.filepath=os.path.join(folder,'front-detail.png');bpy.ops.render.render(write_still=True)
scene.camera=main
scene['R4 design notes']='Body-fitted garment and clean tooled shells; tensioned shoulder webbing; housing and cable bore share a single centerline; minimal grooves and markings.'
result={'round':4,'render':save_render(4),'cable_mouth':scene['Final cable mouth world'].to_list(),'changes':['Coaxial hollow outlet with internal feed rollers','Straight shoulder load spans','Rounded yokes and restrained tooling grooves','Flatlock suit seams and fine textile relief','Material and light hierarchy; no clipped white']}
