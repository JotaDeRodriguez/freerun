"""Round 5 — final art-direction corrections and measured inspection audit."""
import sys, importlib, bpy, math, json, os, ast
P=r'C:\Users\Juan\Documents\vscode_projects\freerun\tools'
if P not in sys.path:sys.path.insert(0,P)
import freerun_refine_utils as U;importlib.reload(U)
from freerun_refine_utils import *
from mathutils.bvhtree import BVHTree
C=coll('R5 · Final inspection finish')
remove_prefix('R5 ')
body=bpy.data.objects['Body_Geo']

def transform_for(bone):return rig.matrix_world@rig.pose.bones[bone].matrix@rig.data.bones[bone].matrix_local.inverted()
def bind(ob,bone):
    ob.vertex_groups.new(name=bone).add(list(range(len(ob.data.vertices))),1,'REPLACE');ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
    m=ob.modifiers.new('Original source skeleton','ARMATURE');m.object=rig

# Plantarflex and turn the tucked foot out so the toe no longer points into its own thigh.
old=transform_for('DEF-foot.R');pb=rig.pose.bones['foot_fk.R'];m=pb.matrix.copy();current=m.to_3x3()@Vector((0,1,0));target=Vector((-.45,-.75,-.48)).normalized()
rotation=current.rotation_difference(target);m=rotation.to_matrix().to_4x4()@m;m.translation=pb.head;pb.matrix=m
bpy.context.view_layer.update();delta=transform_for('DEF-foot.R')@old.inverted()
for ob in scene.objects:
    if ob.type!='MESH' or ob.parent:continue
    if ob.name.startswith('R3 R · ankle D-ring') or any(ob.name.startswith('R3 R · '+name+' box X') for name in ['ankle','sole outer','sole inner']):
        for v in ob.data.vertices:v.co=delta@v.co
        ob.data.update()
    elif ob.name.startswith('R3 R · kept leg-to-sole webbing'):
        cutoff=22 if ob.name=='R3 R · kept leg-to-sole webbing' else 11*6
        for v in ob.data.vertices:
            if v.index>=cutoff:v.co=delta@v.co
        ob.data.update()

# Remove the forearm shell's unnecessary under-case return lip and the cap's proximal fin.
for side in ('L','R'):
    cap=bpy.data.objects['R3 '+side+' · formed deltoid cap'];ua='DEF-upper_arm.'+side;fa='DEF-forearm.'+side
    a=rig.data.bones[ua].head_local.copy();b=rig.data.bones[fa].head_local.copy();axis=(b-a).normalized()
    if not cap.get('Final proximal trim',False):
        for v in cap.data.vertices:
            t=(v.co-a).dot(axis);v.co+=axis*(.012*(1-min(1,t/((b-a).length*.45))))
        cap['Final proximal trim']=True;cap.data.update()
    ob=bpy.data.objects['R3 '+side+' · formed forearm shell'];a=b.copy();b=rig.data.bones['DEF-hand.'+side].head_local.copy();z=(b-a).normalized();front=Vector((0,-1,0));front=(front-z*front.dot(z)).normalized();u=z.cross(front)
    if not ob.get('Final underside trim',False):
        for v in ob.data.vertices:
            p=v.co-a;t=p.dot(z);rad=p-z*t;theta=math.atan2(rad.dot(u),rad.dot(front));r=rad.length
            v.co=a+z*t+(u*sin(theta*1.72/2.05)+front*cos(theta*1.72/2.05))*r
        ob['Final underside trim']=True;ob.data.update()
    remove_prefix('R3 '+side+' · formed forearm shell · distal seal')

# Fit the remaining hard shells with a smooth outward corrective field.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get();ev=body.evaluated_get(dg)
bt=BVHTree.FromPolygons([ev.matrix_world@v.co for v in ev.data.vertices],[list(p.vertices) for p in ev.data.polygons])
for side in ('L','R'):
    for label in ['formed pectoral','formed thigh shell','formed shin shell']:
        if side=='R' and label=='formed shin shell':continue
        ob=bpy.data.objects['R3 '+side+' · '+label];T=transform_for(ob.vertex_groups[0].name);inv=T.inverted();points=[T@v.co for v in ob.data.vertices];adj=[set() for _ in points]
        for e in ob.data.edges:
            i,j=e.vertices;adj[i].add(j);adj[j].add(i)
        for iteration in range(9):
            offsets=[]
            for p in points:
                hit,n,idx,d=bt.find_nearest(p);signed=(p-hit).dot(n);offsets.append(n*max(0,.009-signed) if d<.085 else Vector((0,0,0)))
            for _ in range(4):offsets=[v*.55+sum((offsets[j] for j in adj[i]),Vector((0,0,0)))*(.45/max(1,len(adj[i]))) for i,v in enumerate(offsets)]
            points=[p+d for p,d in zip(points,offsets)]
        for v,p in zip(ob.data.vertices,points):v.co=inv@p
        ob.data.update()

# The tucked shin uses the measured radial envelope of its own skin weights.
# This avoids projecting a bent leg onto a neighboring body region.
remove_prefix('R3 R · formed shin shell','R4 R · shin tooling groove')
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get();ev=body.evaluated_get(dg)
bone='DEF-shin.R';T=transform_for(bone);inv=T.inverted();a=rig.data.bones[bone].head_local.copy();b=rig.data.bones['DEF-foot.R'].head_local.copy();z=(b-a).normalized();L=(b-a).length
front=Vector((0,-1,0));front=(front-z*front.dot(z)).normalized();u=z.cross(front)
groupids={body.vertex_groups[n].index for n in ['DEF-shin.R','DEF-shin.R.001']};samples=[]
for v in ev.data.vertices:
    if sum(g.weight for g in v.groups if g.group in groupids)<.5:continue
    p=inv@(ev.matrix_world@v.co);t=(p-a).dot(z)/L;radius=(p-a-z*(p-a).dot(z)).length
    if -.05<t<1.05 and radius<.16:samples.append((t,radius))
vs=[];NX=48;NY=16
for j in range(NY+1):
    q=j/NY
    for i in range(NX+1):
        theta=-1.52+3.04*i/NX;start=.18+.035*(abs(theta)/1.52)**2;end=.82-.065*(abs(theta)/1.52)**2;t=start*(1-q)+end*q
        around=[r for tt,r in samples if abs(tt-t)<.09];radius=(max(around) if around else .067)+.012
        vs.append(a.lerp(b,t)+(u*sin(theta)+front*cos(theta))*radius)
fs=[]
for j in range(NY):
    for i in range(NX):k=j*(NX+1)+i;fs.append((k,k+1,k+NX+2,k+NX+1))
ob=mesh('R5 R · fitted tucked shin shell',vs,fs,WHITE,C,smooth=True)
so=ob.modifiers.new('Uniform 4 mm ceramic shell','SOLIDIFY');so.thickness=.004;so.offset=0
be=ob.modifiers.new('Rounded tooling edge','BEVEL');be.width=.0015;be.segments=3;bind(ob,bone)
tube('R5 R · shin tooling groove',[vs[3*(NX+1)+i] for i in range(8,41)],.00075,NAVY,C,bone,sides=6)

# Close the exposed mounting cage and provide a defined proximal webbing exit slot.
_,_,tree=body_tree();routes=ast.literal_eval(scene['R1 strap routes'])
for side,s in [('L',1),('R',-1)]:
    fa='DEF-forearm.'+side;a=rig.data.bones[fa].head_local.copy();b=rig.data.bones['DEF-hand.'+side].head_local.copy();z=(b-a).normalized()
    n=rig.data.bones['DEF-hand.'+side].matrix_local.to_3x3()@Vector((0,0,1));n=(n-z*n.dot(z)).normalized()
    if direction(n,fa).z>0:n=-n
    x=n.cross(z).normalized();out=x if x.x*s>0 else -x
    c0=a+z*.035;c1=b-z*.024
    corners=[c0+out*.047+n*.006,c1+out*.047+n*.004,c1+out*.047+n*.057,c1-z*.02+out*.047+n*.072,c0+z*.012+out*.047+n*.075,c0+out*.047+n*.062]
    cover=panel('R5 '+side+' · enclosed winch side cover',corners,out,.004,BLUE,C,None,.002)
    slot=c0+z*.022+out*.047+n*.04
    # A true hole in the new cover, not an opaque painted rectangle.
    basis=Matrix((out,n,z)).transposed()
    cutter=box('R5 temporary strap slot',slot,(.024,.045,.009),None,C,basis=basis,bevel=.001)
    bpy.ops.object.select_all(action='DESELECT');cover.select_set(True);bpy.context.view_layer.objects.active=cover
    mod=cover.modifiers.new('Proximal strap exit','BOOLEAN');mod.operation='DIFFERENCE';mod.solver='EXACT';mod.object=cutter
    bpy.ops.object.modifier_apply(modifier=mod.name);bpy.data.objects.remove(cutter,do_unlink=True);bind(cover,fa)
    remove_prefix('R4 '+side+' · spool vent','R1 '+side+' · strap channel lip','R1 '+side+' · spine anchor roller','R3 '+side+' · winch box X','R4 '+side+' · taut flat shoulder webbing')
    for k in (-1,0,1):
        center=c0.lerp(c1,.46)+out*.050+n*(.037+k*.006)
        bar('R5 '+side+' · enclosed spool vent',center-z*.01,center+z*.01,.0025,.0015,NAVY,C,fa,out,.001)
    # A straight, loaded full-width band enters the new slot and terminates on the spine.
    start=point(slot-out*.002,fa);guide=Vector(routes[side]['arm'][-4]);d=(guide-start).normalized();w=direction((1,0,0),'DEF-spine.003');w=(w-d*w.dot(d)).normalized();normal=w.cross(d).normalized()
    pts=[start.lerp(guide,i/20) for i in range(21)]+[Vector(p) for p in routes[side]['arm'][-3:]]
    webbing_strip('R5 '+side+' · loaded shoulder webbing',pts,[normal]*len(pts),C,.036)
    c=start+d*.035;corners=[c-w*.013-d*.018,c+w*.013-d*.018,c+w*.013+d*.018,c-w*.013+d*.018]
    paths=[corners+[corners[0]],[corners[0],corners[2]],[corners[1],corners[3]]]
    for j,path in enumerate(paths):tube('R5 '+side+' · spine anchor box X '+str(j),[p+normal*.002 for p in path],.0005,DARK,C,sides=5)
    bar('R5 '+side+' · captured spine anchor pin',slot-n*.022,slot+n*.022,.006,.007,STEEL,C,fa,out,.001)

# A matte yellow weave keeps signal yellow distinct from ceramic in the hero view.
bs=YELLOW.node_tree.nodes.get('Principled BSDF');bs.inputs['Specular IOR Level'].default_value=.25;bs.inputs['Roughness'].default_value=.8
bs.inputs['Emission Color'].default_value=YELLOW.diffuse_color;bs.inputs['Emission Strength'].default_value=.035
try:scene.view_settings.look='AgX - Punchy'
except (TypeError,ValueError):pass
scene.view_settings.exposure=-.12

# Quantitative checks on the final inspection pose.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get()
def tree_for(ob):
    ev=ob.evaluated_get(dg);return BVHTree.FromPolygons([ev.matrix_world@v.co for v in ev.data.vertices],[list(p.vertices) for p in ev.data.polygons])
bt=tree_for(body);audit={'rounds_completed':5,'reviewer':'Claude Code','cable':{},'shoulder_surface_clearance_m':{},'body_shell_intersection_faces':{},'helmet_forearm_intersection_faces':{},'intentional_contacts':['Saddles seat on forearm cradles','Webbing contacts its rollers and keepers','Hinge links meet pivot bosses','Foot webbing wraps into the recessed under-sole plate']}
head=tree_for(bpy.data.objects['R2 · tooled helmet impact shell'])
for side in ('L','R'):
    cap=tree_for(bpy.data.objects['R3 '+side+' · formed deltoid cap']);strip=bpy.data.objects['R5 '+side+' · loaded shoulder webbing'];distances=[]
    for f in strip.data.polygons:
        ps=[strip.data.vertices[i].co for i in f.vertices]
        for i in range(9):
            for j in range(7):
                p=ps[0].lerp(ps[3],i/8).lerp(ps[1].lerp(ps[2],i/8),j/6);distances.append(cap.find_nearest(p)[3])
    audit['shoulder_surface_clearance_m'][side]=min(distances)
    for label in ['formed pectoral','formed thigh shell','formed shin shell']:
        name='R3 '+side+' · '+label
        if name not in bpy.data.objects:name='R5 R · fitted tucked shin shell'
        audit['body_shell_intersection_faces'][name]=len(bt.overlap(tree_for(bpy.data.objects[name])))
    audit['helmet_forearm_intersection_faces'][side]=len(head.overlap(tree_for(bpy.data.objects['R3 '+side+' · formed forearm shell'])))
ev=body.evaluated_get(dg);verts=[ev.matrix_world@v.co for v in ev.data.vertices]
line_start=Vector(scene['R1 cable outlet']);axis=Vector(scene['R1 cable direction']).normalized();mouth=Vector(scene['Final cable mouth world']);bore_axis=Vector(scene['Final cable axis world']).normalized()
audit['cable']['axis_error_degrees']=math.degrees(axis.angle(bore_axis));audit['cable']['axis_lateral_error_m']=(mouth-line_start-axis*(mouth-line_start).dot(axis)).length
for side in ('L','R'):
    groupids={g.index for g in body.vertex_groups if g.name.endswith('.'+side) and any(p in g.name for p in ['DEF-hand','DEF-f_','DEF-thumb','DEF-palm'])}
    selected={v.index for v in ev.data.vertices if sum(g.weight for g in v.groups if g.group in groupids)>.35}
    faces=[list(p.vertices) for p in ev.data.polygons if all(i in selected for i in p.vertices)]
    gt=BVHTree.FromPolygons(verts,faces)
    audit['cable']['glove_'+side+'_surface_gap_m']=min(gt.find_nearest(line_start+axis*(i/1200*.45))[3] for i in range(1201))-.0035
audit['temporary_orphan_objects']=[ob.name for ob in scene.objects if 'temporary' in ob.name.lower()]
scene['Final inspection audit']=json.dumps(audit)
folder=os.path.join(OUT,'rounds','round-5');os.makedirs(folder,exist_ok=True)
with open(os.path.join(OUT,'refinement-audit.json'),'w',encoding='utf-8') as f:json.dump(audit,f,indent=2)
# Main camera fits every boot and helmet vertex, with useful breathing room.
main=scene.camera;q=main.rotation_euler.to_quaternion();target=Vector((0,-.03,1.5));points=[]
for ob in scene.objects:
    if ob.type=='MESH' and not ob.name.startswith('R1 · cable') and not ob.name.startswith('R1 · taut winch cable'):
        evob=ob.evaluated_get(dg);points.extend(q.inverted()@(evob.matrix_world@v.co-target) for v in evob.data.vertices)
x0=min(p.x for p in points);x1=max(p.x for p in points);y0=min(p.y for p in points);y1=max(p.y for p in points)
target+=q@Vector(((x0+x1)/2,(y0+y1)/2,0));main.location=target+q@Vector((0,0,5));main.data.ortho_scale=max(x1-x0,(y1-y0)*scene.render.resolution_x/scene.render.resolution_y)*1.18
for name,file in [('Winch and shoulder inspection','winch-detail.png'),('Front and far boot inspection','front-detail.png')]:
    scene.camera=bpy.data.objects[name];scene.render.filepath=os.path.join(folder,file);bpy.ops.render.render(write_still=True)
scene.camera=main
for area in bpy.context.screen.areas:
    if area.type=='VIEW_3D':
        area.spaces.active.region_3d.view_rotation=q;area.spaces.active.region_3d.view_location=target;area.spaces.active.region_3d.view_distance=main.data.ortho_scale*1.05
        area.spaces.active.shading.type='MATERIAL';area.spaces.active.overlay.show_overlays=False
result={'round':5,'render':save_render(5),'audit':audit}
