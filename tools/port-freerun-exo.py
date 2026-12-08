"""Build the animated game asset from the refined concept and existing UE5 rig.

Run with Blender in background:
blender --background art/freerun-exo/freerun-exo.blend --python tools/port-freerun-exo.py
The inspection .blend and original malebase.glb are never overwritten.
"""
import bpy, math, os, json, struct, re, warnings
from collections import defaultdict
from mathutils import Vector, Matrix, Quaternion
from mathutils.bvhtree import BVHTree
warnings.filterwarnings('ignore',category=DeprecationWarning,message="'Material.use_nodes'.*")

ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT=os.path.join(ROOT,'public','models','freerun-exo.glb')
REPORT=os.path.join(ROOT,'tmp-test','exo-port-report.json')
os.makedirs(os.path.dirname(REPORT),exist_ok=True)
source=bpy.context.scene
source_rig=bpy.data.objects['rig']
source_body=bpy.data.objects['Body_Geo']
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get()
body=source_body.evaluated_get(dg)
body_verts=[body.matrix_world@v.co for v in body.data.vertices]
body_tree=BVHTree.FromPolygons(body_verts,[list(p.vertices) for p in body.data.polygons])
source_transforms={b.name:source_rig.matrix_world@source_rig.pose.bones[b.name].matrix@b.matrix_local.inverted() for b in source_rig.data.bones if b.use_deform}

def game_bone(name):
    spine={'DEF-spine':'pelvis','DEF-spine.001':'spine_01','DEF-spine.002':'spine_02','DEF-spine.003':'spine_03','DEF-spine.004':'neck_01','DEF-spine.005':'neck_01','DEF-spine.006':'head'}
    if name in spine:return spine[name]
    m=re.match(r'DEF-(shoulder|upper_arm|forearm|hand|thigh|shin|foot|toe|pelvis)\.([LR])(?:\.001)?$',name)
    if m:return {'shoulder':'clavicle','upper_arm':'upperarm','forearm':'lowerarm','hand':'hand','thigh':'thigh','shin':'calf','foot':'foot','toe':'ball','pelvis':'pelvis'}[m[1]]+('' if m[1]=='pelvis' else '_'+m[2].lower())
    m=re.match(r'DEF-(?:f_)?(index|middle|ring|pinky|thumb)\.(\d+)\.([LR])$',name)
    if m:return m[1]+'_'+m[2]+'_'+m[3].lower()
    if name.startswith('DEF-'):return 'head'
    raise ValueError('Unmapped bone '+name)

def nearest_weights(p):
    hit,n,idx,d=body_tree.find_nearest(p)
    if idx is None:return [('DEF-spine.003',1.0)]
    weights=defaultdict(float)
    for vi in body.data.polygons[idx].vertices:
        factor=1/max(.0003,(body_verts[vi]-p).length)**2
        for g in body.data.vertices[vi].groups:
            name=source_body.vertex_groups[g.group].name
            if name in source_transforms:weights[name]+=factor*g.weight
    selected=sorted(weights.items(),key=lambda x:-x[1])[:4];total=sum(w for _,w in selected)
    return [(n,w/total) for n,w in selected] if total else [('DEF-spine.003',1.0)]

def owner(name):
    m=re.match(r'R\d ([LR]) · ',name)
    if not m:return None
    side=m[1]
    if 'box X' in name:
        if any(s in name for s in ['ankle','sole']):return 'DEF-foot.'+side
        if 'hip' in name:return 'DEF-spine'
        if 'shoulder' in name:return 'DEF-spine.003'
        return 'DEF-forearm.'+side
    if 'ankle D-ring' in name:return 'DEF-foot.'+side
    if 'hip cam' in name or 'cam barrel' in name or 'cam pin' in name or 'cam lever' in name:return 'DEF-spine'
    if 'thigh keeper' in name:return 'DEF-thigh.'+side
    if 'shin keeper' in name:return 'DEF-shin.'+side
    return None

def omit(name):
    low=name.lower()
    return name==source_body.name or any(w in low for w in ['webbing','selvedge','woven edge','taut winch cable','cable braid','temporary'])

# Capture the evaluated tooling detail, then remove the display pose per vertex.
# Merge by material: hundreds of editable detail objects become a small set of draws.
buckets={};materials={};objects=0
for ob in list(source.objects):
    if ob.type!='MESH' or ob.hide_render or omit(ob.name):continue
    ev=ob.evaluated_get(dg);me=ev.to_mesh(preserve_all_data_layers=True,depsgraph=dg)
    me.calc_loop_triangles()
    if not len(me.vertices):ev.to_mesh_clear();continue
    group_names={g.index:g.name for g in ob.vertex_groups}
    rigid=owner(ob.name)
    cached={};rest=[];skin=[];normal_matrices=[]
    for v in me.vertices:
        wp=ev.matrix_world@v.co
        weights=[(group_names[g.group],g.weight) for g in v.groups if g.group in group_names and group_names[g.group] in source_transforms and g.weight>.0001]
        if not weights:weights=[(rigid,1.0)] if rigid else nearest_weights(wp)
        total=sum(w for _,w in weights);weights=[(n,w/total) for n,w in weights]
        key=tuple((n,round(w,6)) for n,w in weights)
        if key not in cached:
            transform=Matrix([[sum(source_transforms[n][i][j]*w for n,w in weights) for j in range(4)] for i in range(4)])
            cached[key]=(transform.inverted_safe(),transform.to_3x3().transposed())
        inv,norm=cached[key];rest.append(inv@wp)
        mapped=defaultdict(float)
        for n,w in weights:mapped[game_bone(n)]+=w
        # Let the back rails follow the existing spine bends and the boot forefoot
        # follow the game's toe-off joint; rigid details retain their own bone.
        if 'monolithic swept load spar' in ob.name:
            zz=rest[-1].z;levels=[(.99,'pelvis'),(1.10,'spine_01'),(1.23,'spine_02'),(1.40,'spine_03')]
            if zz<=levels[0][0]:mapped={levels[0][1]:1.0}
            elif zz>=levels[-1][0]:mapped={levels[-1][1]:1.0}
            else:
                for lo,hi in zip(levels[:-1],levels[1:]):
                    if lo[0]<=zz<=hi[0]:q=(zz-lo[0])/(hi[0]-lo[0]);mapped={lo[1]:1-q,hi[1]:q};break
        if len(mapped)==1 and next(iter(mapped)).startswith('foot_') and rest[-1].z<.18:
            foot=next(iter(mapped));q=max(0,min(1,(-rest[-1].y-.045)/.07));mapped={foot:1-q,'ball_'+foot[-1]:q}
        top=sorted(mapped.items(),key=lambda x:-x[1])[:4];total=sum(w for _,w in top)
        skin.append([(n,w/total) for n,w in top]);normal_matrices.append(norm@ev.matrix_world.to_3x3().inverted_safe().transposed())
    # Split vertices at normal seams while retaining original bevel normals.
    for tri in me.loop_triangles:
        mat=me.materials[me.polygons[tri.polygon_index].material_index] if me.materials else None
        if mat is None:continue
        key=mat.name.split('.')[0];materials[key]=mat
        bucket=buckets.setdefault(key,{'v':[],'f':[],'n':[],'w':[],'lookup':{}})
        inds=[]
        for loopindex in tri.loops:
            vi=me.loops[loopindex].vertex_index;vertex_key=(objects,vi)
            if vertex_key not in bucket['lookup']:
                bucket['lookup'][vertex_key]=len(bucket['v']);bucket['v'].append(rest[vi]);bucket['w'].append(skin[vi])
            inds.append(bucket['lookup'][vertex_key])
            bucket['n'].append((normal_matrices[vi]@me.corner_normals[loopindex].vector).normalized())
        bucket['f'].append(tuple(inds))
    objects+=1;ev.to_mesh_clear()

# Keep the exact existing game skeleton and body skin, so all current animators still work.
game=bpy.data.scenes.new('FreeRun EXO · Game rig')
bpy.context.window.scene=game
bpy.ops.import_scene.gltf(filepath=os.path.join(ROOT,'public','models','malebase.glb'))
bpy.context.view_layer.update()
rig=next(o for o in game.objects if o.type=='ARMATURE')
game_body=next(o for o in game.objects if o.type=='MESH' and o.name.startswith('Body_Geo'))
for ob in list(game.objects):
    if ob not in (rig,game_body):bpy.data.objects.remove(ob,do_unlink=True)
rig.data.pose_position='REST'

def portable_material(source):
    m=bpy.data.materials.new('FreeRun '+source.name.split('.')[0]);m.use_nodes=True;m.diffuse_color=source.diffuse_color
    dst=m.node_tree.nodes.get('Principled BSDF');src=source.node_tree.nodes.get('Principled BSDF')
    # Merged hard-surface geometry has no UV tangent frame. Keep the portable
    # anodized finish isotropic so WebGL does not evaluate an undefined tangent.
    for n in ['Base Color','Metallic','Roughness','Coat Weight','Coat Roughness','Specular IOR Level','Emission Color','Emission Strength']:
        if src and n in src.inputs and n in dst.inputs:dst.inputs[n].default_value=src.inputs[n].default_value
    return m
portable={k:portable_material(m) for k,m in materials.items()}
navy_source=source_body.data.materials[0]
navy=portable_material(navy_source)
game_body.data.materials.clear();game_body.data.materials.append(navy)
for p in game_body.data.polygons:p.material_index=0;p.use_smooth=True
covered=game_body.vertex_groups.new(name='Under helmet and reinforced boots')
vs=[game_body.matrix_world@v.co for v in game_body.data.vertices]
covered.add([v.index for v,p in zip(game_body.data.vertices,vs) if p.z>1.601 or p.z<.133],1,'REPLACE')
mask=game_body.modifiers.new('Hidden interior skin','MASK');mask.vertex_group=covered.name;mask.invert_vertex_group=True
relax=game_body.vertex_groups.new(name='Technical suit relaxation')
relax.add([v.index for v,p in zip(game_body.data.vertices,vs) if .64<p.z<1.53 and abs(p.x)<.245],1,'REPLACE')
sm=game_body.modifiers.new('Clothed anatomy','SMOOTH');sm.factor=.65;sm.iterations=5;sm.vertex_group=relax.name
game_body.modifiers.move(list(game_body.modifiers).index(sm),0)
if game_body.parent!=rig:
    matrix=game_body.matrix_world.copy();game_body.parent=rig;game_body.matrix_world=matrix
game_body.name='FreeRun_Undersuit'

for key,b in buckets.items():
    me=bpy.data.meshes.new('Exo '+key);me.from_pydata(b['v'],[],b['f']);me.validate(clean_customdata=False);me.update()
    ob=bpy.data.objects.new('Exo '+key,me);game.collection.objects.link(ob);me.materials.append(portable[key])
    for p in me.polygons:p.use_smooth=True
    if len(me.loops)==len(b['n']):me.normals_split_custom_set(b['n'])
    group_names={name for w in b['w'] for name,_ in w}
    for name in sorted(group_names):
        if name not in rig.data.bones:raise ValueError('Game rig missing '+name)
        vg=ob.vertex_groups.new(name=name)
        for i,weights in enumerate(b['w']):
            for n,w in weights:
                if n==name:vg.add([i],w,'REPLACE')
    ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
    mod=ob.modifiers.new('UE5 gameplay rig','ARMATURE');mod.object=rig

# Raise the skeleton/geometry together to put the reinforced sole on the floor.
SOLE=.027
rig.location.z+=SOLE
rig['freeRunExo']=1
game['freeRunExo']=1
bpy.context.view_layer.update()
selected=[rig,game_body]+[o for o in game.objects if o.type=='MESH' and o.name.startswith('Exo ')]
bpy.ops.object.select_all(action='DESELECT')
for ob in selected:ob.hide_set(False);ob.select_set(True)
bpy.context.view_layer.objects.active=rig
bpy.ops.export_scene.gltf(filepath=OUT,export_format='GLB',use_selection=True,use_active_scene=True,export_animations=False,export_morph=False,export_skins=True,export_apply=True,export_extras=True,export_cameras=False,export_lights=False,export_vertex_color='NONE')

# Bone-local attachment nodes make the cable and webbing follow the animation, not the concept pose.
spec=[]
def socket(name,bone,p,normal=(1,0,0)):
    p=Vector(p)+Vector((0,0,SOLE));n=Vector(normal).normalized();up=Vector((0,0,1));right=up.cross(n)
    if right.length<.05:right=Vector((1,0,0))
    right.normalize();up=n.cross(right).normalized()
    # Blender Z-up to glTF Y-up, +Z forward.
    C=Matrix(((1,0,0),(0,0,1),(0,-1,0)))
    m=(C@Matrix((right,up,n)).transposed()).to_4x4();m.translation=C@p
    spec.append((name,bone,m))
oldroutes=__import__('ast').literal_eval(source['R1 strap routes'])
for side,s in [('l',1),('r',-1)]:
    S=side.upper();fa='DEF-forearm.'+S
    T=source_transforms[fa]
    # Exact visible mouth, in the unposed body frame.
    if side=='l':mouth=T.inverted()@Vector(source['Final cable mouth world']);axis=(T.to_3x3().inverted()@Vector(source['Final cable axis world'])).normalized()
    else:
        shell=next(o for o in source.objects if o.name=='R4 R · hollow coaxial outlet nose')
        points=[v.co for v in shell.data.vertices]
        rear=sum(points[:48],Vector((0,0,0)))/48
        mouth=sum(points[96:144],Vector((0,0,0)))/48
        axis=(mouth-rear).normalized()
    socket('exo_winch_'+side,'lowerarm_'+side,mouth,axis)
    a=source_rig.data.bones[fa].head_local.copy();b=source_rig.data.bones['DEF-hand.'+S].head_local.copy();z=(b-a).normalized()
    n=source_rig.data.bones['DEF-hand.'+S].matrix_local.to_3x3()@Vector((0,0,1));n=(n-z*n.dot(z)).normalized()
    if (T.to_3x3()@n).z>0:n=-n
    x=n.cross(z).normalized();out=x if x.x*s>0 else -x
    anchor=a+z*.057+out*.047+n*.04
    socket('exo_anchor_'+side,'lowerarm_'+side,anchor,(s,0,0))
    socket('exo_armguide_'+side,'upperarm_'+side,source_rig.data.bones['DEF-upper_arm.'+S].head_local.lerp(a,.65)+Vector((s*.083,0,0)),(s,0,0))
    socket('exo_shoulder_'+side,'spine_03',(s*.245,.161,1.568),(0,1,0))
    for name,p in [('backtop',(s*.187,.177,1.495)),('backmid',(s*.198,.158,1.255))]:socket('exo_'+name+'_'+side,'spine_03',p,(0,1,0))
    socket('exo_hip_'+side,'pelvis',(s*.19,.131,1.037),(0,1,0))
    hip=source_rig.data.bones['DEF-thigh.'+S].head_local.copy();knee=source_rig.data.bones['DEF-shin.'+S].head_local.copy();ankle=source_rig.data.bones['DEF-foot.'+S].head_local.copy()
    socket('exo_thigh_'+side,'thigh_'+side,hip.lerp(knee,.5)+Vector((s*.093,.02,0)),(s,0,0))
    socket('exo_knee_'+side,'calf_'+side,knee+Vector((s*.083,.02,0)),(s,0,0))
    socket('exo_shin_'+side,'calf_'+side,knee.lerp(ankle,.5)+Vector((s*.078,.02,0)),(s,0,0))
    socket('exo_ankle_'+side,'foot_'+side,ankle+Vector((s*.075,-.015,.026)),(s,0,0))
    socket('exo_bootouter_'+side,'foot_'+side,(s*.2,.035,.04),(s,0,0))
    socket('exo_bootsole_'+side,'foot_'+side,(s*.199,.035,-.026),(0,0,-1))
    socket('exo_bootinner_'+side,'foot_'+side,(s*.106,.035,-.026),(0,0,-1))

with open(OUT,'rb') as f:raw=f.read()
length,kind=struct.unpack_from('<II',raw,12);doc=json.loads(raw[20:20+length]);tail=raw[20+length:]
nodes=doc['nodes'];parents={c:i for i,n in enumerate(nodes) for c in n.get('children',[])};world={}
def node_world(i):
    if i in world:return world[i]
    n=nodes[i]
    if 'matrix' in n:m=Matrix([n['matrix'][j:j+4] for j in range(0,16,4)]).transposed()
    else:
        q=n.get('rotation',[0,0,0,1]);m=Matrix.LocRotScale(Vector(n.get('translation',[0,0,0])),Quaternion((q[3],q[0],q[1],q[2])),Vector(n.get('scale',[1,1,1])))
    world[i]=node_world(parents[i])@m if i in parents else m
    return world[i]
index={n.get('name'):i for i,n in enumerate(nodes)}
for name,bone,m in spec:
    parent=index[bone];local=node_world(parent).inverted()@m
    node={'name':name,'matrix':[local[row][col] for col in range(4) for row in range(4)],'extras':{'exoSocket':True}}
    nodes[parent].setdefault('children',[]).append(len(nodes));nodes.append(node)
encoded=json.dumps(doc,separators=(',',':')).encode();encoded+=b' ' *((-len(encoded))%4)
packed=struct.pack('<4sII',b'glTF',2,20+len(encoded)+len(tail))+struct.pack('<II',len(encoded),0x4e4f534a)+encoded+tail
with open(OUT,'wb') as f:f.write(packed)
report={'source_objects':objects,'armor_draws':len(buckets),'game_meshes':len(buckets)+1,'triangles':sum(len(b['f']) for b in buckets.values()),'sockets':len(spec),'bytes':len(packed),'original_skeleton_preserved':True,'sole_offset':SOLE,'asset':OUT}
with open(REPORT,'w') as f:json.dump(report,f,indent=2)
# Native build copy remains separate from the art source.
os.makedirs(os.path.join(ROOT,'assets-src'),exist_ok=True)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(ROOT,'assets-src','freerun-exo-game.blend'),compress=True)
print('EXO_PORT_RESULT '+json.dumps(report))
