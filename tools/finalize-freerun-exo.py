"""Final portable inspection deliverables after the five Claude-guided passes."""
import bpy, math, sys, os, json, shutil
from mathutils import Vector
from mathutils.bvhtree import BVHTree
ROOT=r'C:\Users\Juan\Documents\vscode_projects\freerun'
OUT=os.path.join(ROOT,'art','freerun-exo')
scene=bpy.context.scene;rig=bpy.data.objects['rig'];body=bpy.data.objects['Body_Geo']
# Keep the skin mesh editable while culling the unseen interior of the closed boots.
group=body.vertex_groups.get('Inside reinforced boots') or body.vertex_groups.new(name='Inside reinforced boots')
group.add([v.index for v in body.data.vertices if (body.matrix_basis@v.co).z<.133],1,'REPLACE')
mask=body.modifiers.get('Hidden skin inside reinforced boots') or body.modifiers.new('Hidden skin inside reinforced boots','MASK')
mask.vertex_group=group.name;mask.invert_vertex_group=True
white=bpy.data.objects['R4 L · tapered coaxial winch housing'].data.materials[0]
for side in ('L','R'):
    # White enclosure, with the cobalt frame/spine and band still exposed.
    bpy.data.objects['R5 '+side+' · enclosed winch side cover'].data.materials[0]=white
    ob=bpy.data.objects['R3 '+side+' · formed forearm shell'];fa='DEF-forearm.'+side;a=rig.data.bones[fa].head_local.copy();b=rig.data.bones['DEF-hand.'+side].head_local.copy();z=(b-a).normalized();front=Vector((0,-1,0));front=(front-z*front.dot(z)).normalized();u=z.cross(front);L=(b-a).length
    rings=[(.06,.059,.067),(.16,.067,.072),(.72,.052,.061),(.91,.042,.049)]
    for v in ob.data.vertices:
        p=v.co-a;t=p.dot(z)/L;rad=p-z*p.dot(z);theta=math.atan2(rad.dot(u),rad.dot(front))
        if not ob.get('Final seated angle',False):theta*=1.43/1.72
        for lo,hi in zip(rings[:-1],rings[1:]):
            if lo[0]<=t<=hi[0]:q=(t-lo[0])/(hi[0]-lo[0]);rx=lo[1]*(1-q)+hi[1]*q;ry=lo[2]*(1-q)+hi[2]*q;break
        else:rx,ry=rings[0][1:] if t<rings[0][0] else rings[-1][1:]
        v.co=a.lerp(b,t)+u*(rx+.006)*math.sin(theta)+front*(ry+.006)*math.cos(theta)
    ob['Final seated angle']=True;ob.data.update()
    for old in list(scene.objects):
        if old.name.startswith('R4 '+side+' · forearm tooling groove'):bpy.data.objects.remove(old,do_unlink=True)

# Record the completed five independent Claude reviews.
reviews=[]
for i in range(1,6):
    path=os.path.join(OUT,'claude-round-'+str(i)+'-review.json')
    with open(path,encoding='utf-8-sig') as f:review=json.load(f)
    assert review.get('is_error') is False and review.get('subtype')=='success'
    reviews.append({'round':i,'status':'completed','review_file':os.path.basename(path),'model':list(review.get('modelUsage',{})),'review_turns':review.get('num_turns')})
with open(os.path.join(OUT,'refinement-log.json'),'w',encoding='utf-8') as f:json.dump({'rounds':reviews,'initial_version':'versions/v1','final_native':'freerun-exo.blend','final_portable':'freerun-exo.glb'},f,indent=2)

# Refresh checks after seating guards and hiding boot interiors.
bpy.context.view_layer.update();dg=bpy.context.evaluated_depsgraph_get()
def tree_for(ob):
    ev=ob.evaluated_get(dg);return BVHTree.FromPolygons([ev.matrix_world@v.co for v in ev.data.vertices],[list(p.vertices) for p in ev.data.polygons])
bt=tree_for(body)
audit=json.loads(scene['Final inspection audit'])
for name in list(audit['body_shell_intersection_faces']):audit['body_shell_intersection_faces'][name]=len(bt.overlap(tree_for(bpy.data.objects[name])))
ht=tree_for(bpy.data.objects['R2 · tooled helmet impact shell'])
for side in ('L','R'):audit['helmet_forearm_intersection_faces'][side]=len(ht.overlap(tree_for(bpy.data.objects['R3 '+side+' · formed forearm shell'])))
audit['all_five_claude_reviews_completed']=True
audit['original_base_file_overwritten']=False
with open(os.path.join(OUT,'refinement-audit.json'),'w',encoding='utf-8') as f:json.dump(audit,f,indent=2)
scene['Final inspection audit']=json.dumps(audit)
scene['Review rounds completed']=5
scene['Inspection model notes']='Source MaleBase topology and Rigify rig retained; fitted armor and mechanical details remain individually editable. Webbing and some seam/anchor details are authored for this displayed swing pose. Portable GLB is a static evaluated inspection copy.'

# Final studio renders and review cameras.
main=scene.camera;folder=os.path.join(OUT,'rounds','round-5')
for name,file in [('Winch and shoulder inspection','winch-detail.png'),('Front and far boot inspection','front-detail.png')]:
    scene.camera=bpy.data.objects[name];scene.render.filepath=os.path.join(folder,file);bpy.ops.render.render(write_still=True)
scene.camera=main;scene.render.filepath=os.path.join(OUT,'freerun-exo-inspection.png');bpy.ops.render.render(write_still=True)
shutil.copyfile(scene.render.filepath,os.path.join(folder,'inspection.png'))
for file in ['winch-detail.png','front-detail.png']:shutil.copyfile(os.path.join(folder,file),os.path.join(OUT,file))
# Clear selection so the user sees the model cleanly and can orbit immediately.
bpy.ops.object.select_all(action='DESELECT')
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT,'freerun-exo.blend'),compress=True)
exec(compile(open(os.path.join(ROOT,'tools','export-freerun-exo.py'),encoding='utf-8').read(),'export-freerun-exo.py','exec'))
result['review_rounds']=5
result['checks']=audit
