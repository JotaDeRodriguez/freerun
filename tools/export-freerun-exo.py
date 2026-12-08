"""Export the active EXO inspection pose, validating the evaluated geometry."""
import bpy, os, shutil, struct, json, math
OUT=r'C:\Users\Juan\Documents\vscode_projects\freerun\art\freerun-exo'
source=bpy.context.scene
dg=bpy.context.evaluated_depsgraph_get()
export_scene=bpy.data.scenes.new('EXO portable export')
baked=[];repaired=[]
try:
    for ob in source.objects:
        if ob.type=='MESH' and not ob.hide_render:
            ev=ob.evaluated_get(dg)
            me=bpy.data.meshes.new_from_object(ev,preserve_all_data_layers=True,depsgraph=dg)
            if not len(me.vertices):
                bpy.data.meshes.remove(me);continue
            if me.validate(verbose=False,clean_customdata=False):repaired.append(ob.name)
            me.update()
            new=bpy.data.objects.new(ob.name,me);export_scene.collection.objects.link(new)
            new.matrix_world=ob.matrix_world.copy();baked.append(new)
    bpy.context.window.scene=export_scene
    bpy.ops.object.select_all(action='SELECT')
    path=os.path.join(OUT,'freerun-exo.glb')
    bpy.ops.export_scene.gltf(filepath=path,export_format='GLB',use_active_scene=True,export_animations=False,export_skins=False,export_morph=False,export_apply=True,export_extras=False,export_lights=False,export_cameras=False)
    triangles=sum(len(p.vertices)-2 for ob in baked for p in ob.data.polygons)
finally:
    bpy.context.window.scene=source
    for ob in baked:
        me=ob.data;bpy.data.objects.remove(ob,do_unlink=True);bpy.data.meshes.remove(me)
    bpy.data.scenes.remove(export_scene)
with open(path,'rb') as f:
    blob=f.read()
magic,version,total=struct.unpack_from('<4sII',blob,0)
jslen,kind=struct.unpack_from('<II',blob,12)
doc=json.loads(blob[20:20+jslen].decode('utf-8'))
assert magic==b'glTF' and version==2 and total==len(blob)
assert all(math.isfinite(x) for a in doc['accessors'] for k in ['min','max'] for x in a.get(k,[]))
assert all('uri' not in b for b in doc.get('buffers',[]))
assert all('uri' not in i for i in doc.get('images',[]))
source['Portable export']='freerun-exo.glb: static evaluated swing pose; source rig and editable components remain in the native .blend.'
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT,'freerun-exo.blend'),compress=True)
result={'glb':path,'glb_bytes':len(blob),'native_bytes':os.path.getsize(os.path.join(OUT,'freerun-exo.blend')),'meshes':len(doc['meshes']),'materials':len(doc['materials']),'triangles':triangles,'geometry_validated':True,'cleaned_export_meshes':repaired,'self_contained':True}
