"""Non-destructive modeling helpers for the five FreeRun refinement passes."""
import bpy, bmesh, math, os
from mathutils import Vector, Matrix
from math import sin, cos, pi

ROOT=r'C:\Users\Juan\Documents\vscode_projects\freerun'
OUT=os.path.join(ROOT,'art','freerun-exo')
scene=bpy.context.scene
rig=bpy.data.objects['rig']

def mat(prefix):
    for ob in scene.objects:
        if ob.type=='MESH':
            for m in ob.data.materials:
                if m and m.name.startswith(prefix):return m
    raise ValueError(prefix)

WHITE=mat('01 |');BLUE=mat('02 |');YELLOW=mat('03 |');NAVY=mat('04 |')
RUBBER=mat('05 |');STEEL=mat('06 |');DARK=mat('07 |');GLASS=mat('08 |');SEAM=mat('09 |')

def coll(name):
    c=bpy.data.collections.get(name)
    if not c:
        c=bpy.data.collections.new(name);scene.collection.children.link(c)
    return c

def remove_prefix(*prefixes):
    removed=[]
    for ob in list(scene.objects):
        if any(ob.name.startswith(p) for p in prefixes):
            removed.append(ob.name);bpy.data.objects.remove(ob,do_unlink=True)
    return removed

def mesh(name,verts,faces,material,col,bone=None,bevel=0,smooth=False):
    me=bpy.data.meshes.new(name);me.from_pydata(verts,[],faces);me.validate();me.update()
    bm=bmesh.new();bm.from_mesh(me)
    if bm.faces and all(e.is_manifold for e in bm.edges):
        bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me)
    bm.free()
    ob=bpy.data.objects.new(name,me);col.objects.link(ob)
    if material:me.materials.append(material)
    if smooth:
        for p in me.polygons:p.use_smooth=True
    if bevel:
        mod=ob.modifiers.new('Designed edge radii','BEVEL');mod.width=bevel;mod.segments=3
    if bone:
        ob.vertex_groups.new(name=bone).add(list(range(len(me.vertices))),1,'REPLACE')
        ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
        mod=ob.modifiers.new('Original MaleBase skeleton','ARMATURE');mod.object=rig
    return ob

def panel(name,outline,normal,depth,material,col,bone=None,bevel=.003):
    n=Vector(normal).normalized()*depth/2;outline=[Vector(p) for p in outline];k=len(outline)
    verts=[p-n for p in outline]+[p+n for p in outline]
    faces=[tuple(reversed(range(k))),tuple(range(k,k*2))]
    faces += [(i,(i+1)%k,(i+1)%k+k,i+k) for i in range(k)]
    return mesh(name,verts,faces,material,col,bone,bevel)

def ring_panel(name,outer,inner,normal,depth,material,col,bone=None,bevel=.003):
    assert len(outer)==len(inner)
    outer=[Vector(p) for p in outer];inner=[Vector(p) for p in inner];k=len(outer);n=Vector(normal).normalized()*depth/2
    verts=[p-n for p in outer]+[p-n for p in inner]+[p+n for p in outer]+[p+n for p in inner]
    faces=[]
    for i in range(k):
        j=(i+1)%k
        faces.extend([(i,j,j+2*k,i+2*k),(i+k,i+3*k,j+3*k,j+k),(i,j,j+k,i+k),(i+2*k,i+3*k,j+3*k,j+2*k)])
    return mesh(name,verts,faces,material,col,bone,bevel)

def box(name,center,size,material,col,bone=None,bevel=.003,basis=None):
    c=Vector(center);q=basis if basis is not None else Matrix.Identity(3)
    verts=[c+q@Vector((x*size[0]/2,y*size[1]/2,z*size[2]/2)) for x,y,z in [(-1,-1,-1),(-1,-1,1),(-1,1,-1),(-1,1,1),(1,-1,-1),(1,-1,1),(1,1,-1),(1,1,1)]]
    faces=[(0,4,6,2),(1,3,7,5),(0,1,5,4),(2,6,7,3),(0,2,3,1),(4,5,7,6)]
    return mesh(name,verts,faces,material,col,bone,bevel)

def axes(a,b,normal=(0,1,0)):
    z=(Vector(b)-Vector(a)).normalized();y=Vector(normal);y=(y-z*y.dot(z)).normalized();x=y.cross(z).normalized()
    return x,y,z

def bar(name,a,b,width,depth,material,col,bone=None,normal=(0,1,0),bevel=.002):
    a,b=Vector(a),Vector(b);x,y,z=axes(a,b,normal)
    return box(name,(a+b)/2,(width,depth,(b-a).length),material,col,bone,bevel,Matrix((x,y,z)).transposed())

def cyl(name,center,radius,depth,normal,material,col,bone=None,segments=32,bevel=.001):
    c=Vector(center);z=Vector(normal).normalized();x=z.cross(Vector((0,0,1)))
    if x.length<.05:x=z.cross(Vector((0,1,0)))
    x.normalize();y=z.cross(x).normalized()
    vs=[]
    for d in (-depth/2,depth/2):
        vs += [c+z*d+radius*(x*cos(2*pi*i/segments)+y*sin(2*pi*i/segments)) for i in range(segments)]
    fs=[tuple(reversed(range(segments))),tuple(range(segments,2*segments))]
    fs += [(i,(i+1)%segments,(i+1)%segments+segments,i+segments) for i in range(segments)]
    return mesh(name,vs,fs,material,col,bone,bevel,True)

def torus(name,center,normal,radius,minor,material,col,bone=None,segments=40):
    c=Vector(center);z=Vector(normal).normalized();x=z.cross(Vector((0,0,1)))
    if x.length<.05:x=z.cross(Vector((0,1,0)))
    x.normalize();y=z.cross(x);vs=[];minorsteps=8
    for i in range(segments):
        r=x*cos(2*pi*i/segments)+y*sin(2*pi*i/segments)
        for j in range(minorsteps):vs.append(c+r*(radius+minor*cos(2*pi*j/minorsteps))+z*minor*sin(2*pi*j/minorsteps))
    fs=[]
    for i in range(segments):
        for j in range(minorsteps):fs.append((i*minorsteps+j,((i+1)%segments)*minorsteps+j,((i+1)%segments)*minorsteps+(j+1)%minorsteps,i*minorsteps+(j+1)%minorsteps))
    return mesh(name,vs,fs,material,col,bone,smooth=True)

def tube(name,points,radius,material,col,bone=None,sides=8):
    pts=[Vector(p) for p in points];vs=[]
    for i,p in enumerate(pts):
        d=(pts[min(i+1,len(pts)-1)]-pts[max(i-1,0)]).normalized();u=d.cross(Vector((0,0,1)))
        if u.length<.05:u=d.cross(Vector((0,1,0)))
        u.normalize();v=d.cross(u)
        for j in range(sides):vs.append(p+radius*(u*cos(2*pi*j/sides)+v*sin(2*pi*j/sides)))
    fs=[tuple(reversed(range(sides))),tuple((len(pts)-1)*sides+j for j in range(sides))]
    for i in range(len(pts)-1):
        for j in range(sides):fs.append((i*sides+j,i*sides+(j+1)%sides,(i+1)*sides+(j+1)%sides,(i+1)*sides+j))
    return mesh(name,vs,fs,material,col,bone,smooth=True)

def shell(name,a,b,rings,theta,material,col,bone=None,thickness=.007):
    a,b=Vector(a),Vector(b);axis=(b-a).normalized();f=Vector((0,-1,0));f=(f-axis*f.dot(axis)).normalized();u=axis.cross(f).normalized();vs=[];steps=28
    for t,rx,ry in rings:
        c=a.lerp(b,t)
        for i in range(steps+1):
            ang=theta[0]+(theta[1]-theta[0])*i/steps;vs.append(c+u*rx*sin(ang)+f*ry*cos(ang))
    fs=[]
    for i in range(len(rings)-1):
        for j in range(steps):
            k=i*(steps+1)+j;fs.append((k,k+1,k+steps+2,k+steps+1))
    ob=mesh(name,vs,fs,material,col,None,smooth=True)
    so=ob.modifiers.new('Molded shell wall','SOLIDIFY');so.thickness=thickness;so.offset=0
    be=ob.modifiers.new('Continuous rounded rim','BEVEL');be.width=.002;be.segments=3
    if bone:
        ob.vertex_groups.new(name=bone).add(list(range(len(vs))),1,'REPLACE');ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
        mod=ob.modifiers.new('Original MaleBase skeleton','ARMATURE');mod.object=rig
    return ob

def point(p,bone):
    return rig.matrix_world@rig.pose.bones[bone].matrix@rig.data.bones[bone].matrix_local.inverted()@Vector(p)

def direction(v,bone):
    return (rig.matrix_world@rig.pose.bones[bone].matrix@rig.data.bones[bone].matrix_local.inverted()).to_3x3()@Vector(v)

def fastener(name,p,normal,col,bone=None,r=.004):
    n=Vector(normal).normalized();p=Vector(p)
    cyl(name+' · countersink',p,r*1.35,.002,n,DARK,col,bone,24,.0005)
    cyl(name+' · captive hex',p+n*.0014,r,.0028,n,STEEL,col,bone,6,.0004)
    # Actual dark center recess, as opposed to a flat circular button.
    cyl(name+' · drive recess',p+n*.003,r*.43,.0007,n,RUBBER,col,bone,6,.0002)

def rounded_outline(outline,fraction=.15,steps=4):
    out=[Vector(p) for p in outline];pts=[]
    for i,p in enumerate(out):
        a=p.lerp(out[i-1],fraction);b=p.lerp(out[(i+1)%len(out)],fraction)
        for j in range(steps):
            t=j/(steps-1);pts.append((1-t)**2*a+2*(1-t)*t*p+t*t*b)
    return pts

def body_tree():
    from mathutils.bvhtree import BVHTree
    body=bpy.data.objects['Body_Geo'];vs=[body.matrix_basis@v.co for v in body.data.vertices]
    return body,vs,BVHTree.FromPolygons(vs,[list(p.vertices) for p in body.data.polygons])

def inherit_body_weights(ob,tree,body,only_spine=False):
    for g in list(ob.vertex_groups):ob.vertex_groups.remove(g)
    groups={g.index:g.name for g in body.vertex_groups if g.name.startswith('DEF-') and (not only_spine or g.name.startswith('DEF-spine'))}
    outgroups={n:ob.vertex_groups.new(name=n) for n in groups.values()}
    for v in ob.data.vertices:
        hit,normal,idx,dist=tree.find_nearest(v.co)
        if idx is None:continue
        face=body.data.polygons[idx];weights={}
        for vi in face.vertices:
            src=body.data.vertices[vi];distance=(body.matrix_basis@src.co-v.co).length
            k=1/max(.0001,distance)**2
            for g in src.groups:
                if g.group in groups:weights[groups[g.group]]=weights.get(groups[g.group],0)+g.weight*k
        total=sum(weights.values())
        if total:
            for n,w in weights.items():
                if w/total>.001:outgroups[n].add([v.index],w/total,'REPLACE')
        else:outgroups['DEF-spine.003'].add([v.index],1,'REPLACE')
    ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
    if not any(m.type=='ARMATURE' for m in ob.modifiers):
        m=ob.modifiers.new('Body-derived skin weights','ARMATURE');m.object=rig

def projected_panel(name,outline,sampler,outward,material,col,body=None,tree=None,bone=None,depth=.006):
    outline=rounded_outline(outline,.13,4);center=sum(outline,Vector((0,0)))/len(outline)
    vs=[Vector(sampler(center))];n=len(outline)
    for radius in (.25,.5,.75,1):vs += [Vector(sampler(center.lerp(p,radius))) for p in outline]
    fs=[(0,1+i,1+(i+1)%n) for i in range(n)]
    for ring in range(3):
        for i in range(n):fs.append((1+ring*n+i,1+(ring+1)*n+i,1+(ring+1)*n+(i+1)%n,1+ring*n+(i+1)%n))
    a,b,c=(vs[i] for i in fs[0]);normal=(b-a).cross(c-a)
    if normal.dot(Vector(outward))<0:fs=[tuple(reversed(f)) for f in fs]
    ob=mesh(name,vs,fs,material,col,None,smooth=True)
    so=ob.modifiers.new('Molded ceramic shell thickness','SOLIDIFY');so.thickness=depth;so.offset=0
    be=ob.modifiers.new('Tooling radius on trimmed shell','BEVEL');be.width=.0018;be.segments=3
    if body is not None and tree is not None:inherit_body_weights(ob,tree,body)
    elif bone:
        ob.vertex_groups.new(name=bone).add(list(range(len(vs))),1,'REPLACE');ob.parent=rig;ob.matrix_parent_inverse=Matrix.Identity(4)
        ar=ob.modifiers.new('Original MaleBase skeleton','ARMATURE');ar.object=rig
    return ob

def webbing_strip(name,points,normals,col,width=.036):
    pts=[Vector(p) for p in points];ns=[Vector(n).normalized() for n in normals];vs=[];prev=None;edges=[[],[]]
    for i,p in enumerate(pts):
        d=(pts[min(i+1,len(pts)-1)]-pts[max(i-1,0)]).normalized();w=d.cross(ns[i])
        if w.length<.05:w=d.cross(Vector((0,0,1)))
        w.normalize()
        if prev is not None and w.dot(prev)<0:w=-w
        prev=w;vs += [p-w*width/2,p+w*width/2]
        for k,s in enumerate((-1,1)):edges[k].append(p+w*s*width*.455+ns[i]*.0017)
    fs=[(2*i,2*i+1,2*i+3,2*i+2) for i in range(len(pts)-1)]
    ob=mesh(name,vs,fs,YELLOW,col);so=ob.modifiers.new('Continuous woven strip','SOLIDIFY');so.thickness=.003;so.offset=0
    be=ob.modifiers.new('Rounded woven edge','BEVEL');be.width=.0007;be.segments=2
    thread=mat('10 |')
    for k,e in enumerate(edges):tube(name+' · selvedge '+str(k),e,.0006,thread,col,sides=6)
    ob['continuous_strip']=True;return ob

def save_render(round_number):
    scene['Refinement round']=round_number
    bpy.context.view_layer.update()
    folder=os.path.join(OUT,'rounds','round-'+str(round_number));os.makedirs(folder,exist_ok=True)
    scene.render.filepath=os.path.join(folder,'inspection.png')
    bpy.ops.render.render(write_still=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT,'freerun-exo.blend'),compress=True)
    return scene.render.filepath
