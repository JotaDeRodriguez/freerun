"""Round 1 — load frame, palm-side winch, continuous webbing, formed boots."""
import sys, os, math, bpy
P=r'C:\Users\Juan\Documents\vscode_projects\freerun\tools'
if P not in sys.path:sys.path.insert(0,P)
import freerun_refine_utils as U
from freerun_refine_utils import *
C=coll('R1 · Engineered load system')
THREAD=U.mat('10 |')
BODY,BODY_VERTS,BODY_TREE=body_tree()
remove_prefix('Frame ·','Frame captive bolt','Shoulder guide ·','Shoulder · frame-mounted','Shoulder · guide axle','Winch ','Load strap ','Cable ·','Hip adjuster','Knee guide','Boot ·','Footplate ·','Thigh · outer cobalt rail','Shin · outer cobalt rail','Leg rail pin')
remove_prefix('R1 ')

def chamfer_rect(cx,cy,w,h,c):
    return [(cx-w/2+c,cy-h/2),(cx+w/2-c,cy-h/2),(cx+w/2,cy-h/2+c),(cx+w/2,cy+h/2-c),(cx+w/2-c,cy+h/2),(cx-w/2+c,cy+h/2),(cx-w/2,cy+h/2-c),(cx-w/2,cy-h/2+c)]

def slotted_spar(name,a,b,width,bone):
    a,b=Vector(a),Vector(b);x,n,z=axes(a,b,(0,1,0));center=(a+b)/2;length=(b-a).length
    outer=[center+x*u+z*v for u,v in chamfer_rect(0,0,width,length,.006)]
    inner=[center+x*u+z*v for u,v in chamfer_rect(0,0,.013,length-.043,.005)]
    ob=ring_panel(name,outer,inner,n,.016,BLUE,C,bone,.0025)
    # Silver flank reveals the thickness and a black isolation pad anchors it to the body.
    for d in (-1,1):
        c=center+z*d*(length/2-.012)
        cyl(name+' · isolation mount',c-n*.013,.019,.012,n,RUBBER,C,bone)
        fastener(name+' · chassis bolt',c+n*.011,n,C,bone,.0035)
    return ob

def strap(name,points,normals,width=.036):
    pts=[Vector(p) for p in points];normals=[Vector(n).normalized() for n in normals]
    # Round sharp transitions using shared vertices; no separate overlapping strip quads.
    smoothp=[pts[0]];smoothn=[normals[0]]
    for i in range(1,len(pts)-1):
        p=pts[i];a=pts[i-1].lerp(p,.86);b=p.lerp(pts[i+1],.14)
        for j in range(5):
            t=j/4;smoothp.append((1-t)**2*a+2*(1-t)*t*p+t*t*b);smoothn.append(normals[i])
    smoothp.append(pts[-1]);smoothn.append(normals[-1]);vs=[];edges=[[],[]];prev=None
    for i,p in enumerate(smoothp):
        d=(smoothp[min(i+1,len(smoothp)-1)]-smoothp[max(i-1,0)]).normalized();n=smoothn[i]
        w=d.cross(n)
        if w.length<.05:w=d.cross(Vector((0,0,1)))
        w.normalize()
        if prev is not None and w.dot(prev)<0:w=-w
        prev=w
        vs.extend([p-w*width/2,p+w*width/2])
        for k,s in enumerate((-1,1)):edges[k].append(p+w*s*width*.455+n*.0017)
    fs=[(2*i,2*i+1,2*i+3,2*i+2) for i in range(len(smoothp)-1)]
    ob=mesh(name,vs,fs,YELLOW,C)
    so=ob.modifiers.new('Continuous 3 mm industrial webbing','SOLIDIFY');so.thickness=.003;so.offset=0
    be=ob.modifiers.new('Woven selvedge','BEVEL');be.width=.0008;be.segments=2
    for i,e in enumerate(edges):tube(name+' · continuous selvedge '+str(i),e,.0006,THREAD,C,sides=6)
    ob['continuous_strip']=True;ob['width_m']=width
    return ob

guides={};slots={};outlets={};strap_routes={}
for side,s in [('L',1),('R',-1)]:
    ua='DEF-upper_arm.'+side;fa='DEF-forearm.'+side;th='DEF-thigh.'+side;sh='DEF-shin.'+side;foot='DEF-foot.'+side
    elbow=rig.data.bones[fa].head_local.copy();wrist=rig.data.bones['DEF-hand.'+side].head_local.copy()
    hip=rig.data.bones[th].head_local.copy();knee=rig.data.bones[sh].head_local.copy();ankle=rig.data.bones[foot].head_local.copy()
    top=Vector((s*.18,.167,1.504));mid=Vector((s*.204,.166,1.28));low=Vector((s*.196,.125,1.045))
    slotted_spar('R1 '+side+' · swept scapular spar',top,mid,.052,'DEF-spine.003')
    slotted_spar('R1 '+side+' · swept iliac spar',mid,low,.047,'DEF-spine.001')
    cyl('R1 '+side+' · spar flex junction',mid,.025,.023,(0,1,0),DARK,C,'DEF-spine.002')
    cyl('R1 '+side+' · junction cap',mid+Vector((0,.015,0)),.019,.008,(0,1,0),BLUE,C,'DEF-spine.002')
    fastener('R1 '+side+' · junction axle',mid+Vector((0,.022,0)),(0,1,0),C,'DEF-spine.002',.0045)
    # Frame-mounted fairlead, with a small open shoulder clearance.
    g=Vector((s*.245,.161,1.555));guides[side]=g
    bar('R1 '+side+' · fairlead neck',top,g-Vector((0,0,.012)),.028,.018,BLUE,C,'DEF-spine.003')
    for d in (-1,1):
        x=g.x+d*.027
        outline=[(x,g.y-.019,g.z-.021),(x,g.y+.018,g.z-.019),(x,g.y+.019,g.z+.015),(x,g.y+.009,g.z+.023),(x,g.y-.012,g.z+.023),(x,g.y-.022,g.z+.012)]
        panel('R1 '+side+' · fairlead cheek',outline,(1,0,0),.005,BLUE,C,'DEF-spine.003',.002)
        cyl('R1 '+side+' · roller pin',(x+d*.004,g.y,g.z),.004,.007,(1,0,0),STEEL,C,'DEF-spine.003',16)
    cyl('R1 '+side+' · webbing roller',g,.013,.043,(1,0,0),DARK,C,'DEF-spine.003')
    for d in (-1,1):torus('R1 '+side+' · roller flange',g+Vector((d*.022,0,0)),(1,0,0),.014,.002,STEEL,C,'DEF-spine.003')
    # A cast hip yoke meets the belt and load channel instead of floating behind it.
    outline=[(s*.157,.12,1.075),(s*.194,.129,1.083),(s*.224,.113,1.045),(s*.211,.102,.999),(s*.175,.097,.996),(s*.151,.105,1.026)]
    panel('R1 '+side+' · hip yoke casting',outline,(s,1,0),.018,BLUE,C,'DEF-spine',.005)
    bar('R1 '+side+' · hip isolation pad',(s*.17,.109,1.055),(s*.168,.1,1.007),.047,.015,RUBBER,C,'DEF-spine')

    # Forearm basis comes from the actual palm, projected perpendicular to the brace.
    z=(wrist-elbow).normalized();n=rig.data.bones['DEF-hand.'+side].matrix_local.to_3x3()@Vector((0,0,1));n=(n-z*n.dot(z)).normalized();x=n.cross(z).normalized()
    if direction(n,fa).z>0:n=-n
    x=n.cross(z).normalized()
    def fitted_spine(p):
        hit,_,_,_=BODY_TREE.ray_cast(p+n*.24,-n,.26)
        radius=(hit-p).dot(n) if hit is not None else .042
        return p+n*(max(.025,min(.07,radius))+.005)
    start=fitted_spine(elbow+z*.035);end=fitted_spine(wrist-z*.024)
    length=(end-start).length
    # The mounting spine has a raised, continuous ulnar strap channel.
    bar('R1 '+side+' · flush mounting spine',start-z*.008,end+z*.009,.06,.008,BLUE,C,fa,n)
    rings=[(0,.039,.022),(.018,.051,.033),(length*.63,.051,.033),(length-.016,.039,.026),(length,.031,.021)]
    vs=[]
    for t,w,h in rings:
        # D section: flat against the mounting spine, rounded on the exposed side.
        profile=[(-w/2,-h/2),(w/2,-h/2),(w/2,h*.05),(w*.38,h*.38),(w*.17,h/2),(-w*.17,h/2),(-w*.38,h*.38),(-w/2,h*.05)]
        vs += [start+z*t+x*u+n*(v+.019) for u,v in profile]
    fs=[tuple(reversed(range(8))),tuple((len(rings)-1)*8+i for i in range(8))]
    for j in range(len(rings)-1):
        for i in range(8):fs.append((j*8+i,j*8+(i+1)%8,(j+1)*8+(i+1)%8,(j+1)*8+i))
    mesh('R1 '+side+' · formed D-section winch casing',vs,fs,WHITE,C,fa,.0025)
    # Rounded waist/drum band and inset service cap.
    c=start.lerp(end,.39)+n*.02
    bar('R1 '+side+' · recessed drum band',c-z*.006,c+z*.006,.053,.036,SEAM,C,fa,n,.002)
    bar('R1 '+side+' · service hatch',start.lerp(end,.54)+n*.038-z*.027,start.lerp(end,.54)+n*.038+z*.027,.029,.003,DARK,C,fa,n,.002)
    for t in (.11,.83):fastener('R1 '+side+' · service fastener',start.lerp(end,t)+n*.037,n,C,fa,.0025)
    axis=(z+n*.13).normalized();exitpoint=end+z*.008+n*.009
    cyl('R1 '+side+' · flush outlet bezel',exitpoint,.011,.014,axis,DARK,C,fa)
    cyl('R1 '+side+' · recessed cable bore',exitpoint+axis*.008,.0065,.003,axis,RUBBER,C,fa,24,.0004)
    outlets[side]=(point(exitpoint+axis*.01,fa),direction(axis,fa).normalized())
    lateral=x if x.x*s>0 else -x
    anchor=start.lerp(end,.46)+lateral*.034-n*.001
    slots[side]=anchor
    # The slot is physically connected to the full-length cobalt spine.
    for d in (-1,1):bar('R1 '+side+' · strap channel lip',anchor+z*d*.023-lateral*.025,anchor+z*d*.023+lateral*.025,.004,.007,BLUE,C,fa,n,.001)
    bar('R1 '+side+' · spine anchor roller',anchor-lateral*.024,anchor+lateral*.024,.006,.007,STEEL,C,fa,n,.001)

    # Formed, mid-cut boot upper: longitudinal last with a toe spring and ankle rise.
    bx=s*.135;sections=[(-.166,.075,.064,.029),(-.148,.104,.087,.021),(-.095,.112,.099,.018),(-.03,.1,.115,.019),(.04,.087,.154,.023),(.095,.084,.173,.027),(.14,.073,.15,.031)]
    vs=[]
    for y,w,topheight,bottom in sections:
        vs += [(bx+u,y,zv) for u,zv in [(-w*.42,bottom),(w*.42,bottom),(w*.5,bottom+.01),(w*.5,topheight-.026),(w*.34,topheight),(-w*.34,topheight),(-w*.5,topheight-.026),(-w*.5,bottom+.01)]]
    fs=[tuple(reversed(range(8))),tuple((len(sections)-1)*8+i for i in range(8))]
    for j in range(len(sections)-1):
        for i in range(8):fs.append((j*8+i,j*8+(i+1)%8,(j+1)*8+(i+1)%8,(j+1)*8+i))
    mesh('R1 '+side+' · contoured boot upper',vs,fs,NAVY,C,foot,.006,True)
    # A curved white toe shield follows the last instead of extruding a flat slab.
    vs=[]
    for y,w,zv in [(-.16,.071,.071),(-.145,.1,.094),(-.103,.108,.107),(-.077,.103,.108)]:
        for i in range(11):
            a=-1.38+2.76*i/10;vs.append((bx+w*.5*sin(a),y,zv-.026*(1-cos(a))))
    fs=[]
    for j in range(3):
        for i in range(10):k=j*11+i;fs.append((k,k+1,k+12,k+11))
    ob=mesh('R1 '+side+' · molded toe shield',vs,fs,WHITE,C,foot,smooth=True)
    solid=ob.modifiers.new('Ceramic toe shell','SOLIDIFY');solid.thickness=.006
    # Integrated outsole with a formed heel and toe spring.
    outline=[(bx+u,y,zv) for u,y,zv in [(-.04,-.169,.012),(.039,-.169,.012),(.059,-.135,.002),(.06,-.07,0),(.049,.095,.007),(.035,.147,.014),(-.035,.147,.014),(-.05,.095,.007),(-.058,-.07,0),(-.057,-.135,.002)]]
    panel('R1 '+side+' · integrated outsole',outline,(0,0,1),.027,RUBBER,C,foot,.004)
    # The structural midfoot plate is sunk into the outsole, not hanging under it.
    outline=[(bx+u,y,-.014) for u,y in [(-.027,-.143),(.027,-.143),(.045,-.104),(.039,.099),(.028,.134),(-.028,.134),(-.039,.099),(-.045,-.104)]]
    panel('R1 '+side+' · embedded sole plate',outline,(0,0,1),.008,STEEL,C,foot,.003)
    bar('R1 '+side+' · underfoot cobalt spine',(bx,-.124,-.02),(bx,.117,-.02),.019,.007,BLUE,C,foot,(0,0,-1),.002)
    for yy in (-.127,-.078,-.027,.026,.076,.119):
        for d in (-1,1):
            # Each lug overlaps the continuous outsole by 6 mm.
            box('R1 '+side+' · bonded traction chevron',(bx+d*.03,yy,-.019),(.022,.029,.015),RUBBER,C,foot,.003)
    for d in (-1,1):
        c=Vector((bx+d*.061,.035,.02))
        panel('R1 '+side+' · sole strap clevis',[(c.x,c.y-.025,.005),(c.x,c.y+.025,.005),(c.x,c.y+.022,.058),(c.x,c.y-.018,.062)],(1,0,0),.009,BLUE,C,foot,.003)
        bar('R1 '+side+' · clevis cross pin',(c.x,c.y-.022,.04),(c.x,c.y+.022,.04),.006,.007,STEEL,C,foot,(1,0,0),.001)
    # Leg rail keeper surfaces sit beneath the load strap.
    thigh_top=hip+Vector((s*.099,.018,-.065));thigh_bottom=knee+Vector((s*.079,.021,.022))
    shin_top=knee+Vector((s*.079,.018,-.035));shin_bottom=ankle+Vector((s*.057,.011,.036))
    bar('R1 '+side+' · contoured thigh rail',thigh_top,thigh_bottom,.031,.014,BLUE,C,th,(s,0,0),.004)
    bar('R1 '+side+' · contoured shin rail',shin_top,shin_bottom,.029,.014,BLUE,C,sh,(s,0,0),.004)

    # Continuous loaded route with a smooth over-roller turn.
    fore_out=point(anchor,fa);fore_n=direction(n,fa)
    elbow_out=point(elbow+lateral*.068,fa)
    arm_points=[fore_out,elbow_out]
    arm_normals=[fore_n,direction(n,fa)]
    for a in [-pi*.6,-pi*.2,pi*.2,pi*.6]:
        p=g+Vector((0,-.015*cos(a),.015*sin(a)))
        arm_points.append(point(p,'DEF-spine.003'));arm_normals.append(direction((0,1,0),'DEF-spine.003'))
    strap('R1 '+side+' · continuous arm webbing',arm_points,arm_normals)
    shoulder_exit=arm_points[-1]
    hipslot=Vector((s*.205,.144,1.035))
    torso_points=[shoulder_exit,point(top+Vector((0,.013,0)),'DEF-spine.003'),point(mid+Vector((0,.022,0)),'DEF-spine.002'),point(hipslot,'DEF-spine')]
    strap('R1 '+side+' · spar channel webbing',torso_points,[direction((0,1,0),b) for b in ['DEF-spine.003','DEF-spine.003','DEF-spine.002','DEF-spine']])
    rests=[(hipslot,'DEF-spine'),(thigh_top+Vector((s*.01,0,0)),th),(thigh_top.lerp(thigh_bottom,.55)+Vector((s*.01,0,0)),th),(knee+Vector((s*.088,.02,0)),sh),(shin_top.lerp(shin_bottom,.5)+Vector((s*.01,0,0)),sh),(shin_bottom+Vector((s*.009,0,0)),sh),((bx+s*.065,.035,.04),foot),((bx+s*.064,.035,-.026),foot),((bx-s*.028,.035,-.026),foot)]
    pts=[point(p,b) for p,b in rests];ns=[direction((s,0,0),b) if i<7 else direction((0,0,-1),b) for i,(p,b) in enumerate(rests)]
    strap('R1 '+side+' · continuous outer leg and sole webbing',pts,ns)
    strap_routes[side]={'arm':[list(p) for p in arm_points],'torso':[list(p) for p in torso_points],'leg':[list(p) for p in pts]}

# Rear yoke and hip isolation features join the spars to the body.
bar('R1 · scapular yoke',(-.18,.164,1.484),(.18,.164,1.484),.04,.014,DARK,C,'DEF-spine.003',(0,1,0),.004)
bar('R1 · lumbar yoke',(-.17,.131,1.071),(.17,.131,1.071),.034,.015,DARK,C,'DEF-spine',(0,1,0),.004)
# New cable runs tangent to the new palm-side bore, never through the glove.
start,axis=outlets['L'];end=start+axis*2.35
tube('R1 · taut winch cable',[start,end],.0035,DARK,C,sides=10)
u=axis.cross(Vector((0,0,1))).normalized();v=axis.cross(u)
pts=[start.lerp(end,i/680)+.0033*(u*cos(i/680*2*pi*94)+v*sin(i/680*2*pi*94)) for i in range(681)]
tube('R1 · cable braid',pts,.0005,STEEL,C,sides=6)
scene['R1 strap routes']=str(strap_routes)
scene['R1 cable outlet']=list(start);scene['R1 cable direction']=list(axis)
result={'round':1,'render':save_render(1),'objects':len(scene.objects),'changes':['Swept slotted load spars and attached fairleads','Palm-basis D-section flush winches','Continuous shared-vertex webbing','Contoured boots and recessed sole plates']}
