# Builds track sections, train, obstacles, pickups; bakes path-traced light maps. blender -b --python world.py -- outdir mode [chunks]
import time,bpy,bmesh,sys,math,os,json,random
from mathutils import Vector,Matrix
A=sys.argv[sys.argv.index('--')+1:]; OUT=A[0]; MODE=A[1]; ONLY=A[2].split(',') if len(A)>2 else None
W='/tmp/w/'; L=36.0; LX=3.1
bpy.ops.wm.read_factory_settings(use_empty=True); S=bpy.context.scene
TX={'ballast':('gravel_stones',2.2),'slabwall':('concrete_slab_wall',3.0),'blockwall':('concrete_wall_006',3.0),'brick':('brick_wall_10',2.4),'tile':('long_white_tiles',1.6),'concrete':('concrete_floor_worn_001',3.0),'slab':('gravel_concrete_03',2.6),'steel':('rusty_metal_02',2.0),'rust':('rust_coarse_01',1.6),'plate':('metal_plate',1.4)}
FL={'railtop':((.62,.6,.57),.22,1),'dark':((.03,.032,.035),.6,0),'black':((.012,.012,.013),.45,0),'yellow':((.78,.5,.03),.55,0),'band':((.62,.13,.02),.25,0),'lamp':((1,1,1),.5,0),'cable':((.02,.02,.022),.55,0),'wood':((.13,.09,.06),.85,0),'mural':((.4,.3,.22),.8,0),'poster':((.4,.45,.48),.3,0),'white':((.75,.74,.7),.5,0),'hazard':((.7,.2,.1),.4,0),'inox':((.6,.61,.62),.3,1),'paint':((.6,.12,.02),.35,0),'glass':((.01,.012,.014),.04,0),'sign':((.01,.01,.01),.2,0),'head':((1,1,1),.2,0),'tail':((.6,.01,.01),.2,0),'brass':((.83,.55,.2),.24,1),'copper':((.85,.38,.2),.25,1),'amber':((1,.45,.05),.3,0),'rubber':((.02,.02,.02),.8,0),'mask':((.045,.05,.055),.32,0),'grille':((.09,.095,.1),.5,.6),'conduit':((.32,.33,.33),.45,.8)}
MT={}
def M(n):
    if n in MT: return MT[n]
    m=bpy.data.materials.new(n); m.use_nodes=True; nt=m.node_tree; b=nt.nodes['Principled BSDF']
    if n in TX:
        t=nt.nodes.new('ShaderNodeTexImage'); t.image=bpy.data.images.load(f'{W}tex/{TX[n][0]}_diff.jpg',check_existing=True); nt.links.new(t.outputs[0],b.inputs['Base Color']); b.inputs['Roughness'].default_value=.8
    else:
        c,r,me=FL[n]; b.inputs['Base Color'].default_value=(*c,1); b.inputs['Roughness'].default_value=r; b.inputs['Metallic'].default_value=me
        if n=='lamp': b.inputs['Emission Color'].default_value=(1,.93,.8,1); b.inputs['Emission Strength'].default_value=6
    MT[n]=m; return m
class G:
    def __init__(s): s.bm=bmesh.new(); s.mats=[]; s.uv=s.bm.loops.layers.uv.new('UVMap'); s.col=s.bm.loops.layers.color.new('Col')
    def mi(s,n):
        if n not in s.mats: s.mats.append(n)
        return s.mats.index(n)
    def fin(s,fs,mat,uv=None,smooth=False):
        i=s.mi(mat); sc=TX[mat][1] if mat in TX else 1
        for f in fs:
            f.material_index=i; f.smooth=smooth; f.normal_update(); n=f.normal; ax=max(range(3),key=lambda k:abs(n[k]))
            for l in f.loops:
                p=l.vert.co; l[s.uv].uv=uv(p,n) if uv else ((p.y/sc,p.z/sc) if ax==0 else (p.x/sc,p.z/sc) if ax==1 else (p.x/sc,p.y/sc)); l[s.col]=(1,1,1,1)
    def box(s,x0,x1,y0,y1,z0,z1,mat,bev=0,uv=None,rot=None,seg=1):
        r=bmesh.ops.create_cube(s.bm,size=1); v=r['verts']; c=Vector(((x0+x1)/2,(y0+y1)/2,(z0+z1)/2))
        for q in v: q.co=Vector((q.co.x*(x1-x0),q.co.y*(y1-y0),q.co.z*(z1-z0)))
        fs=set(f for q in v for f in q.link_faces)
        if bev:
            es=list(set(e for q in v for e in q.link_edges)); r=bmesh.ops.bevel(s.bm,geom=es,offset=bev,segments=seg,profile=.5,affect='EDGES'); fs=set(f for f in fs if f.is_valid)|set(r['faces']); v=set(q for f in fs for q in f.verts)
        for q in v: q.co=(rot@q.co if rot else q.co)+c
        s.fin(fs,mat,uv); return fs
    def ext(s,prof,y0,y1,mat,close=False,smooth=False,step=None,flip=False,uv=None):
        n=max(1,round((y1-y0)/step)) if step else 1; rows=[[s.bm.verts.new((p[0],y0+(y1-y0)*i/n,p[1])) for p in prof] for i in range(n+1)]; fs=[]; k=len(prof)
        for i in range(n):
            for j in range(k if close else k-1):
                q=[rows[i][j],rows[i][(j+1)%k],rows[i+1][(j+1)%k],rows[i+1][j]]; fs.append(s.bm.faces.new(q[::-1] if flip else q))
        s.fin(fs,mat,uv,smooth); return fs
    def cyl(s,a,b,r,mat,n=12,r2=None,caps=True):
        a,b=Vector(a),Vector(b); d=b-a; m=Matrix.Translation((a+b)/2)@d.to_track_quat('Z','Y').to_matrix().to_4x4()
        q=bmesh.ops.create_cone(s.bm,cap_ends=caps,segments=n,radius1=r,radius2=r if r2 is None else r2,depth=d.length,matrix=m); fs=set(f for v in q['verts'] for f in v.link_faces); s.fin(fs,mat,None,False)
        for f in fs: f.smooth=len(f.verts)==4
        return fs
    def obj(s,name,ao=None):
        if ao:
            for f in s.bm.faces:
                for l in f.loops: k=ao(l.vert.co,f.normal); l[s.col]=(k,k,k,1)
        me=bpy.data.meshes.new(name); s.bm.to_mesh(me); o=bpy.data.objects.new(name,me); S.collection.objects.link(o)
        for n in s.mats: me.materials.append(M(n))
        return o
R=random.Random(7)
def track(g,slab=False,w=5.6):
    if slab:
        g.box(-w,w,0,L,-.45,-.17,'slab')
        for t in(-LX,0,LX):
            g.box(t-1.18,t+1.18,0,L,-.17,-.13,'concrete',.015)
            for i in range(60):
                for r_ in(-.7175,.7175): g.box(t+r_-.15,t+r_+.15,i*.6+.2,i*.6+.42,-.13,-.115,'rust')
    else:
        N=72; K=44; vs=[[g.bm.verts.new((-w+2*w*j/K,L*i/N,-.17+(.035*math.sin(i*2*math.pi/N*7+j*1.7)*math.sin(j*1.1+i*2*math.pi/N*3)+(R.random()-.5)*.03 if 0<i<N else 0)-.05*(abs(-w+2*w*j/K)>4.7))) for j in range(K+1)] for i in range(N+1)]
        g.fin([g.bm.faces.new((vs[i][j],vs[i][j+1],vs[i+1][j+1],vs[i+1][j])) for i in range(N) for j in range(K)],'ballast',None,True)
        for t in(-LX,0,LX):
            for i in range(60): d=R.uniform(-.02,.02); g.box(t-1.25+d,t+1.25+d,i*.6+.18,i*.6+.42,-.3,-.112+R.uniform(-.006,.006),'concrete',.018)
    for t in(-LX,0,LX):
        for r_ in(-.7175,.7175):
            x=t+r_; g.ext([(x+.07,-.115),(x+.07,-.1),(x+.012,-.08),(x+.012,-.035),(x+.034,-.025),(x+.034,-.008),(x+.026,0)],0,L,'rust'); g.ext([(x-.026,0),(x-.034,-.008),(x-.034,-.025),(x-.012,-.035),(x-.012,-.08),(x-.07,-.1),(x-.07,-.115)],0,L,'rust'); g.ext([(x+.026,0),(x-.026,0)],0,L,'railtop')
            for i in range(60):
                for sd in(-1,1): g.box(x+sd*.055-.03,x+sd*.055+.03,i*.6+.27,i*.6+.33,-.115,-.07,'rust')
def fence(g,x,y0,y1,z,h=1.9):
    for i in range(int((y1-y0)/3)+1): g.cyl((x,y0+i*3,z),(x,y0+i*3,z+h),.03,'conduit',6)
    for zz in(.05,h): g.cyl((x,y0,z+zz),(x,y1,z+zz),.018,'conduit',5)
def cut(g,kind,y0=0,y1=L):
    H=5.5
    for sd in(-1,1):
        X=5.6
        def bx(a,b,*r,**k): return g.box(min(sd*a,sd*b),max(sd*a,sd*b),*r,**k)
        if kind=='A':
            bx(X,X+.6,y0,y1,-.4,H,'slabwall')
            for i in range(int((y1-y0)/6)+1):
                y=y0+i*6; bx(X-.22,X,max(y0,y-.2),min(y1,y+.2),-.4,H,'blockwall',bev=.02)
        else:
            bx(X+.35,X+.8,y0,y1,-.4,H,'brick')
            for i in range(int((y1-y0)/4.5)+1):
                y=y0+i*4.5; bx(X-.05,X+.35,max(y0,y-.45),min(y1,y+.45),-.4,H-.7,'brick',bev=.012)
            bx(X-.1,X+.4,y0,y1,H-.7,H-.25,'blockwall',bev=.02)
        bx(X-.16,X+.8,y0,y1,H,H+.22,'concrete',bev=.03); fence(g,sd*(X+.4),y0,y1,H+.22)
        bx(X-.75,X-.3,y0,y1,-.3,.1,'concrete',bev=.02)
        for i in range(int((y1-y0)/1.2)): bx(X-.77,X-.28,y0+i*1.2+.01,y0+i*1.2+1.19,.1,.16,'concrete',bev=.012)
        for k,z in enumerate((2.9,3.02,3.12)): g.cyl((sd*(X-.12 if kind=='B' else X-.27),y0,z),(sd*(X-.12 if kind=='B' else X-.27),y1,z),.028-.005*k,'cable',6)
        bx(X+.8,X+9,y0,y1,H-.2,H+.02,'slab')
    if kind=='A': g.box(-5.6,-5.592,6.3,17.7,.35,4.6,'mural',uv=lambda p,n:((p.y-6.3)/11.4,(p.z-.35)/4.25)); g.box(5.592,5.6,18.3,29.7,.35,4.6,'mural',uv=lambda p,n:(1-(p.y-18.3)/11.4,(p.z-.35)/4.25))
def gantry(g,y,h=7.6,x=5.05):
    for sd in(-1,1):
        for dx in(-.13,.13):
            for dy in(-.13,.13): g.box(sd*x+dx-.03,sd*x+dx+.03,y+dy-.03,y+dy+.03,-.2,h,'steel')
        for i in range(9):
            z=.2+i*.82
            for dy in(-.13,.13): g.cyl((sd*x-.13,y+dy,z),(sd*x+.13,y+dy,z+.8),.014,'steel',4)
        g.box(sd*x-.3,sd*x+.3,y-.3,y+.3,-.35,.05,'concrete',.03)
    for dz in(0,.42):
        for dy in(-.13,.13): g.box(-x-.2,x+.2,y+dy-.03,y+dy+.03,h-.06+dz,h+dz,'steel')
    for i in range(16):
        a=-x+i*x/8; g.cyl((a,y,h),(a+x/16,y,h+.4),.016,'steel',4); g.cyl((a+x/16,y,h+.4),(a+x/8,y,h),.016,'steel',4)
    for t in(-LX,0,LX): g.cyl((t,y,h),(t,y,h-.45),.035,'white',8); g.cyl((t,y,h-.45),(t,y,h-.62),.012,'cable',5)
def wires(g,h=6.98):
    for t in(-LX,0,LX): g.cyl((t,0,h),(t,L,h),.011,'cable',5); g.cyl((t,0,h+.62),(t,L,h+.62),.009,'cable',5)
LAMPS={}
def lamp(nm,x,y,z,sx,sy,e,rot=(0,0,0),c=(1,.9,.74)): LAMPS.setdefault(nm,[]).append((x,y,z,sx,sy,e,rot,c))
def tube(g,nm,x,y,z,ln,along,e,ang=0):
    if along: g.box(x-.07,x+.07,y-ln/2,y+ln/2,z,z+.07,'conduit'); g.box(x-.035,x+.035,y-ln/2+.05,y+ln/2-.05,z-.05,z,'lamp')
    lamp(nm,x,y,z-.07,.12,ln,e,(0,ang,0))
def vault(g,y0,y1,X=5.6,sp=3.1,H=7.3):
    n=18; pr=[(X,-.4),(X,sp)]+[(X*math.cos(math.pi*i/n),sp+(H-sp)*math.sin(math.pi*i/n)) for i in range(1,n)]+[(-X,sp),(-X,-.4)]
    g.ext(pr,y0,y1,'blockwall',smooth=False,step=3); r=.24; pi=[(x*(1-r/X),z-(r*.9 if z>sp else 0)) for x,z in pr]
    for i in range(int(round((y1-y0)/3))):
        y=y0+1.5+i*3; g.ext(pi,y-.2,y+.2,'concrete'); 
        for yy,fl in((y-.2,0),(y+.2,1)):
            a=[g.bm.verts.new((p[0],yy,p[1])) for p in pr]; b=[g.bm.verts.new((p[0],yy,p[1])) for p in pi]
            g.fin([g.bm.faces.new((a[j],a[j+1],b[j+1],b[j]) if not fl else (b[j],b[j+1],a[j+1],a[j])) for j in range(len(pr)-1)],'concrete')
    for sd in(-1,1):
        g.box(min(sd*4.75,sd*5.6),max(sd*4.75,sd*5.6),y0,y1,-.3,.22,'concrete',.02)
        for k in range(5): z=1.7+k*.13; g.cyl((sd*5.3,y0,z),(sd*5.3,y1,z),.022+.012*(k%2),'cable',6)
        g.cyl((sd*5.26,y0,2.75),(sd*5.26,y1,2.75),.075,'steel',10)
def tunnel(g,nm,y0=0,y1=L):
    vault(g,y0,y1)
    for i in range(int((y1-y0)/6)):
        y=y0+3+i*6
        for sd in(-1,1): tube(g,nm,sd*4.85,y,3.75,1.5,True,34,sd*.9)
def portal(g,nm,y,sgn):
    X=5.6; H=9.2; n=18; pr=[(X,-.4),(X,3.1)]+[(X*math.cos(math.pi*i/n),3.1+4.2*math.sin(math.pi*i/n)) for i in range(1,n)]+[(-X,3.1),(-X,-.4)]
    for d,ov in((0,0),(.75*sgn,0)):
        vs=[g.bm.verts.new((p[0],y-d,p[1])) for p in pr]; o=[g.bm.verts.new((max(-9,min(9,p[0]*(1.7 if abs(p[0])>.01 else 1))),y-d,(H if p[1]>3.2 else p[1]))) for p in pr]
        g.fin([g.bm.faces.new((vs[j],vs[j+1],o[j+1],o[j]) if (d==0)==(sgn>0) else (o[j],o[j+1],vs[j+1],vs[j])) for j in range(len(pr)-1)],'blockwall')
    g.ext(pr,min(y,y-.75*sgn),max(y,y-.75*sgn),'concrete'); g.box(-9,9,min(y-.95*sgn,y+.1*sgn),max(y-.95*sgn,y+.1*sgn),H,H+.4,'concrete',.04); g.box(-9,9,min(y,y+sgn*8),max(y,y+sgn*8),7.6,H-.1,'slab')
def station(g,nm):
    X=8.6;H=7.3
    for sd in(-1,1):
        def bx(a,b,*r,**k): return g.box(min(sd*a,sd*b),max(sd*a,sd*b),*r,**k)
        bx(4.62,X,0,L,.83,1.05,'concrete'); bx(4.95,X,0,L,-.4,.83,'blockwall'); bx(4.62,5.12,0,L,1.05,1.062,'yellow'); bx(4.6,4.64,0,L,.95,1.055,'white')
        bx(X,X+.3,0,L,1.05,H,'tile'); bx(X-.02,X,0,L,3.25,3.75,'band'); bx(X-.05,X,0,L,1.05,1.3,'dark',bev=.01); bx(X-.05,X,0,L,3.75,3.8,'conduit')
        for i in range(6):
            y=3+i*6; g.cyl((sd*6.35,y,1.05),(sd*6.35,y,H-.75),.21,'white',20); g.cyl((sd*6.35,y,1.05),(sd*6.35,y,1.35),.225,'dark',20); g.box(-X,X,y-.2,y+.2,H-.75,H-.1,'steel',.02); g.cyl((sd*6.35,y,H-1.0),(sd*6.35,y,H-.72),.21,'steel',20,r2=.36)
        for i in range(4):
            y=4.5+i*9; bx(X-.09,X-.02,y-1.02,y+1.02,1.75,4.4 if 0 else 3.15,'dark',bev=.012); s_=sd
            bx(X-.1,X-.088,y-.94,y+.94,1.83,3.07,'poster',uv=lambda p,n,y=y,s_=s_:((.5+s_*(p.y-y)/1.88*-1),(p.z-1.83)/1.24))
        for i in range(6): y=i*6+3; tube(g,nm,sd*5.7,y+3 if i<5 else y-2.9,H-1.05,2.6,True,62)
        for z in(5.6,5.85,6.1): g.cyl((sd*(X-.12),0,z),(sd*(X-.12),L,z),.045,'conduit',8)
        g.cyl((sd*7.4,0,H-1.1),(sd*7.4,L,H-1.1),.14,'steel',12)
    g.box(-X-.3,X+.3,0,L,H-.1,H+.1,'concrete')
def bridge(g):
    y0,y1=13,23; H=7.5
    for sd in(-1,1): g.box(min(sd*5.3,sd*7),max(sd*5.3,sd*7),y0,y1,-.4,H,'blockwall',.05)
    for i in range(6): y=y0+.6+i*(y1-y0-1.2)/5; g.box(-7,7,y-.02,y+.02,H,H+.95,'steel'); g.box(-7,7,y-.2,y+.2,H,H+.05,'steel'); 
    g.box(-14,14,y0-.3,y1+.3,H+.95,H+1.3,'concrete',.03)
    for y in(y0-.2,y1+.2): g.box(-14,14,y-.12,y+.12,H+1.3,H+2.25,'slabwall',.02); g.box(-14,14,y-.17,y+.17,H+2.25,H+2.4,'concrete',.02)
def viaduct(g):
    for sd in(-1,1):
        g.box(min(sd*5.6,sd*5.95),max(sd*5.6,sd*5.95),0,L,-1.8,1.0,'slabwall',.03); g.box(min(sd*5.52,sd*6.05),max(sd*5.52,sd*6.05),0,L,1.0,1.14,'concrete',.025)
        for z in(1.42,1.75): g.cyl((sd*5.78,0,z),(sd*5.78,L,z),.024,'conduit',7)
        for i in range(18): g.cyl((sd*5.78,i*2+1,1.14),(sd*5.78,i*2+1,1.77),.026,'conduit',6)
        g.box(min(sd*4.75,sd*5.3),max(sd*4.75,sd*5.3),0,L,-.3,.12,'concrete',.02)
        for k in range(3): g.cyl((sd*5.55,0,.5+k*.12),(sd*5.55,L,.5+k*.12),.025,'cable',6)
def build(nm):
    g=G(); 
    if nm=='cutA': track(g);cut(g,'A');gantry(g,18.0);wires(g)
    if nm=='cutB': track(g);cut(g,'B');gantry(g,18.0);wires(g)
    if nm=='bridge': track(g);cut(g,'A',0,13);cut(g,'A',23,L);bridge(g)
    if nm=='viaduct': track(g);viaduct(g);gantry(g,18.0);wires(g)
    if nm=='tunnel': track(g,1);tunnel(g,nm)
    if nm=='station': track(g,1,5.0);station(g,nm)
    if nm=='portalIn': track(g,1);cut(g,'A',0,18);portal(g,nm,18,1);tunnel(g,nm,18,L)
    if nm=='portalOut': track(g,1);tunnel(g,nm,0,18);portal(g,nm,18,-1);cut(g,'A',18,L)
    return g.obj(nm)
NB={'cutA':('cutB','cutB'),'cutB':('cutA','cutA'),'bridge':('cutB','cutB'),'viaduct':('viaduct','viaduct'),'tunnel':('tunnel','tunnel'),'station':('station','station'),'portalIn':('cutB','tunnel'),'portalOut':('tunnel','cutB')}
SUN=Vector((-math.sin(math.radians(26))*math.cos(math.radians(25)),math.cos(math.radians(26))*math.cos(math.radians(25)),math.sin(math.radians(25))))
def light_setup():
    w=bpy.data.worlds.new('w'); S.world=w; w.use_nodes=True; t=w.node_tree.nodes.new('ShaderNodeTexEnvironment'); t.image=bpy.data.images.load(W+'sky_env.hdr'); bg=w.node_tree.nodes['Background']; w.node_tree.links.new(t.outputs[0],bg.inputs[0])
    l=bpy.data.lights.new('sun','SUN'); l.energy=9; l.color=(1,.78,.53); l.angle=.012; o=bpy.data.objects.new('sun',l); S.collection.objects.link(o); o.rotation_euler=SUN.to_track_quat('Z','Y').to_euler(); return bg,o
def cyc(spp): S.render.engine='CYCLES'; S.cycles.device='CPU'; S.cycles.samples=spp; S.cycles.use_adaptive_sampling=False; S.cycles.max_bounces=5; S.cycles.diffuse_bounces=4; S.cycles.sample_clamp_indirect=6; S.cycles.caustics_reflective=False
def export(objs,fn):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs: o.hide_viewport=False; o.hide_set(False); o.select_set(True)
    bpy.context.view_layer.objects.active=objs[0]
    bpy.ops.export_scene.gltf(filepath=f'{OUT}/{fn}',export_format='GLB',use_selection=True,export_image_format='NONE',export_yup=True,export_animations=False,export_vertex_color='ACTIVE',export_all_vertex_colors=False)
if MODE=='bake':
    import numpy as np
    need=set(ONLY); [need.update(NB[c]) for c in ONLY]; O={c:build(c) for c in sorted(need)}; bg,sun=light_setup(); SZ=1024
    for c in ONLY:
        o=O[c]; bpy.ops.object.select_all(action='DESELECT')
        for q in O.values(): q.hide_render=q is not o
        o.select_set(True); bpy.context.view_layer.objects.active=o; me=o.data; lm=me.uv_layers.new(name='LM'); me.uv_layers.active=lm
        bpy.ops.object.mode_set(mode='EDIT'); bpy.ops.mesh.select_all(action='SELECT'); bpy.ops.uv.smart_project(angle_limit=1.2,island_margin=.0012,area_weight=0,correct_aspect=False,scale_to_bounds=False); bpy.ops.object.mode_set(mode='OBJECT')
        ex=[]
        for i,nb in enumerate(NB[c]): d=bpy.data.objects.new('n',O[nb].data.copy() if nb==c else O[nb].data); d.location.y=L*(i*2-1); S.collection.objects.link(d); ex.append(d)
        for k,nb,dy in[(c,c,0)]+[(c,nb,L*(i*2-1)) for i,nb in enumerate(NB[c])]:
            for x,y,z,sx,sy,e,rot,col in LAMPS.get(nb,[]):
                l=bpy.data.lights.new('a','AREA'); l.shape='RECTANGLE'; l.size=sx; l.size_y=sy; l.energy=e; l.color=col; q=bpy.data.objects.new('a',l); q.location=(x,y+dy,z); q.rotation_euler=rot; S.collection.objects.link(q); ex.append(q)
        arr={}; img=bpy.data.images.new('lm',SZ,SZ,float_buffer=True,alpha=False)
        for m in me.materials: t=m.node_tree.nodes.new('ShaderNodeTexImage'); t.image=img; t.name='LMN'; m.node_tree.nodes.active=t; u=m.node_tree.nodes.new('ShaderNodeUVMap'); u.uv_map='UVMap'; [m.node_tree.links.new(u.outputs[0],n.inputs[0]) for n in m.node_tree.nodes if n.type=='TEX_IMAGE' and n.name!='LMN']
        inside=c in('tunnel','station'); B=S.render.bake; B.margin=5; B.use_clear=True
        jobs=[('sky',44 if not inside else 72,{'DIRECT','INDIRECT'},0,1)]+([] if inside else [('bounce',22,{'INDIRECT'},1,0),('vis',6,{'DIRECT'},1,0)])
        for nm,spp,pf,sn,sk in jobs:
            cyc(spp); sun.hide_render=not sn; bg.inputs[1].default_value=sk
            for q in ex:
                if q.type=='LIGHT': q.hide_render=not sk
            bpy.ops.object.bake(type='DIFFUSE',pass_filter=pf,uv_layer='LM'); a=np.empty(SZ*SZ*4,np.float32); img.pixels.foreach_get(a); arr[nm]=a.reshape(SZ,SZ,4)[::-1,:,:3].copy(); print('BAKED',time.strftime('%T'),c,nm,round(float(arr[nm].mean()),3),flush=True)
        np.savez_compressed(f'{W}lm_{c}.npz',**arr)
        for m in me.materials: 
            for n in[n for n in m.node_tree.nodes if n.name.startswith('LMN') or n.type=='UVMAP']: m.node_tree.nodes.remove(n)
        for q in ex: bpy.data.objects.remove(q)
        export([o],f'c_{c}.glb')
if MODE=='props': exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'props.py')).read())
