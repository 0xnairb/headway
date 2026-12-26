# exec'd by world.py in "props" mode: original metro car, obstacles, pickups, drone, plus decimated CC0 scans
CL=17.5
def aoT(co,n):
    k=1.0
    if co.z<.95: k=.28+.35*max(0,co.z)/.95
    elif co.z<1.35: k=.72+.28*(co.z-.95)/.4
    if n.z<-.5: k*=.45
    return k
def wz(z):
    T=[(.95,1.29),(1.2,1.325),(1.35,1.33),(2.8,1.33),(3.05,1.28),(3.25,1.16),(3.4,.95),(3.5,.5)]
    for (a,b),(c,d) in zip(T,T[1:]):
        if z<=c: return b+(d-b)*(max(z,a)-a)/(c-a)
    return .5
def car(cab):
    g=G(); pr=[(1.29,.95),(1.325,1.02)]; z=1.06
    while z<1.68: pr+=[(1.33,z),(1.33,z+.03),(1.312,z+.045),(1.312,z+.075)]; z+=.09
    pr+=[(1.33,1.72),(1.33,2.72)]
    for k in range(3): z=2.74+k*.07; pr+=[(1.33-.012*k,z),(1.318-.012*k,z+.03),(1.33-.014*k,z+.055)]
    top=[(wz(z_),z_) for z_ in(3.0,3.1,3.2,3.28,3.35,3.4,3.44,3.48)]+[(.3,3.515),(0,3.52)]
    full=pr+top; g.ext(pr,0,CL,'inox',smooth=False); g.ext([(-x,z) for x,z in pr][::-1],0,CL,'inox'); g.ext(top+[(-x,z) for x,z in top[:-1]][::-1],0,CL,'grille',smooth=True)
    P2=full+[(-x,z) for x,z in full[:-1]][::-1]
    for y,fl in((0,1),(CL,0)):
        if y==0 and cab: continue
        c=[g.bm.verts.new((x*.985,y+(.02 if fl else -.02),z)) for x,z in P2]; f=g.bm.faces.new(c if not fl else c[::-1]); g.fin([f],'mask')
        s=-1 if fl else 1; g.box(-.45,.45,y+(-.28 if fl else 0),y+(0 if fl else .28),1.0,3.0,'rubber',.04)
    for sd in(-1,1):
        def bx(a,b,*r,**k): return g.box(min(sd*a,sd*b),max(sd*a,sd*b),*r,**k)
        gu=lambda p,n:((p.y%6)/6,(p.z-1.0)/2.2)
        ds=[2.9,8.75,14.6]
        for y in ds:
            bx(1.30,1.337,y-.74,y+.74,.98,2.84,'rubber',.01)
            for h in(-1,1):
                a,b=sorted((y+h*.012,y+h*.70)); bx(1.31,1.346,a,b,1.0,2.8,'paint',.008); bx(1.32,1.351,a+.1,b-.1,1.72,2.62,'rubber',.01); bx(1.33,1.354,a+.13,b-.13,1.75,2.59,'glass',uv=gu)
            bx(1.3,1.36,y-.8,y+.8,2.86,2.9,'inox',.008); bx(1.2,1.42,y-.72,y+.72,.9,.95,'grille')
        for a,b in((3.85,5.7),(5.95,7.8),(9.7,11.55),(11.8,13.65),(.75,1.95),(15.55,16.9)):
            bx(1.31,1.337,a-.05,b+.05,1.80,2.68,'rubber',.012); bx(1.32,1.341,a,b,1.85,2.63,'glass',uv=gu)
        for a,b in((0.05,2.1),(3.7,7.95),(9.55,13.8),(15.4,CL-.05)): bx(1.3,1.334,a,b,1.70,1.78,'paint')
        bx(1.29,1.36,8.0,8.02,2.2,2.5,'conduit')
        for a,b,h in((4.6,7.0,.42),(7.2,9.6,.35),(9.9,12.6,.45)): bx(.62,1.2,a,b,h,.95,'dark',.03); [bx(1.2,1.215,a+.15+i*.28,a+.33+i*.28,h+.12,.8,'grille') for i in range(int((b-a-.2)/.28))]
        for by in(2.5,CL-2.5):
            bx(.86,1.0,by-1.35,by+1.35,.36,.58,'dark',.04)
            for w in(-.95,.95): g.cyl((sd*.64,by+w,.42),(sd*.80,by+w,.42),.42,'rust',20); g.cyl((sd*.80,by+w,.42),(sd*1.06,by+w,.42),.13,'dark',10)
            for w in(-.3,.3): g.cyl((sd*.93,by+w,.5),(sd*.93,by+w,.92),.1,'rubber',10)
    g.box(-.7,.7,.4,CL-.4,.5,.95,'dark')
    for a in(3.2,10.6):
        g.box(-.72,.72,a,a+3.4,3.49,3.6,'grille',.035)
        for i in range(15): g.box(-.6,.6,a+.2+i*.21,a+.3+i*.21,3.6,3.612,'dark')
    for i in range(12): 
        y=.9+i*1.43
        if not(3<y<6.8 or 10.4<y<14.2): g.box(-1.0,1.0,y,y+.04,3.44,3.53,'grille')
    if cab:
        U=[0,.08,.16,.24,.32,.4,.5,.58,.65,.72,.8,.86,.9,.94,.97,.99,1]; U=[-u for u in U[:0:-1]]+U; Z=[.62,.8,.95,1.05,1.2,1.35,1.4,1.46,1.5,1.62,1.75,1.9,2.02,2.15,2.3,2.45,2.6,2.75,2.88,2.96,3.03,3.1,3.17,3.24,3.31,3.38,3.44,3.5]
        def Bz(z): return .62 if z<1.75 else .62-.40*((z-1.75)/1.75)**1.35
        V=[[g.bm.verts.new((u*wz(z)*(1 if z>.95 else .97),-Bz(z)*(1-abs(u)**5),z)) for u in U] for z in Z]; groups={}
        for i in range(len(Z)-1):
            for j in range(len(U)-1):
                u=(abs(U[j])+abs(U[j+1]))/2; z=(Z[i]+Z[i+1])/2
                m='glass' if u<.86 and 2.02<z<2.96 else 'sign' if u<.5 and 3.03<z<3.24 else 'head' if .58<u<.8 and 1.5<z<1.62 else 'tail' if .58<u<.8 and 1.4<z<1.46 else 'paint' if (z<1.35 or u>.9 and z<2.0) else 'mask'
                groups.setdefault(m,[]).append(g.bm.faces.new((V[i][j],V[i][j+1],V[i+1][j+1],V[i+1][j])))
        for m,fs in groups.items(): g.fin(fs,m,(lambda p,n:(p.x/wz(p.z)+.5,(p.z-3.03)/.21)) if m=='sign' else (lambda p,n:(p.x/6+.5,(p.z-1.0)/2.2)) if m=='glass' else None,True)
        for sd in(-1,1): g.cyl((sd*.2,-.63,2.06),(sd*.62,-.6,2.5),.012,'rubber',5); g.cyl((sd*.62,-.6,2.5),(sd*.62,-.57,2.72),.02,'rubber',4)
        for k in range(3): g.box(-.62,.62,-.76+.02*k,-.55,.80+k*.06,.835+k*.06,'dark',.008)
        g.box(-.14,.14,-1.0,-.4,.5,.72,'dark',.04); g.box(-.2,.2,-1.05,-.95,.44,.78,'rust',.03); g.box(-1.05,1.05,-.5,-.35,.22,.62,'dark',.05)
    return g.obj('car_cab' if cab else 'car_mid',aoT)
def hz(p,n): return ((p.x+1.4)/2.8,p.z*2)
def low():
    g=G()
    for x in(-1.05,1.05):
        for s in(-1,1): g.cyl((x,s*.34,0),(x,s*.03,1.0),.024,'steel',8); g.box(x-.05,x+.05,s*.34-.06,s*.34+.06,0,.03,'rubber')
        g.cyl((x,-.2,.4),(x,.2,.4),.016,'steel',6)
        g.cyl((x,0,1.0),(x,0,1.06),.05,'dark',12); g.cyl((x,0,1.06),(x,0,1.18),.062,'amber',16,r2=.05)
    for a,b in((.62,.9),(.24,.5)): g.box(-1.3,1.3,-.21 if b<.6 else -.105,-.175 if b<.6 else -.07,a,b,'hazard',.006,uv=lambda p,n,a=a,b=b:((p.x+1.3)/2.6,(p.z-a)/(b-a)))
    for x in(-.8,.85): g.box(x-.22,x+.22,.1,.36,0,.12,'rubber',.03)
    return g.obj('ob_low')
def high():
    g=G()
    for x in(-1.38,1.38):
        g.box(x-.06,x+.06,-.06,.06,0,2.9,'steel',.008); g.box(x-.2,x+.2,-.32,.32,0,.05,'steel',.01)
        for s in(-1,1): g.cyl((x,s*.3,.05),(x,0,1.0),.02,'steel',6)
    g.box(-1.46,1.46,-.07,.07,2.82,2.94,'steel',.01)
    g.box(-1.3,1.3,-.03,.03,1.28,1.62,'hazard',.008,uv=lambda p,n:((p.x+1.3)/2.6,(p.z-1.28)/.34)); g.box(-1.3,1.3,-.03,.03,2.2,2.5,'hazard',.008,uv=lambda p,n:((p.x+1.3)/2.6,(p.z-2.2)/.3))
    g.box(-1.3,1.3,-.012,.012,1.66,2.16,'mask',.004)
    for x in(-1.1,0,1.1): g.cyl((x,0,1.6),(x,0,2.84),.011,'conduit',5)
    for x in(-1.0,1.0): g.cyl((x,-.05,1.45),(x,-.12,1.45),.07,'amber',16)
    return g.obj('ob_high')
def timber():
    g=G(); r=random.Random(3)
    for l in range(3):
        for i in range(4-l): y=(i-(3-l)/2)*.3; a=r.uniform(-.03,.03); g.box(-1.28+a,1.28+a,y-.13,y+.13,l*.27+.02,l*.27+.26,'wood',.018,rot=Matrix.Rotation(r.uniform(-.02,.02),3,'Z'))
    for x in(-.8,.8): g.box(x-.03,x+.03,-.62,.62,.0,.02,'steel'); g.cyl((x,-.5,.02),(x,0,.86),.012,'yellow',5); g.cyl((x,0,.86),(x,.5,.02),.012,'yellow',5)
    return g.obj('ob_timber')
def ramp():
    g=G(); LN=7.6; H=3.58; a=math.atan2(H,LN)
    n=int(LN/.4)
    g.ext([(-1.18,0),(1.18,0)],0,.01,'plate')
    vs=[[g.bm.verts.new((x,y,H*y/LN+.03)) for x in(-1.18,1.18)] for y in(0,LN)]; g.fin([g.bm.faces.new((vs[0][0],vs[0][1],vs[1][1],vs[1][0]))],'plate')
    for sd in(-1,1):
        v=[g.bm.verts.new((sd*x,y,H*y/LN+dz)) for x,y,dz in((1.18,0,-.12),(1.18,LN,-.12),(1.18,LN,.12),(1.18,0,.12))]; w=[g.bm.verts.new(q.co+Vector((sd*.06,0,0))) for q in v]
        g.fin([g.bm.faces.new(f if sd<0 else f[::-1]) for f in((w[3],w[2],w[1],w[0]),(v[2],v[3],w[3],w[2]),(v[0],v[1],w[1],w[0]),(v[0],v[1],v[2],v[3]))],'yellow')
        for i in range(1,6): y=i*LN/5.2; z=H*y/LN; g.box(sd*1.1-.05,sd*1.1+.05,y-.05,y+.05,0,z,'steel'); 
        for i in range(1,5): y=i*LN/5.2; y2=(i+1)*LN/5.2; g.cyl((sd*1.1,y,0),(sd*1.1,y2,H*y2/LN),.022,'steel',5)
    for i in range(1,19): y=i*.4; z=H*y/LN+.035; g.box(-1.12,1.12,y-.015,y+.015,z,z+.018,'steel')
    return g.obj('ramp')
def token():
    g=G(); n=40; Ro,Ri=.27,.205; t=.028
    for a,b in((Ro,Ri),):
        g2=[(math.cos(2*math.pi*i/n),math.sin(2*math.pi*i/n)) for i in range(n)]
        rg=[(b,-t),(b+.012,-t-.01),(a-.012,-t-.01),(a,-t+.006),(a,t-.006),(a-.012,t+.01),(b+.012,t+.01),(b,t)]
        V=[[g.bm.verts.new((c*r,y,s*r)) for r,y in rg] for c,s in g2]
        g.fin([g.bm.faces.new((V[i][j],V[(i+1)%n][j],V[(i+1)%n][(j+1)%8],V[i][(j+1)%8])) for i in range(n) for j in range(8)],'brass',None,True)
    for x in(-.085,.085): g.box(x-.028,x+.028,-.018,.018,-.187,.187,'brass',.006)
    g.box(-.085,.085,-.018,.018,-.028,.028,'brass',.004); return g.obj('token')
def coil():
    g=G()
    for k in range(7):
        n=26; R0=.17; r=.027; z=-.18+k*.06; V=[[g.bm.verts.new(((R0+r*math.cos(b*math.pi/3))*math.cos(2*math.pi*i/n),(R0+r*math.cos(b*math.pi/3))*math.sin(2*math.pi*i/n),z+r*math.sin(b*math.pi/3))) for b in range(6)] for i in range(n)]
        g.fin([g.bm.faces.new((V[i][j],V[(i+1)%n][j],V[(i+1)%n][(j+1)%6],V[i][(j+1)%6])) for i in range(n) for j in range(6)],'copper',None,True)
    g.cyl((0,0,-.3),(0,0,.3),.1,'inox',24); g.cyl((0,0,-.3),(0,0,-.24),.22,'dark',24); g.cyl((0,0,.24),(0,0,.3),.22,'dark',24); return g.obj('pw_coil')
def hat():
    g=G(); n=28; V=[[g.bm.verts.new((.2*math.cos(p)*math.cos(2*math.pi*i/n)*(.9),.2*math.cos(p)*math.sin(2*math.pi*i/n)*1.12,.2*math.sin(p)*.95)) for p in(0,.25,.5,.75,1,1.25,1.5)] for i in range(n)]
    g.fin([g.bm.faces.new((V[i][j],V[(i+1)%n][j],V[(i+1)%n][j+1],V[i][j+1])) for i in range(n) for j in range(6)],'yellow',None,True); g.cyl((0,-.05,-.012),(0,-.05,.012),.25,'yellow',28); g.box(-.022,.022,-.2,.2,.15,.205,'yellow',.02); g.box(-.05,.05,-.235,-.2,.05,.12,'amber',.008); return g.obj('pw_hat')
def card():
    g=G(); g.box(-.2,.2,-.012,.012,-.28,.28,'mask',.012); g.box(-.18,.18,-.016,.016,-.26,.26,'poster',uv=lambda p,n:(p.x/.36+.5,p.z/.52+.5)); return g.obj('pw_card')
def drone():
    g=G(); g.box(-.24,.24,-.36,.36,-.07,.09,'mask',.05,seg=3); g.box(-.17,.17,-.42,-.1,-.12,-.02,'dark',.03,seg=2); g.cyl((0,-.4,-.09),(0,-.47,-.1),.085,'head',20); g.cyl((0,-.36,-.09),(0,-.44,-.1),.11,'conduit',20); g.box(-.2,.2,.33,.375,.0,.03,'tail'); g.box(-.245,.245,-.3,-.05,.03,.05,'amber')
    for sx in(-1,1):
        for sy in(-1,1):
            c=(sx*.62,sy*.5,.06); g.cyl((sx*.18,sy*.2,.02),c,.03,'mask',8); g.cyl((c[0],c[1],-.02),(c[0],c[1],.12),.05,'dark',12); n=20
            V=[[g.bm.verts.new((c[0]+r*math.cos(2*math.pi*i/n),c[1]+r*math.sin(2*math.pi*i/n),z)) for r,z in((.31,.04),(.34,.04),(.34,.11),(.31,.11))] for i in range(n)]; g.fin([g.bm.faces.new((V[i][j],V[(i+1)%n][j],V[(i+1)%n][(j+1)%4],V[i][(j+1)%4])) for i in range(n) for j in range(4)],'mask')
    return g.obj('drone')
def signal():
    g=G(); g.cyl((0,0,0),(0,0,3.6),.06,'conduit',10); g.box(-.17,.17,-.1,.1,3.0,3.95,'mask',.03); g.cyl((0,-.1,3.7),(0,-.16,3.7),.09,'dark',16,caps=False); g.cyl((0,-.1,3.3),(0,-.16,3.3),.09,'dark',16,caps=False); g.cyl((0,-.09,3.3),(0,-.115,3.3),.075,'amber',16); g.box(-.2,.2,-.2,.2,0,.08,'concrete',.02); return g.obj('signal')
def bench():
    g=G()
    for i in range(4): g.box(-.95,.95,-.22+i*.115,-.125+i*.115,.44,.475,'wood',.008)
    for i in range(3): g.box(-.95,.95,.25,.28,.55+i*.125,.65+i*.125,'wood',.008)
    for x in(-.75,.75): g.box(x-.03,x+.03,-.2,.24,.38,.44,'dark',.01); g.box(x-.03,x+.03,-.02,.05,0,.4,'dark',.01); g.box(x-.03,x+.03,.24,.29,.4,.95,'dark',.01); g.box(x-.05,x+.05,-.2,.25,0,.03,'dark',.008)
    return g.obj('bench')
export([car(1),car(0),low(),high(),timber(),ramp(),token(),coil(),hat(),card(),drone(),signal(),bench()],'props.glb')
print('PROPS',{o.name:sum(len(p.vertices)-2 for p in o.data.polygons) for o in S.objects if o.type=='MESH'})
# decimated CC0 scans, textures embedded
keep=[]
def ph(nm,out,ratio,sz,pick=None):
    b=set(bpy.data.objects); bi=set(bpy.data.images); bpy.ops.import_scene.gltf(filepath=f'{W}mod/{nm}/{nm}.gltf'); ob=sorted([o for o in bpy.data.objects if o not in b and o.type=='MESH'],key=lambda o:o.name)
    if pick is not None: ob=[ob[i] for i in pick if i<len(ob)]
    for i in bpy.data.images:
        if i not in bi and i.size[0]>sz: i.scale(sz,sz)
    for k,o in enumerate(ob):
        mw=o.matrix_world.copy(); o.parent=None; o.matrix_world=mw; bpy.ops.object.select_all(action='DESELECT'); o.select_set(True); bpy.context.view_layer.objects.active=o
        if ratio<1: m=o.modifiers.new('d','DECIMATE'); m.ratio=ratio; bpy.ops.object.modifier_apply(modifier='d')
        bpy.ops.object.transform_apply(location=False,rotation=True,scale=True); c=[o.matrix_world@Vector(v) for v in o.bound_box]; o.location=(o.location.x-(min(v.x for v in c)+max(v.x for v in c))/2,o.location.y-(min(v.y for v in c)+max(v.y for v in c))/2,o.location.z-min(v.z for v in c)); bpy.ops.object.transform_apply(location=True); o.name=out+(str(k) if len(ob)>1 else ''); keep.append(o); print('PH',o.name,len(o.data.polygons),[round(x,2) for x in o.dimensions])
ph('concrete_road_barrier','ob_block',.045,1024); ph('utility_box_01','ubox',.6,512); ph('barrel_03','barrel',1,512); ph('shrub_04','shrub',.3,512,[0,2]); ph('weed_plant_02','weed',.4,512,[0,1])
bpy.ops.object.select_all(action='DESELECT'); [o.select_set(True) for o in keep]; bpy.context.view_layer.objects.active=keep[0]
bpy.ops.export_scene.gltf(filepath=f'{OUT}/scans.glb',export_format='GLB',use_selection=True,export_image_format='WEBP',export_image_quality=80,export_yup=True,export_animations=False)
# preview render
S.render.engine='CYCLES'; S.cycles.samples=20; S.cycles.use_denoising=True; S.render.resolution_x=1500; S.render.resolution_y=520; bg,sun=light_setup(); S.view_settings.view_transform='AgX'
for i,o in enumerate([o for o in S.objects if o.type=='MESH']):
    n=o.name
    if n=='car_cab': o.location=(-1.8,2,0)
    elif n=='car_mid' : o.location=(2.2,9,0)
    elif n.startswith(('shrub','weed')): o.location=(6.5+(i%4),4+(i%3),0)
    else: k=[q for q in('ob_low','ob_high','ob_timber','ramp','token','pw_coil','pw_hat','pw_card','drone','signal','bench','ob_block','ubox','barrel')].index(n); o.location=((k%7)*2.9-6.5,-1.2-(k//7)*2.6+(3 if n=='ramp' else 0),1.0 if n in('token','pw_coil','pw_hat','pw_card','drone') else 0)
    if n in('token','pw_coil','pw_hat','pw_card'): o.scale=(2,2,2)
gr=G(); gr.box(-30,30,-20,60,-.1,-.01,'slab'); gr.obj('gr'); sun.rotation_euler=(math.radians(50),0,math.radians(-35))
c=bpy.data.objects.new('c',bpy.data.cameras.new('c')); S.collection.objects.link(c); S.camera=c; c.location=(1.5,-13.5,4.2); c.rotation_euler=(Vector((1.0,0,1.2))-c.location).to_track_quat('-Z','Y').to_euler(); c.data.lens=30; S.render.filepath=W+'props.jpg'; S.render.image_settings.file_format='JPEG'; S.view_settings.exposure=-1; bpy.ops.render.render(write_still=True)
