# Builds a rigged runner GLB: Rocketbox avatar (MIT) + CMU mocap (retargeted) + original courier pack
import bpy,sys,math,numpy as np,os
from mathutils import Matrix,Quaternion,Vector
name,pre,out,pack=sys.argv[sys.argv.index('--')+1:][:4]
W='/tmp/w/'
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=f'{W}rb/{name}.fbx')
arm=[o for o in bpy.data.objects if o.type=='ARMATURE'][0]; mesh=[o for o in bpy.data.objects if o.type=='MESH'][0]
for o in list(bpy.data.objects):
    if o not in(arm,mesh): bpy.data.objects.remove(o)
mw=mesh.matrix_world.copy(); mesh.parent=None; mesh.matrix_world=mw
if arm.animation_data: arm.animation_data_clear()
bpy.ops.object.select_all(action='DESELECT')
for o in(arm,mesh): o.select_set(True)
bpy.context.view_layer.objects.active=arm
bpy.ops.object.transform_apply(location=True,rotation=True,scale=True)
mesh.parent=arm
# ---------- BVH ----------
def bvh(fn):
    L=open(fn).read().split('\n'); J=[];st=[];i=0;end=False
    while not L[i].startswith('MOTION'):
        t=L[i].split()
        if t:
            if t[0] in('ROOT','JOINT'): J.append(dict(n=t[1],p=st[-1] if st else -1,c=[])); st.append(len(J)-1)
            elif t[0]=='End': st.append(-9)
            elif t[0]=='}': st.pop()
            elif t[0]=='OFFSET' and st[-1]!=-9: J[st[-1]]['o']=np.array(list(map(float,t[1:4])))
            elif t[0]=='CHANNELS': J[st[-1]]['c']=t[2:]
        i+=1
    D=np.array([list(map(float,l.split())) for l in L[i+3:] if l.strip()])
    return J,D
C=np.array([[1,0,0],[0,0,-1],[0,1,0]],float) # y-up -> z-up
def rot(ax,a):
    c,s=np.cos(a),np.sin(a);o=np.zeros_like(a);e=np.ones_like(a)
    M={'X':[[e,o,o],[o,c,-s],[o,s,c]],'Y':[[c,o,s],[o,e,o],[-s,o,c]],'Z':[[c,-s,o],[s,c,o],[o,o,e]]}[ax]
    return np.moveaxis(np.array(M),-1,0)
def fk(J,D):
    G=[];Pp=[];k=0
    for j in J:
        R=np.tile(np.eye(3),(len(D),1,1));T=np.tile(j['o'],(len(D),1))
        for c in j['c']:
            v=D[:,k];k+=1
            if c.endswith('rotation'): R=R@rot(c[0],np.radians(v))
            else: T[:,'XYZ'.index(c[0])]=v
        if j['p']<0: G.append(R);Pp.append(T)
        else: G.append(G[j['p']]@R);Pp.append(Pp[j['p']]+np.einsum('nij,j->ni',G[j['p']],j['o']))
    n={j['n']:i for i,j in enumerate(J)}
    return n,[C@g@C.T for g in G],[p@C.T for p in Pp],{j['n']:C@j['o'] for j in J}
MAP={'Pelvis':'Hips','Spine':'LowerBack','Spine1':'Spine','Spine2':'Spine1','Neck':'Neck1','Head':'Head'}
for s,S in(('L','Left'),('R','Right')):
    MAP.update({f'{s} Clavicle':S+'Shoulder',f'{s} UpperArm':S+'Arm',f'{s} Forearm':S+'ForeArm',f'{s} Hand':S+'Hand',f'{s} Thigh':S+'UpLeg',f'{s} Calf':S+'Leg',f'{s} Foot':S+'Foot'})
CH={'UpperArm':'Forearm','Forearm':'Hand','Thigh':'Calf','Calf':'Foot'}
SC={'Arm':'ForeArm','ForeArm':'Hand','UpLeg':'Leg','Leg':'Foot'}
B={b.name[6:]:b for b in arm.data.bones}
rest={k:np.array(B[k].matrix_local.to_3x3()) for k in MAP}
def align(a,b):
    q=Vector(a).normalized().rotation_difference(Vector(b).normalized()); return np.array(q.to_matrix())
order=[b.name[6:] for b in arm.data.bones if b.name[6:] in MAP]
hipH=B['L Thigh'].head_local.z
FPS=30; bpy.context.scene.render.fps=FPS
def solve(fn,t0,t1,yawfix=True):
    J,D=bvh(f'{W}bvh/{fn}.bvh'); n,G,Pp,off=fk(J,D[1:])
    A={}
    for k,s in MAP.items():
        p=k.split()[-1]; A[k]=np.eye(3)
        if p in CH:
            side=k[0]; S='Left' if side=='L' else 'Right'; sc=S+SC[s[len(S):]]
            A[k]=align(np.array(B[f'{side} {CH[p]}'].head_local-B[k].head_local),off[sc])
    root=Pp[n['Hips']]; N=len(root); a,b=int(t0*N),min(N-1,int(t1*N)) if t1<=1 else N-1
    d=root[b]-root[a]; yaw=math.atan2(d[0],-d[1]); Y=np.array(Matrix.Rotation(-yaw,3,'Z')) if yawfix else np.eye(3)
    scl=hipH/np.median(root[:,2])
    idx=np.arange(a,b+1,4); root=(root[idx]@Y.T)*scl
    Q={k:np.einsum('ij,njk->nik',Y,G[n[s]][idx])@A[k]@rest[k] for k,s in MAP.items()}
    return Q,root
def lin(root):
    t=np.linspace(0,1,len(root))[:,None]; r=root.copy(); r[:,:2]-=root[0,:2]+(root[-1,:2]-root[0,:2])*t; return r
ad=arm.animation_data_create()
for pb in arm.pose.bones: pb.rotation_mode='QUATERNION'
info={}
def write(cn,Q,root,keepY=False):
    act=bpy.data.actions.new(cn); ad.action=act; n=len(root); last={}
    for f in range(n):
        for k in order:
            pb=arm.pose.bones[B[k].name]; p=pb.parent; pk=p.name[6:] if p else None
            if pk: q=np.linalg.inv(np.linalg.inv(rest[pk])@rest[k])@(np.linalg.inv(Q[pk][f])@Q[k][f])
            else: q=np.linalg.inv(rest[k])@Q[k][f]
            q=Matrix(q).to_quaternion()
            if k in last and last[k].dot(q)<0: q.negate()
            last[k]=q; pb.rotation_quaternion=q; pb.keyframe_insert('rotation_quaternion',frame=f)
            if not pk:
                pb.location=Vector(np.linalg.inv(rest[k])@(root[f]-np.array(B[k].head_local))); pb.keyframe_insert('location',frame=f)
    ad.action=None; t=ad.nla_tracks.new(); t.name=cn; s=t.strips.new(cn,0,act); s.name=cn; info[cn]=n
def blendloop(Q,root,m):
    n=len(root)-m
    for k in Q:
        for i in range(m):
            w=(i+1)/(m+1); a=Matrix(Q[k][n+i]).to_quaternion(); b=Matrix(Q[k][i]).to_quaternion(); Q[k][i]=np.array(a.slerp(b,w).to_matrix())
        Q[k]=np.concatenate([Q[k][:n],Q[k][:1]])
    for i in range(m): w=(i+1)/(m+1); root[i]=root[n+i]*(1-w)+root[i]*w
    return Q,np.concatenate([root[:n],root[:1]])
# run loop: best self-matching window
def loop(cn,fn,lo,hi):
    Q,r=solve(fn,.05,.97); best=(9e9,0,0); K=['L Thigh','R Thigh','L Calf','R Calf','L UpperArm','R UpperArm']
    for a in range(0,len(r)-lo-4):
        for p in range(lo,min(hi,len(r)-a-4)):
            e=sum(np.abs(Q[k][a+j]-Q[k][a+p+j]).sum() for k in K for j in(0,1,2,3))
            if e<best[0]: best=(e,a,p)
    e,a,p=best; Q={k:v[a:a+p+4].copy() for k,v in Q.items()}; r=lin(r[a:a+p+1]); r=np.concatenate([r[:-1],r[:4]]); r[:,:2]-=r[:,:2].mean(0)
    write(cn,*blendloop(Q,r,4)); print('LOOP',cn,fn,'err',round(e,2),'frames',p)
loop('run','09_01',15,26)
def seg(cn,fn,mode,pre_,post):
    Q,r=solve(fn,0,1); z=r[:,2]; m=int(np.argmax(z[8:-8])+8) if mode=='max' else int(np.argmin(z[8:-8])+8)
    a,b=max(0,m-pre_),min(len(z)-1,m+post); r=lin(r[a:b+1]); r[:,:2]-=r[:,:2].mean(0); write(cn,{k:v[a:b+1] for k,v in Q.items()},r)
    print('SEG',cn,fn,'peak',m,'of',len(z),'z',round(z[m],2),'med',round(float(np.median(z)),2))
seg('jump','127_26','max',9,10); seg('jump2','127_27','max',9,10); seg('roll','128_09','min',10,13); seg('dive','127_23','min',11,13); seg('duck','127_30','min',9,10)
# hang pose + idle from a neutral stance
Q,r=solve('02_03',0,1); Q={k:np.repeat(rest[k][None],24,0) for k in MAP}; r=np.tile(np.array(B['Pelvis'].head_local),(24,1))
def turn(k,ax,deg,f=slice(None)):
    M=np.array(Matrix.Rotation(math.radians(deg),3,ax)); Q[k][f]=M@Q[k][f]
def limb(side,chain,ax,deg,f=slice(None)):
    for c in chain: turn(f'{side} {c}',ax,deg,f)
base={k:v.copy() for k,v in Q.items()}
for s,sg in(('L',1),('R',-1)):
    limb(s,['UpperArm','Forearm','Hand'],'Y',-sg*118); limb(s,['Thigh','Calf','Foot'],'X',-14 if s=='L' else 10); limb(s,['Calf','Foot'],'X',32)
write('hang',Q,r)
Q={k:v.copy() for k,v in base.items()}
for f in range(24):
    b=math.sin(f/23*2*math.pi)
    for k in('Spine1','Spine2','Neck','Head','L Clavicle','R Clavicle','L UpperArm','R UpperArm','L Forearm','R Forearm','L Hand','R Hand'): turn(k,'X',1.2*b,f)
    for s,sg in(('L',1),('R',-1)):
        limb(s,['UpperArm','Forearm','Hand'],'Y',sg*(38+1.5*b),f); limb(s,['Forearm','Hand'],'X',-14,f); limb(s,['Thigh','Calf','Foot'],'Y',-sg*4,f)
write('idle',Q,r)
for pb in arm.pose.bones: pb.rotation_quaternion=(1,0,0,0); pb.location=(0,0,0)
# ---------- pack ----------
def mat(n,c,r,m=0,e=None):
    M=bpy.data.materials.new(n); M.use_nodes=True; b=M.node_tree.nodes['Principled BSDF']; b.inputs['Base Color'].default_value=(*c,1); b.inputs['Roughness'].default_value=r; b.inputs['Metallic'].default_value=m
    if e: b.inputs['Emission Color'].default_value=(*e,1); b.inputs['Emission Strength'].default_value=2
    return M
if pack=='1':
    s2=B['Spine2'].head_local; ys=[v.co.y for v in mesh.data.vertices if abs(v.co.x)<.08 and abs(v.co.z-s2.z)<.12]; by=max(ys); top=B['Neck'].head_local.z
    parts=[]
    def box(n,c,s,M,bev=.02,seg_=3,sub=0):
        bpy.ops.mesh.primitive_cube_add(size=1,location=c); o=bpy.context.object; o.name=n; o.scale=s; bpy.ops.object.transform_apply(location=False,scale=True)
        m=o.modifiers.new('b','BEVEL'); m.width=bev; m.segments=seg_; o.data.materials.append(M); bpy.ops.object.shade_smooth(); bpy.ops.object.modifier_apply(modifier='b'); parts.append(o); return o
    fab=mat('pack_fabric',(.72,.17,.025),.62); blk=mat('pack_black',(.018,.019,.021),.7); ref=mat('pack_reflect',(.75,.78,.78),.28,.35); led=mat('pack_led',(.9,.1,.02),.3,0,(1,.16,.03))
    zc=top-.26; yc=by+.085
    b=box('body',(0,yc,zc),(.31,.17,.44),fab,.05,5)
    for v in b.data.vertices:
        k=(v.co.z/.22); v.co.x*=1-.07*max(0,k); v.co.y+=.012*math.cos(v.co.x*9)*(1 if v.co.y>0 else 0); v.co.x+=.004*math.sin(v.co.z*37); v.co.y+=.005*math.sin(v.co.z*29+v.co.x*17)
    box('roll',(0,yc+.005,zc+.235),(.29,.12,.07),fab,.034,5); box('strapv',(0,yc+.092,zc+.03),(.045,.012,.47),blk,.004,2)
    box('buckle',(0,yc+.101,zc+.11),(.06,.016,.04),blk,.006,2); box('ref',(0,yc+.09,zc-.075),(.27,.012,.035),ref,.004,2); box('pocket',(0,yc+.075,zc-.15),(.25,.05,.13),blk,.02,4)
    box('led',(0,yc+.104,zc-.12),(.07,.008,.018),led,.003,2); box('base',(0,yc-.002,zc-.215),(.3,.165,.04),blk,.018,3)
    for sg in(-1,1):
        cu=bpy.data.curves.new('s','CURVE'); cu.dimensions='3D'; sp=cu.splines.new('BEZIER'); fr=min(v.co.y for v in mesh.data.vertices if abs(v.co.x-sg*.11)<.03 and abs(v.co.z-(top-.14))<.03)-.012
        pts=[(sg*.09,yc-.07,top-.05),(sg*.105,by*.35,top+.012),(sg*.115,fr+.01,top-.11),(sg*.135,fr+.005,top-.24),(sg*.175,by*.2,top-.4),(sg*.13,yc-.08,top-.44)]
        sp.bezier_points.add(len(pts)-1)
        for bp,p in zip(sp.bezier_points,pts): bp.co=p; bp.handle_left_type=bp.handle_right_type='AUTO'
        cu.extrude=.022; cu.bevel_depth=.005; cu.bevel_resolution=1; cu.resolution_u=5; o=bpy.data.objects.new('strap',cu); bpy.context.collection.objects.link(o); cu.materials.append(blk)
        bpy.ops.object.select_all(action='DESELECT'); o.select_set(True); bpy.context.view_layer.objects.active=o; bpy.ops.object.convert(target='MESH'); parts.append(bpy.context.object)
    for o in parts:
        g=o.vertex_groups.new(name='Bip01 Spine2'); g.add(range(len(o.data.vertices)),1,'REPLACE')
    bpy.ops.object.select_all(action='DESELECT')
    for o in parts: o.select_set(True)
    mesh.select_set(True); bpy.context.view_layer.objects.active=mesh; bpy.ops.object.join()
# ---------- textures ----------
# textures come from runner_textures.py
for m in list(mesh.data.materials):
    if not m.name.startswith(pre): continue
    k=m.name.split('_')[1]; m.node_tree.nodes.clear() if m.node_tree else None; m.use_nodes=True; nt=m.node_tree; nt.nodes.clear()
    o=nt.nodes.new('ShaderNodeOutputMaterial'); b=nt.nodes.new('ShaderNodeBsdfPrincipled'); nt.links.new(b.outputs[0],o.inputs[0]); b.inputs['Metallic'].default_value=0
    def img(p,cs): t=nt.nodes.new('ShaderNodeTexImage'); t.image=bpy.data.images.load(p); t.image.colorspace_settings.name=cs; return t
    if k=='opacity':
        t=img(f'{W}chr/{pre}_op.png','sRGB'); nt.links.new(t.outputs[0],b.inputs['Base Color']); nt.links.new(t.outputs[1],b.inputs['Alpha']); b.inputs['Roughness'].default_value=.55; continue
    t=img(f'{W}chr/{pre}_{k}_color.png','sRGB'); nt.links.new(t.outputs[0],b.inputs['Base Color'])
    t=img(f'{W}chr/{pre}_{k}_normal.png','Non-Color'); nm=nt.nodes.new('ShaderNodeNormalMap'); nt.links.new(t.outputs[0],nm.inputs[1]); nt.links.new(nm.outputs[0],b.inputs['Normal'])
    p=f'{W}chr/{pre}_{k}_mr.png'; t=img(p,'Non-Color'); sx=nt.nodes.new('ShaderNodeSeparateColor'); nt.links.new(t.outputs[0],sx.inputs[0]); nt.links.new(sx.outputs[1],b.inputs['Roughness']); nt.links.new(sx.outputs[2],b.inputs['Metallic'])
bpy.ops.export_scene.gltf(filepath=out,export_format='GLB',export_animations=True,export_animation_mode='NLA_TRACKS',export_image_format='WEBP',export_image_quality=84,export_yup=True,export_skins=True,export_morph=False,export_def_bones=False,export_optimize_animation_size=True,export_force_sampling=True)
print('CLIPS',info,'GLB',os.path.getsize(out)//1024,'KB','tris',sum(len(p.vertices)-2 for p in mesh.data.polygons))
# ---------- contact sheet ----------
S=bpy.context.scene; S.render.engine='BLENDER_WORKBENCH'; S.display.shading.color_type='TEXTURE'; S.display.shading.light='STUDIO'; S.render.resolution_x=230; S.render.resolution_y=300; S.render.film_transparent=False
cam=bpy.data.objects.new('c',bpy.data.cameras.new('c')); S.collection.objects.link(cam); S.camera=cam; cam.data.lens=50
for t in ad.nla_tracks: t.mute=True
os.makedirs(W+'cs',exist_ok=True)
for ci,(cn,n) in enumerate(info.items()):
    for t in ad.nla_tracks: t.mute=t.name!=cn
    for j in range(3 if cn not in('idle','hang') else 1):
        S.frame_set(int([0,.5,.85][j]*n) if cn=='run' else int([.15,.5,.8][j]*n)); a=math.radians(28 if j!=1 else 70); cam.location=(3.4*math.sin(a),3.4*math.cos(a),1.5); cam.rotation_euler=(Vector((0,0,.95))-cam.location).to_track_quat('-Z','Y').to_euler()
        S.render.filepath=f'{W}cs/{pre}_{ci}_{j}.png'; bpy.ops.render.render(write_still=True)
