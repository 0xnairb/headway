# Packs everything into one HTML file:  python3 build.py [out.html]
import base64,glob,json,os,subprocess,sys,numpy as np,cv2
from PIL import Image
D=os.path.dirname(os.path.abspath(__file__)); B=D+'/build'; W='/tmp/w/'; os.makedirs(B,exist_ok=True); A={}
TX=dict(ballast='gravel_stones',slabwall='concrete_slab_wall',blockwall='concrete_wall_006',brick='brick_wall_10',tile='long_white_tiles',concrete='concrete_floor_worn_001',slab='gravel_concrete_03',steel='rusty_metal_02',rust='rust_coarse_01',plate='metal_plate')
SZ=dict(steel=512,rust=512,plate=512)
for n,s in TX.items():
    for k,m,q in(('d','diff',80),('n','nor_gl',82),('a','arm',74)):
        p=f'{B}/{n}_{k}.webp'
        if not os.path.exists(p): z=SZ.get(n,1024); Image.open(f'{W}tex/{s}_{m}.jpg').convert('RGB').resize((z,z),Image.LANCZOS).save(p,quality=q,method=5)
        A[f'{n}_{k}']=p
lm={}
for f in sorted(glob.glob(W+'lm_*.npz')):
    n=os.path.basename(f)[3:-4]; p=f'{B}/lm_{n}.webp'; js=f'{B}/lm_{n}.json'
    if not os.path.exists(js) or os.path.getmtime(js)<os.path.getmtime(f):
        z=np.load(f); c=z['sky']+(z['bounce'] if 'bounce' in z else 0); c=np.nan_to_num(np.maximum(c,0)).astype(np.float32)
        lg=np.log(c+.004); lg=cv2.bilateralFilter(cv2.medianBlur(lg,3),7,.42,2.2); c=np.exp(lg)-.004; mx=float(np.percentile(c,99.7)); e=np.sqrt(np.clip(c/mx,0,1))
        if 'vis' in z: v=z['vis'].mean(2); v=np.clip(v/max(np.percentile(v[v>.01],35),.02),0,1) if (v>.01).any() else v*0; v=cv2.GaussianBlur(v.astype(np.float32),(3,3),0)
        else: v=np.zeros(c.shape[:2],np.float32)
        Image.fromarray((np.dstack([e,.25+.75*v])*255+.5).astype(np.uint8),'RGBA').save(p,quality=90,method=5,exact=True); json.dump(mx,open(js,'w'))
    lm[n]=round(json.load(open(js)),4); A['lm_'+n]=p; A['c_'+n]=f'{B}/c_{n}.glb'
json.dump(lm,open(B+'/lm.json','w')); A['lm']=B+'/lm.json'
from PIL import ImageDraw
def standins(): # simple drawn stand-ins until the photographic versions are made
    r=np.random.default_rng(4)
    def out(n,im): a=np.asarray(im).astype(np.float32); h,w=a.shape[:2]; g=cv2.resize(r.normal(0,1,(40,56)).astype(np.float32),(w,h),interpolation=cv2.INTER_CUBIC); a=a*(1+.08*g[...,None])+r.normal(0,5,(h,w))[...,None]; Image.fromarray(np.clip(a,0,255).astype(np.uint8)).save(f'{B}/{n}.webp',quality=82)
    for n,bg,c,rw in(('facadeA',(96,60,45),6,5),('facadeB',(152,145,134),8,6)):
        im=Image.new('RGB',(1024,768),bg); d=ImageDraw.Draw(im); w,h=1024/c,768/rw
        for i in range(c):
            for j in range(rw):
                x,y=i*w,j*h; k=r.uniform(.7,1.3); f=(238,188,116) if r.random()<.2 else (int(40*k),int(47*k),int(54*k)); d.rectangle([x+w*.2,y+h*.18,x+w*.8,y+h*.8],fill=f,outline=(26,26,27),width=4); d.line([x+w*.5,y+h*.18,x+w*.5,y+h*.8],fill=(26,26,27),width=4); d.rectangle([x+w*.15,y+h*.8,x+w*.85,y+h*.86],fill=tuple(int(v*1.2) for v in bg))
        out(n,im)
    im=Image.new('RGB',(1024,384),(150,143,133)); d=ImageDraw.Draw(im)
    for i in range(7): x=60+i*140; d.pieslice([x-150,40+i%3*30,x+190,430],200+i*9,268+i*9,fill=[(196,84,24),(22,104,104),(228,214,186),(30,30,32)][i%4]); d.ellipse([x,60+i%2*120,x+62,122+i%2*120],fill=[(228,214,186),(196,84,24),(22,104,104)][i%3])
    out('mural',im); g=np.linspace(0,1,384)[:,None,None]; a=np.array([244,190,140])*(1-g)+np.array([70,120,140])*g; im=Image.fromarray(np.tile(a,(1,576,1)).astype(np.uint8)); d=ImageDraw.Draw(im); d.rectangle([0,250,576,384],fill=(24,82,96)); d.ellipse([380,120,450,190],fill=(255,236,204)); d.rectangle([0,206,576,220],fill=(70,58,52)); [d.rectangle([x,220,x+14,300],fill=(70,58,52)) for x in range(20,576,80)]; out('poster',im)
if not os.path.exists(B+'/poster.webp'): standins()
for n in('mural','poster','facadeA','facadeB'): A[n]=f'{B}/{n}.webp'
for n in('sky_env.hdr','sky_bg.webp','props.glb','scans.glb','runner_a.glb','runner_b.glb'): A[n.split('.')[0]]=f'{B}/{n}'
r=subprocess.run([D+'/node_modules/.bin/esbuild',D+'/src/main.js','--bundle','--minify','--format=esm','--target=es2022','--legal-comments=none'],capture_output=True,text=True)
if r.returncode: print(r.stderr[:1500]); sys.exit(1)
b=lambda p:base64.b64encode(open(p,'rb').read()).decode(); F=D+'/node_modules/@fontsource/barlow-condensed/files/barlow-condensed-latin-%s-normal.woff2'
h=open(D+'/src/index.html').read().replace('%%F500%%',b(F%500)).replace('%%F700%%',b(F%700)); n=len(A)
h=h.replace('%%ASSETS%%','\n'.join(f'<script type="text/plain" id="a:{k}">{b(p)}</script><script>pb({(i+1)/n:.3f})</script>' for i,(k,p) in enumerate(A.items()))).replace('%%JS%%',r.stdout.replace('</script','<\\/script'))
o=sys.argv[1] if len(sys.argv)>1 else D+'/Headway.html'; open(o,'w').write(h); print(o.split('/')[-1],round(os.path.getsize(o)/1e6,1),'MB',{k:os.path.getsize(p)//1024 for k,p in A.items() if os.path.getsize(p)>7e5},lm)
