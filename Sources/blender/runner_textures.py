# Prepares avatar textures (recolours the jacket, packs roughness) for runner.py
import sys,os,numpy as np,cv2
from PIL import Image
pre=sys.argv[1]; W='/tmp/w/'; os.makedirs(W+'chr',exist_ok=True)
def recol(im):
    a=np.asarray(im).astype(np.float32)/255; mx=a.max(2);mn=a.min(2); s=(mx-mn)/(mx+1e-5); blue=(a[...,2]>a[...,0]*1.25)&(a[...,2]>=a[...,1])&(s>.45)
    w=cv2.GaussianBlur(blue.astype(np.float32),(5,5),0)[...,None]; l=(a@np.array([.3,.5,.2],np.float32))[...,None]; t=np.clip(l*np.array([.42,.47,.52],np.float32)*1.25,0,1); white=((mn>.62)&(s<.16)).astype(np.float32)[...,None]
    return Image.fromarray((np.clip((a*(1-w)+t*w)*(1-.32*white),0,1)*255).astype(np.uint8))
for k in('body','head'):
    im=Image.open(f'{W}rb/{pre}_{k}_color.tga').convert('RGB'); im=recol(im) if (k=='body' and pre=='m022') else im
    sz=2048 if k=='body' else 1024; im.resize((sz,sz),Image.LANCZOS).save(f'{W}chr/{pre}_{k}_color.png')
    Image.open(f'{W}rb/{pre}_{k}_normal.tga').convert('RGB').resize((1024,1024),Image.LANCZOS).save(f'{W}chr/{pre}_{k}_normal.png')
    sp=np.asarray(Image.open(f'{W}rb/{pre}_{k}_specular.tga').convert('L').resize((1024,1024))).astype(np.float32)/255; rg=np.clip(.92-sp*(.75 if k=='head' else .6),.3,1); a=np.zeros((1024,1024,3),np.uint8); a[...,1]=(rg*255).astype(np.uint8); Image.fromarray(a).save(f'{W}chr/{pre}_{k}_mr.png')
p=f'{W}rb/{pre}_opacity_color.tga'
if os.path.exists(p): Image.open(p).resize((1024,1024),Image.LANCZOS).save(f'{W}chr/{pre}_op.png')
