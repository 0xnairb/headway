# Sky prep: rotates/warps the CC0 HDRI so its sun sits at (az 26deg left of travel, el 20deg), clips the sun, writes env + background
import cv2,numpy as np,math,json,sys
W='/tmp/w/'; O=sys.argv[1]
im=cv2.imread(W+'hdr/sky4k.hdr',cv2.IMREAD_UNCHANGED).astype(np.float32); H,Wd=im.shape[:2]
l=cv2.GaussianBlur(im.sum(2),(0,0),6); y,x=np.unravel_index(np.argmax(l[:H//2+40]),l.shape); e0=90-180*(y+.5)/H
AZ,EL=26,20; d=(-math.sin(math.radians(AZ)),-math.cos(math.radians(AZ))); u=math.atan2(d[1],d[0])/(2*math.pi)+.5
im=np.roll(im,int(round(u*Wd-x)),1)
e=90-180*(np.arange(H)+.5)/H; k=max(e0,3); src=np.where(e<=0,e,np.where(e<EL,e*k/EL,k+(e-EL)*(90-k)/(90-EL))); my=((90-src)/180*H-.5).astype(np.float32)
im=cv2.remap(im,np.tile(np.arange(Wd,dtype=np.float32),(H,1)),np.tile(my[:,None],(1,Wd)),cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP)
w=np.cos(np.radians(e))[:,None]*(e>0)[:,None]; m=np.minimum(im,np.percentile(im,99.6)); avg=float((m.mean(2)*w).sum()/(w.sum()*Wd)); im/=avg; im=np.minimum(im,14)
# soft ground colour below horizon
g=np.array([.30,.36,.42],np.float32)*.55; t=np.clip((-e-1)/10,0,1)[:,None,None]; im=im*(1-t)+g*t
im=im.astype(np.float32); cv2.imwrite(W+'sky_env.hdr',cv2.resize(im,(1024,512),interpolation=cv2.INTER_AREA)); cv2.imwrite(O+'/sky_env.hdr',cv2.resize(im,(256,128),interpolation=cv2.INTER_AREA))
im=im.astype(np.float32); top=im[:int(H*.56)]; enc=np.sqrt(np.clip(top/14,0,1)); from PIL import Image
Image.fromarray((enc[...,::-1]*255+.5).astype(np.uint8)).resize((4096,int(H*.56)),Image.LANCZOS).save(O+'/sky_bg.webp',quality=90,method=5); print('sun src el',round(e0,1),'avg',round(avg,3))
