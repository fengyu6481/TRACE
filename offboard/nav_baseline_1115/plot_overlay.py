import json,pathlib,cv2,numpy as np
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent;g=json.loads((mp/'raw_grid.json').read_text())
ar=np.array(g['data']).reshape(g['height'],g['width']);h,w=ar.shape;res=g['resolution'];ox,oy=g['origin'];scale=5
im=np.full((h,w,3),180,np.uint8);im[ar==0]=245;im[ar>=65]=10;im=cv2.resize(im,(w*scale,h*scale),interpolation=cv2.INTER_NEAREST)
def pix(x,y):return int((x-ox)/res*scale),int((y-oy)/res*scale)
pts=np.load(r/'stopped_global_scan.npz')['points']
for x,y in pts:cv2.circle(im,pix(x,y),2,(0,0,255),-1)
for x,y in [(0,0),(.25,0),(1.14,0)]:cv2.circle(im,pix(x,y),6,(255,100,0),-1)
im=cv2.flip(im,0);cv2.putText(im,'RED: stopped scan; black: reference map',(20,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,180),2)
cv2.imwrite(str(r/'stopped_map_overlay.png'),im);print(r/'stopped_map_overlay.png')
