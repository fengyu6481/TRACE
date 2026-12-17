import pathlib,json,cv2,numpy as np
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta.get('reference_manifest',str(r/'map/manifest.json'))).parent;g=json.loads((mp/'raw_grid.json').read_text())
ar=np.array(g['data'],np.int16).reshape(g['height'],g['width']);h,w=ar.shape;res=g['resolution'];ox,oy=g['origin']
im=np.full((h,w,3),205,np.uint8);im[ar==0]=[250,250,250];im[ar>=65]=[20,20,20]
scale=3;im=cv2.resize(im,(w*scale,h*scale),interpolation=cv2.INTER_NEAREST)
def pixel(x,y):return (int((x-ox)/res*scale),int((y-oy)/res*scale))
for label,x,y in [('A',0.,0.),('B',1.14,0.)]:
 p=pixel(x,y);cv2.circle(im,p,int(.3/res*scale),(40,180,40),1);cv2.circle(im,p,4,(0,0,255),-1)
 cv2.putText(im,label,p,cv2.FONT_HERSHEY_SIMPLEX,.7,(0,0,200),2)
cv2.rectangle(im,pixel(-.5,-1),pixel(4,4),(255,130,0),2)
cv2.line(im,pixel(0,0),pixel(1.14,0),(0,120,255),2)
cv2.imwrite(str(mp/'reference_preview.png'),cv2.flip(im,0))
checks={}
yy,xx=np.indices(ar.shape);mx=ox+(xx+.5)*res;my=oy+(yy+.5)*res
for label,x,y in [('A',0.,0.),('B',1.14,0.)]:
 mask=(mx-x)**2+(my-y)**2<=.3**2;v=ar[mask]
 checks[label]={'cells':len(v),'unknown':int((v<0).sum()),'occupied':int((v>=65).sum()),'free':int((v==0).sum())}
baseline.save(mp/'point_coverage.json',checks);print(json.dumps(checks))
