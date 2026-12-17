import json,pathlib,math,cv2,numpy as np
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
g=json.loads((mp/'raw_grid.json').read_text());a=np.array(g['data']).reshape(g['height'],g['width']);scale=5
im=np.full((*a.shape,3),205,np.uint8);im[a==0]=250;im[a>=65]=25;im=cv2.flip(cv2.resize(im,None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST),0)
def pt(x,y):return (round((x-g['origin'][0])/g['resolution']*scale),im.shape[0]-1-round((y-g['origin'][1])/g['resolution']*scale))
points=json.loads((r/'observation_points/observation_points.json').read_text())['points']
for p,color in zip(points,[(0,110,240),(210,110,0)]):
 x,y,angle=p['pose'];cv2.circle(im,pt(x,y),6,color,-1);cv2.arrowedLine(im,pt(x,y),pt(x+.35*math.cos(angle),y+.35*math.sin(angle)),color,2)
 cv2.putText(im,p['id'],pt(x+.06,y+.09),cv2.FONT_HERSHEY_SIMPLEX,.7,color,2)
path=r/'observation_points/points_on_map.png';cv2.imwrite(str(path),im)
print(path)
