"""Render the saved measured map and record mapping-only verification."""
import json,math,pathlib,sqlite3,time
import cv2,numpy as np,yaml
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
g=json.loads((mp/'raw_grid.json').read_text());ar=np.asarray(g['data'],np.int16).reshape(g['height'],g['width'])
resolution=g['resolution'];ox,oy=g['origin'];scale=5
im=np.full((*ar.shape,3),205,np.uint8);im[ar==0]=[250,250,250];im[ar>=65]=[25,25,25]
im=cv2.flip(cv2.resize(im,None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST),0)
def pt(x,y):return (int((x-ox)/resolution*scale),im.shape[0]-1-int((y-oy)/resolution*scale))
# The allowed region is an annotation only; occupancy data is never edited.
region=json.loads((r/'region.json').read_text())
cv2.rectangle(im,pt(region['xmin'],region['ymax']),pt(region['xmax'],region['ymin']),(210,125,40),1)
cv2.circle(im,pt(0,0),5,(40,40,220),-1);cv2.putText(im,'S',pt(.07,.05),cv2.FONT_HERSHEY_SIMPLEX,.6,(20,20,210),2)
pose=json.loads((mp/'manifest.json').read_text()).get('final_pose')
if pose:
    x,y,a=pose;cv2.circle(im,pt(x,y),5,(40,150,30),-1)
    cv2.arrowedLine(im,pt(x,y),pt(x+.3*math.cos(a),y+.3*math.sin(a)),(40,150,30),2)
cv2.line(im,(25,im.shape[0]-25),(25+int(1/resolution*scale),im.shape[0]-25),(0,0,0),3)
cv2.putText(im,'1 m',(25,im.shape[0]-34),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,0,0),1)
canvas=cv2.copyMakeBorder(im,60,40,10,10,cv2.BORDER_CONSTANT,value=(255,255,255))
cv2.putText(canvas,'TRACE | measured lidar map',(20,25),cv2.FONT_HERSHEY_SIMPLEX,.7,(40,40,40),2)
cv2.putText(canvas,'White: free   Black: occupied   Gray: unknown',(20,48),cv2.FONT_HERSHEY_SIMPLEX,.48,(70,70,70),1)
cv2.putText(canvas,'Blue rectangle: allowed motion bounds (annotation)',(20,canvas.shape[0]-15),cv2.FONT_HERSHEY_SIMPLEX,.45,(160,90,30),1)
cv2.imwrite(str(mp/'map_preview.png'),canvas)
image=cv2.imread(str(mp/'map.pgm'),cv2.IMREAD_GRAYSCALE);params=yaml.safe_load((mp/'map.yaml').read_text())
counts=dict(known=int((ar>=0).sum()),free=int((ar==0).sum()),occupied=int((ar>=65).sum()),unknown=int((ar<0).sum()))
proof=dict(created_at=time.time(),map_id=meta['map_id'],map_yaml=str(mp/'map.yaml'),
    map_image_dimensions_match=image is not None and image.shape==ar.shape,
    yaml_resolution=params['resolution'],counts=counts,free_area_m2=counts['free']*resolution**2,
    posegraph_files_present=all((mp/f).exists() and (mp/f).stat().st_size>0 for f in ('posegraph.data','posegraph.posegraph')),
    occupancy_unmodified=True,observation_points_deferred=True,navigation_relocalization_validated=False)
b.save(mp/'verification.json',proof);print(json.dumps(proof),flush=True)
