"""Read the current site pose and draw the upright physical rectangle."""
import json
import math
import time
import cv2
import numpy as np
import baseline as b

r=b.session();anchor=json.loads((r/'site_anchor_current.json').read_text());health=json.loads((r/'site_pose_health.json').read_text())
if not health['ready'] or not -2<=time.time()-health['at']<2 or health['site_frame']!=anchor['site_frame']:
    raise RuntimeError('current site pose unavailable')
image=np.full((840,1160,3),255,np.uint8);scale=155;left=90;bottom=720
def pixel(x,y):return round(left+x*scale),round(bottom-y*scale)
cv2.rectangle(image,pixel(0,anchor['height_m']),pixel(anchor['width_m'],0),(220,100,20),3)
for x in np.arange(0,anchor['width_m']+.01,.5):
    cv2.line(image,pixel(x,0),pixel(x,anchor['height_m']),(220,220,220),1)
for y in np.arange(0,anchor['height_m']+.01,.5):
    cv2.line(image,pixel(0,y),pixel(anchor['width_m'],y),(220,220,220),1)
x,y,yaw=health['pose'];center=pixel(x,y)
cv2.circle(image,center,7,(20,150,30),-1)
cv2.arrowedLine(image,center,pixel(x+.5*math.cos(yaw),y+.5*math.sin(yaw)),(20,150,30),4)
texts=['UPRIGHT SITE COORDINATES',f'Robot: ({x:.3f}, {y:.3f}) m',f'Heading: {math.degrees(yaw):.1f} deg / UP','Origin: lower-left; X right; Y up','User-measured start + checked odometry','NOT old-map global localization','DISARMED - NO MOTION']
cv2.putText(image,texts[0],(35,40),cv2.FONT_HERSHEY_SIMPLEX,.75,(30,40,40),1,cv2.LINE_AA)
for i,text in enumerate(texts[1:]):
    cv2.putText(image,text,(590,180+i*42),cv2.FONT_HERSHEY_SIMPLEX,.53,(30,40,40),1,cv2.LINE_AA)
cv2.putText(image,'(0,0)',(left-35,bottom+30),cv2.FONT_HERSHEY_SIMPLEX,.6,(20,20,20),1)
cv2.putText(image,'X right',(left+200,bottom+45),cv2.FONT_HERSHEY_SIMPLEX,.6,(20,20,20),1)
cv2.putText(image,'Y up',(left-70,85),cv2.FONT_HERSHEY_SIMPLEX,.6,(20,20,20),1)
path=r/'upright_site_pose.png';cv2.imwrite(str(path),image)
print(json.dumps(dict(current_site_pose=health['pose'],yaw_degrees=health['yaw_degrees'],frame=health['site_frame'],basis=health['basis'],preview=str(path),old_map_localization_qualified=False)))
