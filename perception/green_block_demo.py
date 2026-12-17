"""Controlled single-green-target baseline. Not general object recognition."""
import cv2
import numpy as np

DETECTOR_VERSION = 'green_hsv_v1'

def detect_green(image_path, annotated_path=None):
    image = cv2.imread(str(image_path))
    if image is None:
        raise ValueError('Image cannot be decoded: ' + str(image_path))
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([35,65,40],dtype=np.uint8), np.array([90,255,255],dtype=np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3,3),np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    height,width = image.shape[:2]
    candidates=[]
    for contour in contours:
        area=float(cv2.contourArea(contour));x,y,w,h=cv2.boundingRect(contour)
        if area<100 or area>width*height*.08 or w<8 or h<8:continue
        aspect=w/float(h);fill=area/(w*h)
        if not .35<=aspect<=2.0 or fill<.45:continue
        # First prototype explicitly limits the search to the visible nearby floor.
        if y+h/2 < height*.55:continue
        clipped=x<=1 or y<=1 or x+w>=width-1 or y+h>=height-1
        roi=hsv[y:y+h,x:x+w];roi_mask=mask[y:y+h,x:x+w]
        mean=list(map(float,cv2.mean(roi,mask=roi_mask)[:3]))
        candidates.append({'bbox_xywh':[x,y,w,h],'pixel_area':area,'fill_ratio':fill,
            'mean_hsv':mean,'image_border_clipped':clipped})
    candidates.sort(key=lambda c:c['pixel_area'],reverse=True)
    status='not_detected' if not candidates else ('ambiguous' if len(candidates)>1 else ('partial_view' if candidates[0]['image_border_clipped'] else 'detected'))
    if annotated_path is not None:
        for candidate in candidates:
            x,y,w,h=candidate['bbox_xywh'];cv2.rectangle(image,(x,y),(x+w,y+h),(0,0,255),2)
        cv2.putText(image,status,(12,25),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,0,255),2)
        if not cv2.imwrite(str(annotated_path),image):raise IOError('Cannot write annotated image')
    return {'detector_version':DETECTOR_VERSION,'status':status,'candidates':candidates,
        'scope':'single green target, fixed nearby-floor scene; no learned identity or depth',
        'image_wh':[width,height]}


def match_single_green(history, current):
    """Controlled one-target appearance gate, not unique real-world identity."""
    if history['status']!='detected' or current['status']!='detected':
        return {'matched':False,'reason':'requires_complete_unique_candidates'}
    old=history['candidates'][0];new=current['candidates'][0]
    difference=abs(old['mean_hsv'][0]-new['mean_hsv'][0])
    difference=min(difference,180-difference)
    return {'matched':difference<=12,'hue_difference':difference,
        'assumption':'single green target in a controlled scene; no general identity guarantee'}
