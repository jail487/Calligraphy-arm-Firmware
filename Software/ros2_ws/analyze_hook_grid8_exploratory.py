import cv2,numpy as np,json
from pathlib import Path
root=Path('/workspace/outputs/brush_calibration_20261123');im=cv2.imread(str(root/'hook_speed_grid8_photo.jpg'));gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);overlay=im.copy()
xs=[(80,270),(350,530),(610,790),(885,1075)]
ys=[(390,810),(885,1330)]
results=[]
for row,(y0,y1) in enumerate(ys):
 for col,(x0,x1) in enumerate(xs):
  roi=gray[y0:y1,x0:x1];mask=(roi<90).astype('uint8');n,labels,stats,_=cv2.connectedComponentsWithStats(mask,8)
  choices=[(int(a),i) for i,(x,y,w,h,a) in enumerate(stats) if i and a>100 and h>150]
  if not choices:print('missing',row,col);continue
  lab=max(choices)[1];ys_,xs_=np.where(labels==lab); ymin=int(ys_.min());ymax=int(ys_.max());height=ymax-ymin
  body=(ys_>=ymin+.62*height)&(ys_<=ymin+.78*height); tip=ys_>=ymin+.90*height
  body_x=float(np.median(xs_[body]));left=int(xs_[tip].min());tip_y=int(np.median(ys_[tip]))
  extent=max(0,body_x-left);speed=8 if (row+col)%2==0 else 4
  result={'row':row+1,'column':col+1,'speed_mm_s':speed,'ink_bbox_px':[x0+int(xs_.min()),y0+ymin,x0+int(xs_.max()),y0+ymax], 'hook_horizontal_extent_px':round(extent,1),'hook_extent_over_stroke_height':round(extent/height,4),'stroke_height_px':height,'valid_after_visual_review':not (row==1 and col in (0,3)),'limitations':'Unrectified image; manual ROI and grayscale threshold; width/curvature/paper tilt affect proxy; not actual hook length.'}
  results.append(result)
  cv2.rectangle(overlay,(x0,y0),(x1,y1),(255,0,0),1);cv2.circle(overlay,(x0+left,y0+tip_y),4,(0,255,255),-1);cv2.line(overlay,(x0+int(body_x),y0+tip_y),(x0+left,y0+tip_y),(0,255,255),2)
  cv2.putText(overlay,f'{row+1},{col+1} {speed} {extent/height:.2f}',(x0,y0+18),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,0,0),1)
(root/'hook_speed_grid8_cv_exploratory.json').write_text(json.dumps(results,indent=2),encoding='utf8');cv2.imwrite(str(root/'hook_speed_grid8_cv_overlay.png'),overlay)
for r in results:print(r['row'],r['column'],r['speed_mm_s'],r['hook_horizontal_extent_px'],r['hook_extent_over_stroke_height'])
