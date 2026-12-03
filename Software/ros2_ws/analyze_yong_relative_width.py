"""Relative-width audit of photographed Yong strokes; no physical registration."""
import csv,json
from pathlib import Path
import cv2
import numpy as np
ROOT=Path('/workspace/outputs/brush_calibration_20261123')
SPECS=[('0_8','yong_s0_depth_boost_0_8_photo.jpg',(470,565,1020,1200),440),('0_10','yong_s0_depth_boost_0_10_photo.jpg',(480,585,930,1160),546)]
result=[]
for label,filename,(x0,x1,y0,y1),stem_height in SPECS:
 image=cv2.imread(str(ROOT/filename));gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
 overlay=image.copy(); samples=[]
 for y in range(y0,y1,5):
  ink=gray[y,x0:x1]<90
  idx=np.flatnonzero(ink)
  if not len(idx):continue
  groups=np.split(idx,np.flatnonzero(np.diff(idx)>1)+1)
  groups=[g for g in groups if len(g)>=2]
  if not groups:continue
  group=max(groups,key=len);left=int(group[0]+x0);right=int(group[-1]+x0)
  if left<=x0 or right>=x1-1:continue
  samples.append(len(group));cv2.line(overlay,(left,y),(right,y),(0,255,255),1)
 if len(samples)<10:raise ValueError(f'Insufficient stroke samples: {filename}')
 median=float(np.median(samples)); data={'version':label,'photo':filename,'roi_xyxy':[x0,y0,x1,y1],
 'threshold_gray_below':90,'sample_count':len(samples),'median_width_px':median,
 'stem_bbox_height_px':stem_height,'median_width_over_stem_height':round(median/stem_height,4),
 'limitations':'Manually chosen ROI, threshold and bounding height; no registration, perspective correction or validated real-world scale; image-space ratio only, not millimetres.'}
 result.append(data);cv2.rectangle(overlay,(x0,y0),(x1,y1),(255,0,0),2);cv2.imwrite(str(ROOT/f'yong_{label}_stem_width_audit.png'),overlay)
(ROOT/'yong_stem_width_audit.json').write_text(json.dumps(result,indent=2),encoding='utf8')
for item in result:print(item)
