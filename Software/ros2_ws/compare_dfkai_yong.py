"""Compare a real stroke with locally installed DFKai-SB glyph as a style reference.
The ratio is image-space only. No independent geometric registration is implied.
"""
import json
from pathlib import Path
import cv2,numpy as np
root=Path('/workspace/outputs/brush_calibration_20261123')
photo=cv2.imread(str(root/'yong_s0_depth_boost_0_10_photo.jpg'))
font=cv2.imread(str(root/'reference_dfkai_yong.png'))
if photo is None or font is None: raise ValueError('Required images missing')

def measure(image, roi, bbox_height):
 x0,y0,x1,y1=roi;gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY);overlay=image.copy(); widths=[]
 for y in range(y0,y1,5):
  idx=np.flatnonzero(gray[y,x0:x1]<90)
  if not len(idx):continue
  groups=np.split(idx,np.flatnonzero(np.diff(idx)>1)+1)
  groups=[g for g in groups if len(g)>=2]
  if not groups:continue
  # In these inspected ROIs, select the run containing/nearest the main vertical stem.
  target=510 if image.shape[0]==1100 else 540
  group=min(groups,key=lambda g:abs((g[0]+g[-1])/2+x0-target))
  left,right=int(group[0]+x0),int(group[-1]+x0)
  if left<=x0 or right>=x1-1:continue
  widths.append(len(group));cv2.line(overlay,(left,y),(right,y),(0,220,255),1)
 if len(widths)<10:raise ValueError('Insufficient valid line samples')
 cv2.rectangle(overlay,(x0,y0),(x1,y1),(255,0,0),2)
 return {'roi_xyxy':roi,'n_rows':len(widths),'median_ink_width_px':float(np.median(widths)),
         'character_bbox_height_px':bbox_height,'width_over_char_height':float(np.median(widths))/bbox_height},overlay
p,po=measure(photo,(480,930,585,1160),750)
f,fo=measure(font,(460,500,565,655),686)
cv2.imwrite(str(root/'reference_dfkai_stem_overlay.png'),fo)
cv2.imwrite(str(root/'yong_0_10_reference_stem_overlay.png'),po)
info={'reference':'C:/Windows/Fonts/kaiu.ttf; DFKai-SB Regular, glyph U+6C38',
      'method':'local manually selected stem midsections, gray<90, every 5 px; manually defined whole-character vertical extent; no perspective registration',
      'sample':p,'reference_font':f,'warning':'Exploratory normalized image-space ratio; paper perspective, red grid, lighting, font shape and manual crop affect it; not independent calibration and not a universal calligraphy standard.'}
(root/'dfkai_comparison_exploratory.json').write_text(json.dumps(info,indent=2),encoding='utf8')
print(json.dumps(info,indent=2))
