"""Exploratory Sheet E photo measurements. Approximate scale; not robot registration."""
import csv
import json
from pathlib import Path
import cv2
import numpy as np

root=Path(__file__).resolve().parents[2]/'outputs'/'brush_calibration_20261123'
img=cv2.imread(str(root/'sheet_E_photo.jpg'))
if img is None: raise ValueError('Photo missing')
h,w=img.shape[:2]
if (w,h)!=(1080,1920): raise ValueError(f'Unexpected image dimensions {(w,h)}')
# ROIs manually defined from the user's photo; distance scale is approximate.
left_y=[305,495,683,892,1095,1310]
right_y=[255,444,630,835,1030,1245]
overlay=img.copy(); output=[]
for side,centers,x0,x1 in [('left',left_y,35,340),('right',right_y,720,1020)]:
 for i,cy in enumerate(centers):
  y0,y1=cy-32,cy+32
  roi=img[y0:y1,x0:x1]; b,g,r=cv2.split(roi)
  gray=cv2.cvtColor(roi,cv2.COLOR_BGR2GRAY)
  # Red grid exclusion; retain the dark stroke where contrast permits.
  red=(r.astype(np.int16)>g.astype(np.int16)*1.12+8)&(r.astype(np.int16)>b.astype(np.int16)*1.10+8)
  mask=((gray<105)&~red).astype(np.uint8)
  count,labels,stats,_=cv2.connectedComponentsWithStats(mask,8)
  candidates=[]
  for k in range(1,count):
   x,y,bw,bh,area=stats[k]
   if area>=15 and bw>=12:candidates.append((area,k))
  if not candidates: raise ValueError(f'No stroke: {side} {i+1}')
  # Red-grid crossing may split ink; group sufficiently large components near the row.
  main=max(candidates)[1]; sx,sy,sw,sh,_=stats[main]
  valid=np.zeros_like(mask)
  for area,k in candidates:
   x,y,bw,bh,_=stats[k]
   if abs((y+bh/2)-(sy+sh/2))<16:valid[labels==k]=1
  yy,xx=np.where(valid)
  a,bx=int(xx.min()+x0),int(xx.max()+x0)
  ymean=float(yy.mean()+y0)
  # Two grid lines span approximately 38 mm; derived visually, interpolated.
  grid_left=300.0-0.04*ymean; grid_right=780.0
  px_per_mm=(grid_right-grid_left)/38.0
  item={'row':i+1,'side':side,'preload_deg':2 if i%2 else 0,
        'endpoint_left_px':a,'endpoint_right_px':bx,'span_px':bx-a,
        'approx_span_mm':round((bx-a)/px_per_mm,2),'touches_roi_edge': bool(a<=x0 or bx>=x1-1),'depth_mm':1,
        'caution':'Approximate; grid identified visually, perspective and threshold unvalidated; includes ink heads/tails.'}
  output.append(item)
  cv2.rectangle(overlay,(x0,y0),(x1,y1),(255,130,0),1)
  cv2.circle(overlay,(a,round(ymean)),4,(0,255,255),-1);cv2.circle(overlay,(bx,round(ymean)),4,(0,255,255),-1)
  cv2.putText(overlay,f'{i+1} {item["approx_span_mm"]:.1f}',(x0,y0+13),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,0,0),1)
(root/'sheet_E_exploratory_measurements.json').write_text(json.dumps(output,indent=2),encoding='utf8')
with (root/'sheet_E_exploratory_measurements.csv').open('w',newline='',encoding='utf-8') as f:
 writer=csv.DictWriter(f,fieldnames=output[0]);writer.writeheader();writer.writerows(output)
cv2.imwrite(str(root/'sheet_E_exploratory_overlay.png'),overlay)
for row in output: print(row['side'],row['row'],row['preload_deg'],row['span_px'],row['approx_span_mm'])
