"""Exploratory teammate-plot versus real-photo stroke-width comparison."""
import cv2,numpy as np,json
from pathlib import Path
root=Path('/workspace/outputs/brush_calibration_20261123')
im=cv2.imread(str(root/'teammate_s0_reference_plot.png'))
if im is None:raise ValueError('Missing reference plot')
a=im.astype(np.int16)
graymask=(a[:,:,0]>=185)&(a[:,:,0]<=235)&(np.max(a,axis=2)-np.min(a,axis=2)<=7)
# Local fixed ROI along the gray central stem away from the crossing; do not treat coloured points as ink.
x0,x1,y0,y1=345,404,410,530;roi=graymask[y0:y1,x0:x1]
rows=[];overlay=im.copy()
for idx in range(0,roi.shape[0],3):
 xs=np.flatnonzero(roi[idx]);left=xs[xs<31];right=xs[xs>=31]
 if len(left)<3 or len(right)<3:continue
 l=int(left.min()+x0);r=int(right.max()+x0)
 # require gray on both sides of the overplotted trajectory near the stem
 if l>368 or r<383:continue
 rows.append(r-l+1);cv2.line(overlay,(l,y0+idx),(r,y0+idx),(0,0,255),1)
if len(rows)<20:raise ValueError(f'Insufficient rows: {len(rows)}')
cv2.rectangle(overlay,(x0,y0),(x1,y1),(255,0,0),1)
photo=json.loads((root/'dfkai_comparison_exploratory.json').read_text())['sample']
# Bounds refer to the plotted gray character envelope, manually selected; not simulator coordinates.
result={'source_image':'teammate_s0_reference_plot.png','gray_region_interpretation':'visualization envelope; semantics and physical ink equivalence unconfirmed','target_roi_xyxy':[x0,y0,x1,y1], 'target_valid_rows':len(rows),'target_median_width_px':float(np.median(rows)), 'target_character_height_px_estimate':552,'target_width_over_height':float(np.median(rows))/552,'actual_median_width_px':photo['median_ink_width_px'],'actual_character_height_px_estimate':photo['character_bbox_height_px'],'actual_width_over_height':photo['width_over_char_height'],'limitations':'Manual selection; colored line overwritten by span between gray boundaries; plot axes not image registration; photo perspective and placement uncorrected; visual gray envelope is not verified ground-truth ink; size estimates are approximate.'}
(root/'teammate_s0_width_exploratory.json').write_text(json.dumps(result,indent=2),encoding='utf8')
cv2.imwrite(str(root/'teammate_s0_width_audit.png'),overlay)
print(json.dumps(result,indent=2))
