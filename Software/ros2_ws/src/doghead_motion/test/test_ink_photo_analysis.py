import sys
from pathlib import Path
import numpy as np
import pytest
from PIL import Image

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from ink_photo_analysis import homography,project,rectify,ink_mask,cross_section


def test_homography_known_plane_and_degenerate_points():
    source=[[20,30],[220,30],[220,130],[20,130]]
    paper=[[0,0],[100,0],[100,50],[0,50]]
    h=homography(source,paper)
    assert np.allclose(project(h,[[120,80]]),[[50,25]])
    with pytest.raises(ValueError):
        homography([[0,0],[1,1],[2,2],[3,3]],paper)


def test_measure_known_width_and_normal_displacement():
    mask=np.zeros((200,200),bool)
    mask[20:180,95:125]=True  # 3 mm wide, centre approx x=11 mm
    result=cross_section(mask,[10,10],[0,1],ppm=10)
    assert result['valid']
    assert result['width_mm']==pytest.approx(3,abs=.15)
    assert result['normal_offset_mm']==pytest.approx(-1,abs=.15)


def test_red_grid_exclusion_and_identity_rectification():
    pixels=np.full((20,20,3),255,dtype=np.uint8)
    pixels[3,3]=[150,0,0]; pixels[10,10]=[0,0,0]
    image=Image.fromarray(pixels)
    assert not ink_mask(image)[3,3]
    assert ink_mask(image)[10,10]
    rect=rectify(image,np.eye(3),20,20,1)
    assert np.array_equal(np.asarray(rect),pixels)
