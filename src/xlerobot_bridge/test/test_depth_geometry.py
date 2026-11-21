from types import SimpleNamespace as NS
import numpy as np
import pytest
from xlerobot_bridge.perception import depth_point, image_array
from xlerobot_bridge.model import SafetyError
from sensor_msgs.msg import Image


def info():
    return NS(width=100,height=80,header=NS(frame_id='color_optical'),
              k=[100.,0.,50.,0.,100.,40.,0.,0.,1.],d=[],distortion_model='plumb_bob')


def test_metric_projection_and_invalid_depth():
    depth = np.ones((80,100),dtype=np.float32)*.5
    assert depth_point(depth,info(),[40,30,60,50],.15,3.) == pytest.approx((0.,0.,.5))
    depth[:] = np.nan
    with pytest.raises(SafetyError): depth_point(depth,info(),[40,30,60,50],.15,3.)
    with pytest.raises(SafetyError): depth_point(depth,info(),[-20,0,-10,10],.15,3.)


def test_depth_row_padding_and_endianness():
    message = Image(width=2,height=1,encoding='16UC1',is_bigendian=1,step=6,
                    data=[0,100,1,0,0,0])
    assert image_array(message).tolist() == [[100,256]]
    message.step = 3
    with pytest.raises(SafetyError): image_array(message)
