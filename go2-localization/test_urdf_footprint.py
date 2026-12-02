import math,unittest
import numpy as np
from urdf_footprint import Model,origin,apply
import xml.etree.ElementTree as ET

class GeometryTest(unittest.TestCase):
    def test_rpy_and_translation(self):
        t=origin(ET.fromstring('<origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/>'))
        np.testing.assert_allclose(apply(t,np.array([[1.,0,0]])),[[1,3,3]],atol=1e-12)
    def test_rotated_box(self):
        g={'shape':'box','origin':np.eye(4),'half':np.array([1.,2,3])}
        t=origin(ET.fromstring('<origin rpy="0 0 1.5707963267948966"/>'))
        lo,hi=Model.bounds(g,t)
        np.testing.assert_allclose(lo,[-2,-1,-3],atol=1e-12)
        np.testing.assert_allclose(hi,[2,1,3],atol=1e-12)
    def test_rotated_cylinder(self):
        g={'shape':'cylinder','origin':np.eye(4),'radius':.2,'half_length':1.}
        t=origin(ET.fromstring('<origin rpy="0 1.5707963267948966 0"/>'))
        lo,hi=Model.bounds(g,t)
        np.testing.assert_allclose(hi,[1,.2,.2],atol=1e-8)
        np.testing.assert_allclose(lo,-hi,atol=1e-8)
    def test_sphere_translation(self):
        g={'shape':'sphere','origin':origin(ET.fromstring('<origin xyz="1 2 3"/>')),'radius':.5}
        lo,hi=Model.bounds(g,np.eye(4))
        np.testing.assert_allclose(lo,[.5,1.5,2.5]);np.testing.assert_allclose(hi,[1.5,2.5,3.5])

if __name__=='__main__':unittest.main(verbosity=2)
