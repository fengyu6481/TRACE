import unittest
import region_geometry as g

class RegionTest(unittest.TestCase):
    def setUp(self):
        self.r=dict(confirmed=True,frame='odom',robot_radius=.3,allowed_polygon=[[-1,-.5],[8,-.5],[8,3],[6,3],[6,.5],[1,.5],[1,3],[-1,3]])
    def test_inside(self):self.assertTrue(g.motion_safe(self.r,0,0,0,.06,.1))
    def test_seating_aisle(self):self.assertFalse(g.motion_safe(self.r,3,-.6,0,0,0))
    def test_lectern(self):self.assertFalse(g.motion_safe(self.r,3,1,0,0,0))
    def test_footprint(self):self.assertFalse(g.motion_safe(self.r,3,.25,0,0,0))
    def test_concave_crossing(self):self.assertFalse(g.segment_safe(self.r,(0,2),(7,2)))
    def test_prediction(self):self.assertFalse(g.motion_safe(self.r,3,.19,1.570796,.06,0))
    def test_legacy(self):self.assertTrue(g.motion_safe(dict(confirmed=True,frame='odom',xmin=-1,xmax=1,ymin=-1,ymax=1,robot_radius=.3),0,0,0,.06,0))
    def test_invalid(self):
        for p in ([],[[0,0],[1,1],[0,1],[1,0]],[[0,0],[1,0],[float('nan'),1]],[[0,0],[0,0],[1,1]]):
            with self.assertRaises(ValueError):g.polygon(dict(self.r,allowed_polygon=p))
    def test_unconfirmed(self):
        with self.assertRaises(ValueError):g.polygon(dict(self.r,confirmed=False))
    def test_rotation(self):self.assertTrue(g.motion_safe(self.r,0,0,0,0,.1))
    def test_reverse_prediction(self):self.assertFalse(g.motion_safe(self.r,-.68,0,0,-.06,0))

    def test_classroom_route_segments(self):
        region=dict(confirmed=True,frame='odom',robot_radius=.30,allowed_polygon=[[-.4,-.5],[9.4,-.5],[9.4,2.5],[7.,2.5],[7.,.5],[2.,.5],[2.,2.5],[-.4,2.5]])
        route=[(0.,0.),(.45,0.),(.45,1.7),(1.6,1.7),(1.6,0.),(7.4,0.),(7.4,1.7),(8.3,1.7),(8.3,0.),(7.4,0.),(1.6,0.),(.45,0.),(0.,0.)]
        self.assertTrue(all(g.segment_safe(region,a,b) for a,b in zip(route,route[1:])))

if __name__=='__main__':unittest.main()
