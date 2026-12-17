import ast
import pathlib
import unittest
import region_geometry as g

source=ast.parse(pathlib.Path(__file__).with_name('lab_mapping.py').read_text())
nodes=[n for n in source.body if isinstance(n,ast.FunctionDef) and n.name=='laboratory_region']
nodes += [n for n in source.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='ROUTE' for t in n.targets)]
namespace={};exec(compile(ast.fix_missing_locations(ast.Module(body=nodes,type_ignores=[])),'lab_geometry','exec'),namespace)

class LaboratoryGeometryTest(unittest.TestCase):
    def setUp(self):self.r=namespace['laboratory_region']('test')
    def test_route_full_footprint(self):
        points=[(0.,0.)]+namespace['ROUTE']
        self.assertTrue(all(g.segment_safe(self.r,a,b) for a,b in zip(points,points[1:])))
    def test_initial_turn(self):self.assertTrue(g.motion_safe(self.r,0,0,0,0,.1))
    def test_probe(self):self.assertTrue(g.segment_safe(self.r,(0,0),(.2,0)))
    def test_outside_rejected(self):
        for xy in [(3.4,0),(0,.2),(0,-2.4),(-.2,0)]:self.assertFalse(g.motion_safe(self.r,*xy,0,0,0))
    def test_different_heading(self):
        for xy in namespace['ROUTE']:
            for yaw in (0,1.57,3.14,-1.57):self.assertTrue(g.motion_safe(self.r,*xy,yaw,0,.1))
    def test_boundary_does_not_become_wall(self):
        self.assertFalse(self.r['boundary_is_physical_wall']);self.assertFalse(self.r['clip_export'])

if __name__=='__main__':unittest.main()
