"""Workspace contracts and gravity-side branch selection, independent of firmware."""
import ctypes
from pathlib import Path
import subprocess
import tempfile
import unittest
import numpy as np
from test_forward import run, lengths
from test_forces import case, HP3, HP5

ROOT=Path(__file__).resolve().parent
CUBE=np.array([[1000,-1000,1900],[1000,1000,1900],[-1000,1000,1900],[-1000,-1000,1900],
               [1000,-1000,-280],[1000,1000,-280],[-1000,1000,-280],[-1000,-1000,-280]],float)

class WorkspaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=tempfile.TemporaryDirectory()
        directory=Path(cls.directory.name)
        source=directory/'probe.c'
        source.write_text('#include "forward_workspace.h"\nint reachable(const double *a,int n,int mode,const double *p) {return hp_reachable((const double (*)[3])a,n,mode,p);}\n')
        library=directory/'probe.so'
        subprocess.run(['gcc','-std=c11','-shared','-fPIC',f'-I{ROOT.parents[1] / "include"}',str(source),'-lm','-o',str(library)],check=True)
        cls.library=ctypes.CDLL(str(library))
        cls.probe=cls.library.reachable
        array=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        cls.probe.argtypes=[array,ctypes.c_int,ctypes.c_int,array]

    @classmethod
    def tearDownClass(cls): cls.directory.cleanup()

    def reachable(self,a,mode,p):
        return bool(self.probe(np.ascontiguousarray(a,float),len(a),mode,np.array(p,float)))

    def test_last_on_top_preserves_the_lower_prism(self):
        for a in (HP3,HP5):
            self.assertTrue(self.reachable(a,1,[0,0,-1000]))
            self.assertTrue(self.reachable(a,1,[0,0,100]))
            self.assertFalse(self.reachable(a,1,[0,0,2000]))
            self.assertFalse(self.reachable(a,1,[3000,0,-1000]))

    def test_flattened_last_top_keeps_only_its_lower_prism(self):
        a=HP5.copy();a[:,2]=0
        self.assertTrue(self.reachable(a,1,[0,0,-100]))
        self.assertFalse(self.reachable(a,1,[0,0,100]))
        c=case((10,20,-100),anchors=a);c['anchor_mode']=1
        result=run([(c,0,0,lengths(c,False),np.array([10,20,100.]))])[0]
        self.assertEqual(result[0],1)
        np.testing.assert_allclose(result[1:4],c['p'],atol=.02)

    def test_all_on_top_checks_every_polygon_edge_without_a_height_limit(self):
        a=CUBE[:4]
        for z in (-1000,0,3000):
            for p in ([0,0,z],[1000,1000,z]): self.assertTrue(self.reachable(a,2,p))
            for p in ([1100,0,z],[0,1100,z],[-1100,0,z],[0,-1100,z]): self.assertFalse(self.reachable(a,2,p))

    def test_cube_corner_encloses_cube_and_projects_lower_face_down(self):
        for p in ([0,0,0],[1000,1000,1900],[0,0,-2000],[1000,-1000,-2000]):
            self.assertTrue(self.reachable(CUBE,3,p))
        for p in ([1001,0,0],[0,0,1901],[-1001,0,-2000]): self.assertFalse(self.reachable(CUBE,3,p))
        for n in (3,4,7): self.assertFalse(self.reachable(CUBE[:n],3,[0,0,0]))
        # A sloped bottom face extends down from its local height, not min Z.
        tilted=CUBE.copy();tilted[:,2]+=.2*tilted[:,0]
        self.assertTrue(self.reachable(tilted,3,[900,0,-200]))
        self.assertFalse(self.reachable(tilted,3,[0,0,2000]))

    def test_planar_forward_uses_gravity_in_all_modes_and_with_tilt(self):
        probes=[]
        for tilt in (0,.2):
            a=CUBE[:4].copy();a[:,2]+=tilt*a[:,0]
            for mode in (0,2):
                c=case((100,200,300),anchors=a);c['anchor_mode']=mode
                probes.append((c,0,0,lengths(c,False),np.array([100,200,3500.])))
        result=run(probes)
        self.assertTrue(np.all(result[:,0]==1))
        np.testing.assert_allclose(result[:,1:4],np.tile([100,200,300],(len(probes),1)),atol=.02)

    def test_high_anchor_distinguishes_two_reachable_low_plane_mirrors(self):
        probes=[]
        for a in (HP3,HP5):
            c=case((20,10,-400),anchors=a);c['anchor_mode']=1
            probes.append((c,0,0,lengths(c,False),np.array([20,10,-160.])))
        result=run(probes)
        self.assertTrue(np.all(result[:,0]==1))
        np.testing.assert_allclose(result[:,1:4],np.tile([20,10,-400],(2,1)),atol=.02)

    def test_forward_rejects_solutions_outside_configured_workspace(self):
        probes=[]
        for p in ([0,0,100],[0,0,-1500],[0,0,2100],[1300,0,0]):
            c=case(p,anchors=CUBE);c['anchor_mode']=3
            probes.append((c,0,0,lengths(c,False),np.zeros(3)))
        result=run(probes)
        np.testing.assert_array_equal(result[:,0],[1,1,0,0])

if __name__=='__main__': unittest.main()
