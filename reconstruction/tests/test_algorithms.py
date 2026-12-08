"""Independent geometric/failure checks, rather than implementation snapshots."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from m20_navsim.maps import synthetic_map, GridMap, read_pcd, MAP_DIR
from m20_navsim.geometry import transform, integrate
from m20_navsim.localization import Localizer, BranchAndBoundRelocalizer
from m20_navsim.planning import HybridAStar, TemplatePlanner, LinePlanner
from m20_navsim.terrain import ElevationTraversability
from m20_navsim.registration3d import InertialState, PointToPlaneICP, pose_matrix, deskew3d


class ReconstructionChecks(unittest.TestCase):
    def setUp(self):
        self.rng=np.random.default_rng(23)

    def test_global_path_routes_around_wall_with_full_footprint(self):
        grid=synthetic_map()
        path=HybridAStar(grid).plan([2,2,0],[19,12,0])
        self.assertGreater(len(path),10)
        self.assertTrue(all(grid.footprint_free(p) for p in path))
        self.assertLess(np.linalg.norm(path[-1,:2]-[19,12]),1e-8)
        # Direct line crosses the wall: the test actually requires obstacle avoidance.
        line=np.linspace([2.,2.],[19.,12.],200)
        self.assertTrue(grid.blocked(line).any())

    def test_disconnected_goal_and_outside_start_return_no_path(self):
        occupied=np.zeros((50,70),bool);occupied[:,34:37]=True
        m=GridMap(occupied,.1,[0,0])
        self.assertEqual(HybridAStar(m,config={"max_expansions":1000}).plan([1,2,0],[6,2,0]).size,0)
        self.assertEqual(HybridAStar(m).plan([-1,0,0],[6,2,0]).size,0)

    def test_real_template_shape_and_blocked_command(self):
        p=TemplatePlanner();self.assertEqual(p.points.shape,(4641,10,2))
        # All available directions are blocked inside the conservative footprint.
        angles=np.linspace(-np.pi,np.pi,200)
        obstacles=.35*np.c_[np.cos(angles),np.sin(angles)]
        path=np.c_[np.linspace(0,3,30),np.zeros(30),np.zeros(30)]
        command=p.command([0,0,0],path,obstacles)
        self.assertTrue(np.allclose(command,0))
        self.assertEqual(p.state,"blocked")

    def test_line_controller_stops_and_finishes_yaw(self):
        p=LinePlanner()
        command=p.command([0,0,0],[3,0,0],[[.4,0]])
        self.assertTrue(np.allclose(command,0))
        command=p.command([3,0,.5],[3,0,0])
        self.assertLess(command[2],0)
        self.assertEqual(p.state,"FinalYaw")

    def test_lidar_localization_recovery_and_timestamp_fault(self):
        m=synthetic_map();truth=np.array([4.,3.,.35]);scan=m.lidar(truth,self.rng)
        localizer=Localizer(m.boundary_points());localizer.initialize(truth+[.12,-.08,.02])
        for i in range(65):
            result=localizer.update(scan,[0.,0.,0.],0.,i*.1)
            if i<5:self.assertFalse(result["global_inserted"])
        self.assertEqual(result["state"],"tracking")
        self.assertLess(np.linalg.norm(result["pose"][:2]-truth[:2]),.08)
        for i in range(65,85):result=localizer.update([], [0.,0.,0.],0.,i*.1)
        self.assertEqual(result["state"],"lost")
        for i in range(85,150):result=localizer.update(scan,[0.,0.,0.],0.,i*.1)
        self.assertEqual(result["state"],"tracking")
        result=localizer.update(scan,[0.,0.,0.],0.,1.)
        self.assertEqual(result["state"],"lost")
        self.assertEqual(localizer.monitor.state,"lost")

    def test_branch_bound_matches_bruteforce_discrete_optimum(self):
        # An asymmetric point set and a very small lattice can be exhaustively checked.
        from scipy.spatial import cKDTree
        points=self.rng.uniform(-2,2,(40,2));scan=points[:20]-[.5,-.25]
        search=BranchAndBoundRelocalizer(points,resolution=.25,yaw_step=.5,threshold=.08)
        result=search.search(scan,([0,-.5],[1,0]),yaw_bounds=(0,.01))
        scores=[]
        tree=cKDTree(points)
        for x in np.arange(0,1.01,.25):
            for y in np.arange(-.5,.01,.25):
                scores.append(np.mean(tree.query(scan+[x,y])[0]<=.08))
        self.assertEqual(result["score"],max(scores))
        self.assertTrue(result["optimal_on_lattice"])
        cancelled=search.search(scan,([0,-.5],[1,0]),yaw_bounds=(0,.01),cancel=lambda:True)
        self.assertFalse(cancelled["success"])

    def test_terrain_ramp_obstacle_and_unknown(self):
        xy=np.array([(x,y) for x in np.arange(.025,2,.05) for y in np.arange(.025,2,.05)])
        ramp=np.c_[xy,.1*xy[:,0]]
        terrain=ElevationTraversability()
        result=terrain.build(ramp,.1,[0,0],(22,22))
        self.assertLess(np.nanmax(result["roughness"]),.02)
        self.assertFalse(result["obstacle"].any())
        self.assertTrue(result["unknown"][-1,-1])
        raised=ramp[(xy[:,0]>.8)&(xy[:,0]<1.1)&(xy[:,1]>.8)&(xy[:,1]<1.1)].copy();raised[:,2]+=.5
        result=terrain.build(np.vstack([ramp,raised]),.1,[0,0],(22,22))
        self.assertTrue(result["obstacle"].any())

    def test_six_dof_registration_on_shipped_pointcloud(self):
        p=read_pcd(MAP_DIR/"full_cloud.pcd",stride=5)
        p=p[np.linalg.norm(p[:,:2],axis=1)<12.]
        ids=self.rng.choice(len(p),2500,replace=False)
        truth=pose_matrix([1.2,-.7,.1,.01,-.02,.12])
        scan=(p[ids]-truth[:3,3])@truth[:3,:3]+self.rng.normal(0,.005,(len(ids),3))
        result=PointToPlaneICP(p).align(scan,pose_matrix([1.3,-.6,.15,.03,-.01,.15]))
        self.assertLess(np.linalg.norm(result["pose"][:3,3]-truth[:3,3]),.015)
        self.assertLess(Rotation.from_matrix(result["pose"][:3,:3].T@truth[:3,:3]).magnitude(),.005)
        self.assertGreater(result["inlier_ratio"],.95)

    def test_imu_gravity_and_motion_deskew(self):
        state=InertialState()
        for _ in range(100):state.propagate([0.,0.,9.80511],[0.,0.,0.],.01)
        self.assertLess(np.linalg.norm(state.position),1e-9)
        self.assertLess(np.linalg.norm(state.velocity),1e-9)
        # A fixed world point must coincide after correcting acquisition motion.
        acquisitions=np.array([pose_matrix([i*.1,0,0,0,0,i*.03]) for i in range(10)])
        world=np.array([3.,2.,1.])
        returns=np.array([(world-p[:3,3])@p[:3,:3] for p in acquisitions])
        corrected=deskew3d(returns,acquisitions,acquisitions[-1])
        self.assertLess(np.max(np.linalg.norm(corrected-corrected[0],axis=1)),1e-9)


if __name__=="__main__":unittest.main()
