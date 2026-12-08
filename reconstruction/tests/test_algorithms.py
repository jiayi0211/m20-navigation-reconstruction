"""Independent geometric/failure checks, rather than implementation snapshots."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from m20_navsim.maps import synthetic_map, GridMap, read_pcd, MAP_DIR
from m20_navsim.geometry import transform, integrate
from m20_navsim.localization import (
    Localizer, PointToLineICP, BranchAndBoundRelocalizer, FixedLagSmoother, _se2_odom_residual_jacobians
)
from m20_navsim.mapping import LidarMapper
from m20_navsim.planning import HybridAStar, TemplatePlanner, LinePlanner
from m20_navsim.terrain import ElevationTraversability
from m20_navsim.registration3d import (
    InertialState, PointToPlaneICP, PoseGraph6D, Localizer6D, BBS3D, pose_matrix, deskew3d,
    _se3_relative_residual_jacobians, _se3_boxplus
)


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

    def test_template_planner_narrow_corridor_and_braking_safety(self):
        p=TemplatePlanner({"maxSpeedX":1.,"maxSpeedY":.5})
        # 0.90m-wide corridor (+/-0.45m walls): wider than 0.50m robot width + margin,
        # narrower than the legacy 1.10m circumscribed circle diameter.
        xs=np.linspace(-1.,4.,100)
        walls=np.vstack([np.c_[xs,np.full_like(xs,.45)],np.c_[xs,np.full_like(xs,-.45)]])
        path=np.c_[np.linspace(0,3.5,35),np.zeros(35),np.zeros(35)]
        cmd=p.command([0.,0.,0.],path,walls)
        self.assertEqual(p.state,"track")
        self.assertGreater(cmd[0],0.05)
        # Wall right in front inside braking distance must stop the robot.
        front_wall=np.c_[np.full(40,.55),np.linspace(-.6,.6,40)]
        p.last=np.array([.8,0.,0.])
        cmd_stop=p.command([0.,0.,0.],path,front_wall)
        self.assertTrue(np.allclose(cmd_stop,0))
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

    def test_icp_degeneracy_projection_in_featureless_corridor(self):
        # Two parallel walls along x: y and yaw are observable, x is degenerate.
        xs=np.linspace(-6.,6.,120)
        corridor=np.vstack([np.c_[xs,np.full_like(xs,2.0)],np.c_[xs,np.full_like(xs,-2.0)]])
        icp=PointToLineICP(corridor)
        scan_xs=np.linspace(-3.,3.,40)
        scan=np.vstack([np.c_[scan_xs,np.full_like(scan_xs,2.0)],np.c_[scan_xs,np.full_like(scan_xs,-2.0)]])
        init=np.array([0.4,0.12,0.03])
        match=icp.align(scan,init)
        self.assertTrue(match.degenerate)
        # Observable y and yaw should be corrected while unobservable x stays near init.
        self.assertLess(abs(match.pose[1]),0.02)
        self.assertLess(abs(match.pose[2]),0.01)
        self.assertLess(abs(match.pose[0]-init[0]),0.05)

    def test_fixed_lag_smoother_analytic_jacobian_and_schur_marginalization(self):
        p0=np.array([1.2,-0.5,0.42])
        p1=np.array([1.8,-0.1,0.55])
        delta=np.array([0.65,0.12,0.10])
        r0,j0,j1=_se2_odom_residual_jacobians(p0,p1,delta)
        eps=1e-7
        for k in range(3):
            dp=np.zeros(3);dp[k]=eps
            r_plus,_ ,_=_se2_odom_residual_jacobians(p0+dp,p1,delta)
            r_minus,_,_=_se2_odom_residual_jacobians(p0-dp,p1,delta)
            self.assertLess(np.max(np.abs((r_plus-r_minus)/(2*eps)-j0[:,k])),1e-6)
            r_plus,_ ,_=_se2_odom_residual_jacobians(p0,p1+dp,delta)
            r_minus,_,_=_se2_odom_residual_jacobians(p0,p1-dp,delta)
            self.assertLess(np.max(np.abs((r_plus-r_minus)/(2*eps)-j1[:,k])),1e-6)
        # On a pure translation chain with Gaussian factors (huber_delta=1e6),
        # Schur-marginalized sliding window must match full-batch MAP exactly.
        batch=FixedLagSmoother(lag=100.,max_frames=100,max_iterations=12,huber_delta=1e6)
        windowed=FixedLagSmoother(lag=100.,max_frames=4,max_iterations=12,huber_delta=1e6)
        cov=np.diag([0.05**2,0.05**2,0.02**2])
        for i in range(10):
            pred=np.array([i*0.3,0.0,0.0])
            prior=np.array([i*0.3+0.02*(-1)**i,0.01*np.sin(i),0.0]) if i>=2 else None
            p_b=batch.add(i*0.1,pred,np.array([0.3,0.0,0.0]),prior,cov)
            p_w=windowed.add(i*0.1,pred,np.array([0.3,0.0,0.0]),prior,cov)
        self.assertLess(np.linalg.norm(p_b-p_w),1e-6)

    def test_pose_graph_6d_analytic_jacobian_and_schur_marginalization(self):
        a=pose_matrix([0.5,-0.3,0.2,0.05,-0.04,0.3])
        b=pose_matrix([1.1,0.2,0.25,0.08,-0.02,0.45])
        rel=pose_matrix([0.6,0.1,0.04,0.02,0.01,0.12])
        r0,ja,jb=_se3_relative_residual_jacobians(a,b,rel)
        eps=1e-7
        for k in range(6):
            dp=np.zeros(6);dp[k]=eps
            rp,_,_=_se3_relative_residual_jacobians(_se3_boxplus(a,dp),b,rel)
            rm,_,_=_se3_relative_residual_jacobians(_se3_boxplus(a,-dp),b,rel)
            self.assertLess(np.max(np.abs((rp-rm)/(2*eps)-ja[:,k])),1e-5)
            rp,_,_=_se3_relative_residual_jacobians(a,_se3_boxplus(b,dp),rel)
            rm,_,_=_se3_relative_residual_jacobians(a,_se3_boxplus(b,-dp),rel)
            self.assertLess(np.max(np.abs((rp-rm)/(2*eps)-jb[:,k])),1e-5)
        graph=PoseGraph6D(window=4)
        cov=np.diag([0.03**2]*3+[0.01**2]*3)
        rel_step=pose_matrix([0.2,0.,0.,0.,0.,0.02])
        cur=np.eye(4)
        for i in range(10):
            cur=cur@rel_step
            prior=_se3_boxplus(cur,np.array([0.01,-0.01,0.005,0.,0.,0.002])) if i>=2 else None
            out=graph.add(cur,rel_step if i else None,prior,cov)
        self.assertEqual(len(graph.frames),4)
        self.assertLess(np.linalg.norm(out[:3,3]-cur[:3,3]),0.03)

    def test_bbs3d_hierarchical_relocalization_on_shipped_pcd(self):
        p=read_pcd(MAP_DIR/"full_cloud.pcd",stride=10)
        p=p[np.linalg.norm(p[:,:2],axis=1)<10.]
        ids=self.rng.choice(len(p),600,replace=False)
        truth=pose_matrix([1.5,-1.0,0.0,0.01,-0.01,0.35])
        scan=(p[ids]-truth[:3,3])@truth[:3,:3]+self.rng.normal(0,0.01,(len(ids),3))
        bbs=BBS3D(p,min_voxel_res=0.5,max_level=5)
        res=bbs.search(scan,trans_bounds=([-1.0,-3.0,-0.5],[4.0,1.0,0.5]),
                       roll_bounds=(-0.02,0.02),pitch_bounds=(-0.02,0.02),
                       yaw_bounds=(0.0,0.7),rp_step=0.02,yaw_step=np.deg2rad(10.0),
                       refine_icp=True)
        self.assertTrue(res["success"])
        self.assertLess(np.linalg.norm(res["pose"][:3,3]-truth[:3,3]),0.05)
        self.assertLess(Rotation.from_matrix(res["pose"][:3,:3].T@truth[:3,:3]).magnitude(),0.02)

    def test_localizer_6d_eskf_estimates_imu_biases(self):
        p=read_pcd(MAP_DIR/"full_cloud.pcd",stride=10)
        p=p[np.linalg.norm(p[:,:2],axis=1)<10.]
        ids=self.rng.choice(len(p),1200,replace=False)
        truth=pose_matrix([0.4,-0.3,0.0,0.0,0.0,0.1])
        scan=(p[ids]-truth[:3,3])@truth[:3,:3]+self.rng.normal(0,0.004,(len(ids),3))
        loc=Localizer6D(p,initial_pose=truth)
        true_bg=np.array([0.01,-0.015,0.02])
        true_ba=np.array([0.08,-0.06,0.05])
        imu_acc=np.array([0.0,0.0,9.80511])+true_ba
        imu_gyr=true_bg.copy()
        for i in range(25):
            samples=[(0.02,imu_acc,imu_gyr) for _ in range(5)]
            out=loc.update(scan,samples,(i+1)*0.1)
        self.assertLess(np.linalg.norm(out["pose"][:3,3]-truth[:3,3]),0.03)
        # ESKF must move gyro & accel bias estimates significantly toward the true biases.
        self.assertLess(np.linalg.norm(out["gyro_bias"]-true_bg),np.linalg.norm(true_bg)*0.5)
        self.assertLess(np.linalg.norm(out["accel_bias"]-true_ba),np.linalg.norm(true_ba)*0.6)

    def test_lidar_mapper_incremental_submap_accuracy(self):
        grid=synthetic_map()
        mapper=LidarMapper()
        pose=np.array([3.0,3.0,0.0])
        mapper.pose=pose.copy()
        for _ in range(20):
            scan=grid.lidar(pose,self.rng,beams=180)
            delta=np.array([0.1,0.0,0.0])
            pose=integrate(pose,[1.0,0.0,0.0],0.1)
            est=mapper.update(scan,delta,0.0)
        self.assertLess(np.linalg.norm(est[:2]-pose[:2]),0.15)
        self.assertIsNotNone(mapper._submap_icp)
        self.assertGreater(len(mapper._voxel_map),50)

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


    def test_hybrid_astar_same_cell_collision_not_masked(self):
        # Two poses in the exact same (grid_x, grid_y, yaw_bin) cell:
        # one footprint-free, one colliding with an adjacent wall.
        occ = np.zeros((40, 40), dtype=bool)
        occ[:, 20:] = True  # wall starts at x = 4.0m (resolution 0.2m)
        grid = GridMap(occ, 0.2, np.array([0.0, 0.0]))
        planner = HybridAStar(grid)
        # Footprint half-length along +x is 0.45m; cell x=17 covers [3.4, 3.6).
        # At x=3.45, front edge is 3.90m (free); at x=3.58, front edge is 4.03m (colliding).
        free_pose = np.array([3.45, 4.0, 0.0])
        colliding_pose = np.array([3.58, 4.0, 0.0])
        self.assertEqual(tuple(grid.indices(free_pose[:2])), tuple(grid.indices(colliding_pose[:2])))
        self.assertTrue(grid.footprint_free(free_pose))
        self.assertFalse(grid.footprint_free(colliding_pose))
        # Check free first, then colliding (previously cached as safe!).
        self.assertTrue(planner._footprint_free_exact(free_pose))
        self.assertFalse(planner._footprint_free_exact(colliding_pose))

    def test_bbs3d_rejects_zero_match_and_icp_failure(self):
        p = read_pcd(MAP_DIR / "full_cloud.pcd", stride=8)
        p = p[np.linalg.norm(p[:, :2], axis=1) < 10.0]
        bbs = BBS3D(p, min_voxel_res=0.25, max_level=4)
        # Scan far outside the map: zero voxel matches even with score_threshold=0.0.
        far_scan = p[:150] + np.array([500.0, 500.0, 0.0])
        res_zero = bbs.search(
            far_scan,
            trans_bounds=([-1.0, -1.0, -0.5], [1.0, 1.0, 0.5]),
            yaw_bounds=(-0.3, 0.3),
            yaw_step=0.2,
            score_threshold=0.0,
        )
        self.assertFalse(res_zero["success"])
        self.assertIsNone(res_zero["pose"])
        self.assertEqual(res_zero["score"], 0)
        # Coarse hit that fails strict ICP refinement gate must also return success=False.
        noisy_scan = p[:200] + self.rng.normal(0.0, 0.18, (200, 3))
        res_bad_icp = bbs.search(
            noisy_scan,
            trans_bounds=([-0.5, -0.5, -0.25], [0.5, 0.5, 0.25]),
            yaw_bounds=(-0.2, 0.2),
            yaw_step=0.2,
            score_threshold=0.05,
            refine_max_rmse=0.01,
        )
        self.assertFalse(res_bad_icp["success"])
        self.assertIsNone(res_bad_icp["pose"])
        self.assertEqual(res_bad_icp["reason"], "icp_rejected")

    def test_degeneracy_covariance_and_smoother_no_corridor_overconstraint(self):
        # 2D corridor parallel walls along x -> x is unobservable, y is observable.
        xs = np.linspace(-8.0, 8.0, 320)
        map_pts = np.vstack([np.c_[xs, np.full_like(xs, -1.5)], np.c_[xs, np.full_like(xs, 1.5)]])
        scan_xs = np.linspace(-4.0, 4.0, 120)
        scan = np.vstack([np.c_[scan_xs, np.full_like(scan_xs, -1.5)], np.c_[scan_xs, np.full_like(scan_xs, 1.5)]])
        match = PointToLineICP(map_pts).align(scan, np.array([0.0, 0.05, 0.0]))
        self.assertTrue(match.degenerate)
        # Unobservable x-variance must remain very large (weak constraint), observable y small.
        self.assertGreaterEqual(match.covariance[0, 0], 1e3)
        self.assertLess(match.covariance[1, 1], 0.1)
        # FixedLagSmoother must trust odometry along unobservable x while correcting y.
        smoother = FixedLagSmoother()
        smoother.add(0.0, np.array([0.0, 0.0, 0.0]), np.zeros(3),
                     prior=np.array([0.0, 0.0, 0.0]), covariance=np.diag([1e-3, 1e-3, 1e-4]))
        for k in range(1, 5):
            # True odom moves +0.5m along x per step; degenerate ICP prior falsely says x=0.0, y=0.2.
            pred = np.array([0.5 * k, 0.0, 0.0])
            prior_pose = np.array([0.0, 0.2, 0.0]) if k == 4 else None
            prior_cov = match.covariance if k == 4 else None
            est = smoother.add(0.1 * k, pred, np.array([0.5, 0.0, 0.0]), prior=prior_pose, covariance=prior_cov)
        self.assertAlmostEqual(est[0], 2.0, delta=0.05)
        self.assertAlmostEqual(est[1], 0.2, delta=0.05)
        # 3D planar floor + corridor walls along x -> x is unobservable, z is observable.
        gx = np.linspace(-6.0, 6.0, 40)
        gy = np.linspace(-1.5, 1.5, 12)
        fx, fy = np.meshgrid(gx, gy)
        floor = np.c_[fx.ravel(), fy.ravel(), np.zeros(fx.size)]
        gz = np.linspace(0.0, 2.0, 10)
        wx, wz = np.meshgrid(gx, gz)
        wall_l = np.c_[wx.ravel(), np.full(wx.size, -1.5), wz.ravel()]
        wall_r = np.c_[wx.ravel(), np.full(wx.size, 1.5), wz.ravel()]
        cloud3d = np.vstack([floor, wall_l, wall_r])
        scan3d = cloud3d[np.abs(cloud3d[:, 0]) < 3.0]
        res3d = PointToPlaneICP(cloud3d).align(scan3d, pose_matrix([0.0, 0.05, 0.05, 0.0, 0.0, 0.0]))
        self.assertTrue(res3d["degenerate"])
        self.assertGreaterEqual(res3d["covariance"][0, 0], 1e3)
        self.assertLess(res3d["covariance"][2, 2], 0.1)
        info6, _ = PoseGraph6D._prior_info(res3d["covariance"])
        self.assertLess(info6[0, 0], 1e-2)
        self.assertGreater(info6[2, 2], 1.0)

    def test_dynamic_replanning_triggers_and_detours_without_collision(self):
        import tempfile
        from m20_navsim.simulation import run_navigation
        with tempfile.TemporaryDirectory() as tmp:
            metrics = run_navigation(scenario="dynamic", output=tmp, seed=7)
        self.assertTrue(metrics["success"])
        self.assertEqual(metrics["collisions"], 0)
        self.assertGreaterEqual(metrics["dynamic_replans"], 1)
        self.assertEqual(metrics["unsafe_commands_during_loss"], 0)

if __name__=="__main__":unittest.main()
