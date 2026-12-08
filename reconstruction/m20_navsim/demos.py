"""Reproducible evidence-independent demonstrations of the remaining kernels."""
from pathlib import Path
import json
import os
import numpy as np
from scipy.spatial.transform import Rotation
from .maps import MAP_DIR, read_pcd, synthetic_map
from .registration3d import PointToPlaneICP, pose_matrix, transform3d, Localizer6D
from .localization import Localizer
from .terrain import ElevationTraversability
from .mapping import LidarMapper
from .geometry import integrate, between


def run(output):
    os.environ.setdefault("MPLCONFIGDIR","/tmp/m20-matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    rng=np.random.default_rng(5)
    cloud=read_pcd(MAP_DIR/"full_cloud.pcd",5)
    cloud=cloud[np.linalg.norm(cloud[:,:2],axis=1)<12]
    ids=rng.choice(len(cloud),2500,replace=False)
    truth=pose_matrix([1.2,-.7,.1,.01,-.02,.12])
    initial=pose_matrix([1.3,-.6,.15,.03,-.01,.15])
    scan=(cloud[ids]-truth[:3,3])@truth[:3,:3]+rng.normal(0,.005,(len(ids),3))
    result=PointToPlaneICP(cloud).align(scan,initial)
    translation_error=float(np.linalg.norm(result["pose"][:3,3]-truth[:3,3]))
    rotation_error=float(Rotation.from_matrix(result["pose"][:3,:3].T@truth[:3,:3]).magnitude())
    metrics={"pointcloud_6dof":{"map_points":len(cloud),"scan_points":len(scan),
                              "translation_error_m":translation_error,"rotation_error_rad":rotation_error,
                              "rmse_m":result["rmse"],"inlier_ratio":result["inlier_ratio"],
                              "converged":result["converged"],"iterations":result["iterations"],
                              "sensor_model":"Sampled shipped 3D map + 5mm Gaussian noise; not a real lidar recording"}}
    fig,axes=plt.subplots(1,2,figsize=(11,5))
    for ax,pose,title in zip(axes,[initial,result["pose"]],["Before registration","After 6DoF point-to-plane ICP"]):
        ax.scatter(cloud[::12,0],cloud[::12,1],s=1,c="#bcc5c8",alpha=.6)
        p=transform3d(scan,pose);ax.scatter(p[:,0],p[:,1],s=2,c=p[:,2],cmap="viridis",vmin=0,vmax=3)
        ax.set(xlabel="Map x (m)",ylabel="Map y (m)",title=title);ax.axis("equal")
    fig.tight_layout();fig.savefig(output/"registration3d.png",dpi=150);plt.close(fig)
    # Exercise the 6DoF graph/IMU chain at rest in the scanner's body orientation.
    loc6=Localizer6D(cloud,initial)
    acceleration=truth[:3,:3].T@np.array([0,0,9.80511])
    for i in range(12):
        estimate6=loc6.update(scan,[(.01,acceleration,np.zeros(3))]*10,i*.1,np.eye(4))
    metrics["fusion_6dof"]={"frames":12,"accepted_frames":estimate6["accepted_frames"],
                           "state":estimate6["state"],"translation_error_m":float(np.linalg.norm(estimate6["pose"][:3,3]-truth[:3,3])),
                           "limits":"Pose-only graph; IMU biases fixed; a 12-frame stationary kernel test"}
    m=synthetic_map();pose=np.array([4.,3.,.35]);s=m.lidar(pose,rng,beams=180)
    localizer=Localizer(m.boundary_points())
    reloc=localizer.relocalize(s,bounds=([1,1],[7,6]),timeout=15.)
    metrics["relocalization"]={k:v for k,v in reloc.items() if k!="pose"}
    metrics["relocalization"]["position_error_m"]=float(np.linalg.norm(reloc["pose"][:2]-pose[:2]))
    metrics["relocalization"]["search_bounds"]=[[1,1],[7,6]]
    # Rebuild a local occupancy map from noisy scans and noisy odometry only.
    mapper=LidarMapper(shape=(260,300),origin=(-12.,-12.))
    truth_pose=np.array([3.,3.,0.]);initial_truth=truth_pose.copy();estimated=[];actual=[]
    for i in range(90):
        command=np.array([.45,0.,.2]) if i else np.zeros(3)
        truth_pose=integrate(truth_pose,command,.1)
        scan2=m.lidar(truth_pose,rng,beams=120,max_range=10.)
        measured=command+rng.normal(0,[.012,.008,.004],3)
        delta=integrate(np.zeros(3),measured,.1)
        estimated.append(mapper.update(scan2,delta,command[2]*.1+rng.normal(0,.0006)))
        actual.append(between(initial_truth,truth_pose))
    estimated,actual=np.array(estimated),np.array(actual)
    metrics["mapping"]={"frames":90,"position_rmse_m":float(np.sqrt(np.mean(np.sum((estimated[:,:2]-actual[:,:2])**2,axis=1)))),
                        "map_points":len(mapper.points),"observed_cells":int(mapper.observed.sum()),
                        "limits":"SE2 scan-to-map + log-odds; no IKFoM or loop closure"}
    np.savez_compressed(output/"rebuilt_map.npz",logodds=mapper.logodds,observed=mapper.observed,
                        points=mapper.points,estimated=estimated,truth=actual,origin=mapper.origin,resolution=mapper.resolution)
    fig,ax=plt.subplots(figsize=(7,6));grid=mapper.grid()
    image=np.where(grid.unknown,.5,np.where(grid.occupied,1.,0.))
    ax.imshow(image,origin="lower",cmap="gray_r",extent=[-12.,18.,-12.,14.])
    ax.plot(actual[:,0],actual[:,1],label="Truth in initial frame",c="#187c67")
    ax.plot(estimated[:,0],estimated[:,1],label="Scan-to-map estimate",c="#e38836")
    ax.set(xlabel="Local map x (m)",ylabel="Local map y (m)",title="Rebuilt occupancy map from noisy sensors")
    ax.legend();fig.tight_layout();fig.savefig(output/"mapping.png",dpi=150);plt.close(fig)
    xy=np.array([(x,y) for x in np.arange(.025,4,.05) for y in np.arange(.025,3,.05)])
    ground=np.c_[xy,.1*xy[:,0]]
    obstacle=ground[(xy[:,0]>1.7)&(xy[:,0]<2.3)&(xy[:,1]>1.2)&(xy[:,1]<1.8)].copy();obstacle[:,2]+=.5
    layers=ElevationTraversability().build(np.vstack([ground,obstacle]),.1,[0,0],(32,42))
    metrics["terrain"]={"obstacle_cells":int(layers["obstacle"].sum()),"unknown_cells":int(layers["unknown"].sum()),
                        "obstacle_detected":bool(layers["obstacle"].any()),"costmap_enabled":layers["costmap_enabled"]}
    fig,axes=plt.subplots(1,3,figsize=(11,4))
    for ax,key,title in zip(axes,["height","roughness","obstacle"],["Elevation (m)","Plane residual RMS (m)","Obstacle mask"]):
        im=ax.imshow(layers[key],origin="lower",extent=[0,4.2,0,3.2],cmap="magma")
        ax.set(title=title,xlabel="x (m)",ylabel="y (m)");fig.colorbar(im,ax=ax,fraction=.04)
    fig.tight_layout();fig.savefig(output/"terrain.png",dpi=150);plt.close(fig)
    (output/"metrics.json").write_text(json.dumps(metrics,indent=2,ensure_ascii=False)+"\n")
    if not(translation_error<.015 and rotation_error<.005 and reloc["success"] and layers["obstacle"].any()):
        raise RuntimeError("Kernel validation failed")
    return metrics


if __name__=="__main__":
    import argparse
    p=argparse.ArgumentParser();p.add_argument("--output",type=Path,default=Path(__file__).resolve().parents[1]/"results/kernels")
    print(json.dumps(run(p.parse_args().output),indent=2,ensure_ascii=False))
