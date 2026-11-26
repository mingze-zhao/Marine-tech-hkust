"""Score common camera timestamps in a completed real Tank Dataset replay."""
from pathlib import Path
import argparse,json
import numpy as np
from scipy.spatial.transform import Rotation

def score(directory):
    est=np.loadtxt(directory/'poses.csv', delimiter=',', skiprows=1, ndmin=2)
    gt=np.loadtxt(directory/'ground_truth.csv', delimiter=',', skiprows=1, ndmin=2)
    # Integer nanoseconds avoid ambiguous matching. Both publishers stamp camera time.
    _,i,j=np.intersect1d(np.rint(est[:,0]*1e9).astype('int64'),
                          np.rint(gt[:,0]*1e9).astype('int64'),return_indices=True)
    if len(i)<2:
        raise ValueError('Two or more common image timestamps required')
    x,y=est[i,1:4],gt[j,1:4]
    re,rg=Rotation.from_quat(est[i,4:]),Rotation.from_quat(gt[j,4:])
    align=rg[0]*re[0].inv()
    e=align.apply(x-x[0])+y[0]-y
    a=np.rad2deg(((align*re).inv()*rg).magnitude())
    return dict(input='public short_test.bag',estimates=len(est),ground_truth=len(gt),exact_time_matches=len(i),
                relative_to_first_match=True,scale=1.,duration_scored_s=float(est[i[-1],0]-est[i[0],0]),
                start_time_s=float(est[i[0],0]),last_time_s=float(est[i[-1],0]),
                position_rmse_m=float(np.sqrt(np.mean((e*e).sum(axis=1)))),
                orientation_rmse_deg=float(np.sqrt(np.mean(a*a))),
                estimated_end_to_end_m=float(np.linalg.norm(x[-1]-x[0])),
                ground_truth_end_to_end_m=float(np.linalg.norm(y[-1]-y[0])))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);args=p.parse_args()
    print(json.dumps(score(args.run),indent=2))
