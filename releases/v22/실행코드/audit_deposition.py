from pathlib import Path
import argparse,hashlib,json
import numpy as np,polars as pl

def edge_fingerprint(path):
    frame=pl.read_csv(path).sort(['robot_id','time_s'])
    xyz=frame.select('x_mm','y_mm','z_mm').to_numpy().astype(np.float32)
    robot=frame['robot_id'].to_numpy();mode=frame['mode'].to_numpy()
    selected=(mode[:-1]=='D')&(robot[:-1]==robot[1:])
    edges=np.column_stack([xyz[:-1],xyz[1:]])[selected]
    exact=edges.copy();exact[exact==0]=0 # canonical +0
    records=exact.view(np.dtype((np.void,exact.dtype.itemsize*6))).ravel()
    fingerprint=hashlib.sha256(np.sort(records).tobytes()).hexdigest()
    snapped=np.round(edges.astype(np.float64),4);snapped[snapped==0]=0
    coarse=snapped.view(np.dtype((np.void,snapped.dtype.itemsize*6))).ravel()
    return {'edges':len(edges),'exact_float32_sha256':fingerprint,'snap_0.0001mm_sha256':hashlib.sha256(np.sort(coarse).tobytes()).hexdigest()}

def audit(baseline,candidate):
    a=edge_fingerprint(baseline);b=edge_fingerprint(candidate)
    return {'baseline':a,'candidate':b,'exact_directed_edges_identical':a['edges']==b['edges'] and a['exact_float32_sha256']==b['exact_float32_sha256'],
            'snap_directed_edges_identical':a['edges']==b['edges'] and a['snap_0.0001mm_sha256']==b['snap_0.0001mm_sha256']}

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('baseline',type=Path);ap.add_argument('candidate',type=Path);args=ap.parse_args()
    print(json.dumps(audit(args.baseline,args.candidate),indent=2))
