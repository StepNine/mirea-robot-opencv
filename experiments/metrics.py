"""Independent evaluation of the Gazebo CSV recordings (no control outputs)."""
import argparse
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np


def read_csv(file):
    with file.open() as stream:
        return list(csv.DictReader(stream))


def reference(name, length):
    t = np.linspace(0,1,2001)
    a = 2*np.pi*t
    if name=='line':
        return np.column_stack((length*t,0*t))
    if name=='circle':
        return np.column_stack((.46*np.sin(a),.46*(1-np.cos(a))))
    if name=='s_curve':
        return np.column_stack((1.38*t,.15*np.sin(a)**3))
    if name=='eight':
        return np.column_stack((.6*np.sin(a),.27*np.sin(2*a)))
    corners=np.array([[0,0],[1,0],[1,.55],[0,.55],[0,0]])
    return np.vstack([np.linspace(p,q,501) for p,q in zip(corners,corners[1:])])


def xy_clearance(robot, obstacle):
    # Rectangle containing all of the chassis, wheels and casters on the floor.
    angle=math.degrees(2*math.atan2(robot[3],robot[4]))
    a=((float(robot[1]),float(robot[2])),(.134,.131),angle)
    b=((float(obstacle[1]),float(obstacle[2])),(.22,.22),0.)
    if cv2.rotatedRectangleIntersection(a,b)[0]!=cv2.INTERSECT_NONE:
        return 0.
    aa,bb=cv2.boxPoints(a),cv2.boxPoints(b)
    return min(-cv2.pointPolygonTest(poly,(float(x),float(y)),True)
               for poly,pts in ((aa,bb),(bb,aa)) for x,y in pts)


def measure(folder, route, length):
    rows=read_csv(folder/'control.csv')
    truth=read_csv(folder/'truth.csv')
    if not rows:
        raise ValueError(f'{folder} has no camera decisions')
    if not truth:
        raise ValueError(f'{folder} has no independent pose trace')
    by_model={name:np.array([[float(r[k]) for k in ('t','x','y','qz','qw')] for r in truth if r['model']==name])
              for name in ('jetbot','box')}
    robot,box=by_model['jetbot'],by_model['box']
    ref=reference(route,length)
    gap=[xy_clearance(p,box[np.argmin(abs(box[:,0]-p[0]))]) for p in robot]
    # Match within a forward window so that the branches of a figure eight stay separate.
    index=0
    off=[]
    for x,y in robot[:,1:3]:
        segment=ref[max(0,index-6):index+90]
        d=np.hypot(segment[:,0]-x,segment[:,1]-y)
        index=max(0,index-6)+int(d.argmin())
        off.append(float(d.min()))
    seen=[r for r in rows if r['x']]
    pose_errors=[]; yaw_errors=[]
    for row in seen:
        r=robot[np.argmin(abs(robot[:,0]-float(row['t'])))]
        pose_errors.append(math.hypot(float(row['x'])-r[1],float(row['y'])-r[2]))
        dyaw=float(row['yaw'])-2*math.atan2(r[3],r[4])
        yaw_errors.append(abs(math.atan2(math.sin(dyaw),math.cos(dyaw))))
    events=[]
    for r in rows:
        if not events or events[-1][1]!=r['state']:
            events.append([float(r['t']),r['state']])
    contacts=read_csv(folder/'contacts.csv')
    touched=sorted(set(float(r['t']) for r in contacts if 'jetbot::' in r['name1']+r['name2']))
    goal=np.linalg.norm(robot[-1,1:3]-ref[-1])
    summary={'run':folder.name, 'route':route, 'end_state':events[-1][1], 'transitions':events,
             'end_s':float(robot[-1,0]), 'goal_error_m':float(goal), 'cross_track_rmse_m': float(np.sqrt(np.mean(np.square(off)))),
             'minimum_horizontal_gap_m':min(gap),'contact_timestamps':len(touched),
             'pose_xy_rmse_m':float(np.sqrt(np.mean(np.square(pose_errors)))) if seen else None,
             'yaw_mae_rad':float(np.mean(yaw_errors)) if seen else None,
             'pose_valid_fraction':len(seen)/len(rows),'frames_logged':len(rows),
             'motion_commands_in_wait_goal_fault':sum(abs(float(r['v']))+abs(float(r['w']))>1e-8 for r in rows if r['state'] in ('WAIT','GOAL','FAULT','BLOCKED')),
             'max_lateral_offset_m':float(np.max(abs(robot[:,2]))),'final_xy':robot[-1,1:3].tolist()}
    manifest=json.loads((folder/'manifest.json').read_text()) if (folder/'manifest.json').exists() else {}
    if manifest.get('controller')=='timed':
        t=np.maximum(0,robot[:,0]-float(seen[0]['t']))
        v,a=.10,.12
        end=length/v+v/a
        desired=np.where(t<v/a,.5*a*t**2,np.where(t<end-v/a,v*(t-.5*v/a),length-.5*a*np.maximum(0,end-t)**2))
        summary['timed_xy_rmse_m']=float(np.sqrt(np.mean((robot[:,1]-desired)**2+robot[:,2]**2)))
    if manifest.get('camera_off'):
        last_frame=max(float(r['t']) for r in rows if r['state']!='FAULT')
        fault=next((t for t,state in events if state=='FAULT'),None)
        summary['last_frame_s']=last_frame
        summary['fault_s']=fault
        summary['last_frame_to_fault_s']=None if fault is None else fault-last_frame
        if fault is not None:
            start=robot[np.argmin(abs(robot[:,0]-fault)),1:3]
            summary['drift_after_zero_m']=float(np.max(np.linalg.norm(robot[robot[:,0]>=fault,1:3]-start,axis=1)))
    with (folder/'evaluation.csv').open('w') as f:
        out=csv.writer(f);out.writerow(['t','x','y','cross_track_m','horizontal_gap_m'])
        out.writerows((r[0],r[1],r[2],d,g) for r,d,g in zip(robot,off,gap))
    (folder/'metrics.json').write_text(json.dumps(summary,indent=2))
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('--route',default='line');p.add_argument('--length',type=float,default=1.38)
    args=p.parse_args();print(json.dumps(measure(args.folder,args.route,args.length),indent=2))
