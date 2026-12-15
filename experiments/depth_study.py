"""Replay the recorded RGB frames with the official FCN-Mobilenet ONNX on CPU."""
import argparse
import csv
import json
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.stats import spearmanr

parser = argparse.ArgumentParser()
parser.add_argument('model',type=Path)
parser.add_argument('output',type=Path)
parser.add_argument('--calibrate',type=Path,nargs='+',required=True)
parser.add_argument('--evaluate',type=Path,nargs='+',required=True)
args = parser.parse_args()
args.output.mkdir(parents=True,exist_ok=True)
cv2.setNumThreads(1)
net = cv2.dnn.readNetFromONNX(str(args.model))
fx = 200/np.tan(1.44/2)
records = []
geometry_floor = []
detections = []
for folder in args.calibrate+args.evaluate:
    with (folder/'truth.csv').open() as file:
        truth=list(csv.DictReader(file))
    series = {model:np.array([[float(r[k]) for k in ('t','x','y','qz','qw')] for r in truth if r['model']==model])
              for model in ('jetbot','box')}
    for fname in sorted(folder.glob('*.jpg')):
        stamp=float(fname.name.split('_')[0])
        im=cv2.imread(str(fname))
        hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
        mask=cv2.inRange(hsv,(0,100,55),(9,255,255)) | cv2.inRange(hsv,(170,100,55),(179,255,255))
        objects=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
        robot,box = (s[np.argmin(abs(s[:,0]-stamp))] for s in series.values())
        heading=2*np.arctan2(robot[3],robot[4])
        corners=np.array([[box[1]+x,box[2]+y,z] for x in (-.11,.11) for y in (-.11,.11) for z in (.001,.221)])
        dx,dy=corners[:,0]-robot[1],corners[:,1]-robot[2]
        forward=dx*np.cos(heading)+dy*np.sin(heading)
        expected=None
        if np.all(forward>.018):
            uu=200+fx*(dx*np.sin(heading)-dy*np.cos(heading))/forward
            vv=150+fx*(.111-corners[:,2])/forward
            lo=np.maximum([0,0],[uu.min(),vv.min()])
            hi=np.minimum([400,300],[uu.max(),vv.max()])
            if np.all(hi-lo>=8): expected=np.r_[lo,hi]
        bbox=cv2.boundingRect(max(objects,key=cv2.contourArea)) if objects else None
        if folder in args.evaluate:
            iou=0.
            if bbox and expected is not None:
                x,y,w,h=bbox
                overlap=np.maximum(0,np.minimum([x+w,y+h],expected[2:])-np.maximum([x,y],expected[:2])).prod()
                iou=overlap/(w*h+np.prod(expected[2:]-expected[:2])-overlap)
            detections.append((stamp,expected is not None,bbox is not None and min(bbox[2:])>=8,iou))
        if not bbox:
            continue
        x,y,w,h=bbox
        if min(w,h)<8 or x<=1 or x+w>=im.shape[1]-1 or y<=1 or y+h>=im.shape[0]-1:
            continue
        # Optical-axis coordinate of the centre of the box's near X face.
        z=(box[1]-.11-robot[1])*np.cos(heading)+(box[2]-robot[2])*np.sin(heading)
        geom=fx*.22/h
        if folder in args.evaluate and y+h>151:
            geometry_floor.append(abs(fx*.111/(y+h-150)-z))
        t=time.perf_counter()
        net.setInput(cv2.dnn.blobFromImage(im,1/255,(224,224),swapRB=True,crop=False))
        raw=net.forward().squeeze()
        ms=(time.perf_counter()-t)*1000
        field=cv2.resize(raw,(im.shape[1],im.shape[0]))
        roi=field[y+h//4:y+3*h//4,x+w//4:x+3*w//4]
        value=float(np.median(roi))
        if not np.isfinite(value):
            raise ValueError('nonfinite inference')
        records.append((folder.name,'fit' if folder in args.calibrate else 'check',stamp,z,geom,value,ms))
        if folder in args.evaluate and not (args.output/'raw.npy').exists():
            np.save(args.output/'raw.npy',raw)
            cv2.imwrite(str(args.output/'rgb.jpg'),im)
            cv2.imwrite(str(args.output/'relative.png'),cv2.applyColorMap(cv2.normalize(field,None,0,255,cv2.NORM_MINMAX).astype('uint8'),cv2.COLORMAP_VIRIDIS))
with (args.output/'depth.csv').open('w') as f:
    out=csv.writer(f);out.writerow('run,split,t,true_z_m,geom_z_m,raw,ms'.split(','));out.writerows(records)
fit=np.array([r[3:] for r in records if r[1]=='fit'])
check=np.array([r[3:] for r in records if r[1]=='check'])
b,a=np.polyfit(fit[:,2],fit[:,0],1)
pred=a+b*check[:,2]
# Offline comparison; this fit is not authorised as a metric driving input.
summary=dict(calibration_samples=len(fit),holdout_samples=len(check),holdout_runs=[f.name for f in args.evaluate],
             range_fit_m=[fit[:,0].min(),fit[:,0].max()],range_check_m=[check[:,0].min(),check[:,0].max()],
             affine_a=a,affine_b=b,spearman_raw=float(spearmanr(check[:,2],check[:,0]).statistic),
             geometry_mae_m=float(np.mean(abs(check[:,1]-check[:,0]))),
             affine_network_mae_m=float(np.mean(abs(pred-check[:,0]))),
             min_estimates_mae_m=float(np.mean(abs(np.minimum(check[:,1],pred)-check[:,0]))),
             inference_ms_p50=float(np.median(check[:,3])),inference_ms_p95=float(np.percentile(check[:,3],95)))
with (args.output/'detection.csv').open('w') as f:
    out=csv.writer(f);out.writerow(['t','visible_truth','seen_rgb','iou']);out.writerows(detections)
hits=sum(bool(e and p and i>=.5) for t,e,p,i in detections)
summary.update(geometry_floor_mae_m=float(np.mean(geometry_floor)), depth_shape=list(raw.shape),
               detection_frames=len(detections), detection_tp=hits,
               detection_fp=sum(p for t,e,p,i in detections)-hits,
               detection_fn=sum(e for t,e,p,i in detections)-hits,
               median_iou_on_hits=float(np.median([i for t,e,p,i in detections if e and p and i>=.5])))
(args.output/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
