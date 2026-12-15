"""Run one isolated Gazebo experiment. Ground truth is recorded only here."""
import argparse
import json
import platform
import hashlib
import csv
import os
import signal
import subprocess
import time
from pathlib import Path

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

p = argparse.ArgumentParser()
p.add_argument('folder', type=Path)
p.add_argument('scenario')
p.add_argument('--route', default='line')
p.add_argument('--pose', default='markers')
p.add_argument('--bag',action='store_true')
p.add_argument('--seconds', type=float, default=25)
p.add_argument('--model', default='none')
p.add_argument('--controller', choices=['pursuit','heading','timed'], default='pursuit')
p.add_argument('--avoid', choices=['off','on'], default='off')
p.add_argument('--halt-box-at',type=float)
p.add_argument('--camera-off', type=float)
args = p.parse_args()
if args.model!='none':
    args.model = str(Path(args.model).resolve(strict=True))
folder = args.folder.resolve()
folder.mkdir(parents=True, exist_ok=False)
source = Path(__file__).resolve().parents[1]/'jetbot_lab'
manifest = {**vars(args), 'folder': str(folder.name), 'system': platform.platform(), 'simulator': 'Gazebo Harmonic',
            'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime()),
            'model': Path(args.model).name, 'sources_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(source.iterdir()) if p.is_file()}}
(folder/'manifest.json').write_text(json.dumps(manifest,indent=2))
node = Node()
box_drive = node.advertise('/model/box/cmd_vel',Twist) if args.halt_box_at else None
poses = (folder/'truth.csv').open('w', buffering=1)
contacts = (folder/'contacts.csv').open('w', buffering=1)
table, hits = csv.writer(poses), csv.writer(contacts)
table.writerow(['t','model','x','y','z','qz','qw'])
hits.writerow(['t','name1','name2'])
clock = [0., 0]
def pose(data):
    stamp = data.header.stamp.sec+data.header.stamp.nsec*1e-9
    for model in data.pose:
        if model.name in ('jetbot','box'):
            v,q=model.position, model.orientation
            table.writerow([stamp, model.name, v.x, v.y, v.z, q.z, q.w])
    clock[0] = stamp

def contact(data):
    clock[1] += 1
    for c in data.contact:
        hits.writerow([data.header.stamp.sec+data.header.stamp.nsec*1e-9,c.collision1.name,c.collision2.name])

node.subscribe(Pose_V, '/world/arena/dynamic_pose/info', pose)
node.subscribe(Contacts, '/world/arena/model/box/link/body/sensor/touch/contact', contact)
cmd = ['ros2','launch','jetbot_lab','demo.launch.py',f'scenario:={args.scenario}',f'route:={args.route}',
       f'pose:={args.pose}',f'results:={folder}',f'avoid:={args.avoid}',f'model:={args.model}',f'controller:={args.controller}']
with (folder/'launch.log').open('w') as log:
    server = subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    bag = None
    try:
        limit=time.monotonic()+35
        while time.monotonic()<limit:
            if server.poll() is not None:
                raise RuntimeError('launch quit during startup')
            listing=subprocess.run(['gz','service','-l'],capture_output=True,text=True).stdout
            if '/world/arena/control' in listing and (folder/'control.csv').exists():
                break
            time.sleep(.3)
        else:
            raise TimeoutError('world or controller startup')
        if args.bag:
            bag = subprocess.Popen(['ros2','bag','record','-s','mcap','--storage-preset-profile','zstd_fast',
                                    '-o',str(folder/'bag'),'/clock','/jetbot/rgb','/jetbot/camera_info',
                                    '/jetbot/odom','/jetbot/cmd_vel'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        time.sleep(1.6)
        reply=subprocess.run(['gz','service','-s','/world/arena/control','--reqtype','gz.msgs.WorldControl',
                              '--reptype','gz.msgs.Boolean','--timeout','4000','--req','pause: false'], capture_output=True,text=True,check=True)
        if 'true' not in reply.stdout:
            raise RuntimeError(reply.stdout)
        deadline=time.monotonic()+max(55,args.seconds*4)
        while clock[0]<args.seconds and time.monotonic()<deadline and server.poll() is None:
            if args.halt_box_at and clock[0]>=args.halt_box_at:
                box_drive.publish(Twist())
                args.halt_box_at = None
            if args.camera_off and clock[0] >= args.camera_off:
                import re
                text = (folder/'launch.log').read_text()
                pid = int(re.search(r'\[parameter_bridge-2\]: process started with pid \[(\d+)\]', text).group(1))
                os.kill(pid, signal.SIGTERM)
                print('camera bridge stopped', clock[0], flush=True)
                args.camera_off = None
            time.sleep(.15)
        if clock[0]<args.seconds:
            raise RuntimeError(f'stopped at simulation time {clock[0]}')
    finally:
        if bag and bag.poll() is None:
            bag.send_signal(signal.SIGINT)
            bag.wait(timeout=22)
        if server.poll() is None:
            server.send_signal(signal.SIGINT)
        try:
            server.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid,signal.SIGKILL)
            server.wait()
        node.unsubscribe('/world/arena/model/box/link/body/sensor/touch/contact')
        node.unsubscribe('/world/arena/dynamic_pose/info')
        contacts.close()
        poses.close()
        (folder/'recording.json').write_text(json.dumps({'end_s':clock[0],'contact_messages':clock[1]}))
        print('simulation time',clock[0],'contact messages',clock[1],flush=True)
