"""Future Nano dry run. Acquires a camera frame and raw depth without loading motor drivers."""
import argparse
import json
from pathlib import Path
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument('output', type=Path)
args = parser.parse_args()
from jetson_inference import depthNet
from jetson_utils import cudaDeviceSynchronize, cudaToNumpy, videoSource

args.output.mkdir(parents=True, exist_ok=False)
source = videoSource('csi://0')
try:
    net = depthNet('fcn-mobilenet')
    frame = source.Capture(timeout=4000)
    if frame is None:
        raise RuntimeError('CSI camera did not return a frame')
    if net.Process(frame) is False:
        raise RuntimeError('Depth inference failed')
    cudaDeviceSynchronize()
    raw = np.array(cudaToNumpy(net.GetDepthField()), copy=True)
    if not raw.size or not np.isfinite(raw).all():
        raise ValueError('Depth field is empty or nonfinite')
    np.save(str(args.output/'depth-relative.npy'), raw)
    (args.output/'result.json').write_text(json.dumps({'shape':list(raw.shape),'units':'relative','motors':'disabled'}))
finally:
    source.Close()
