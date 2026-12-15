"""Fetch only the upstream ONNX file and verify its digest before publishing it."""
import hashlib
import io
import tarfile
import tempfile
import urllib.request
from pathlib import Path

url='https://nvidia.box.com/shared/static/frgbiqeieaja0o8b0eyb87fjbsqd4zup.gz'
digest='edb6c39bc50982d6c68dc104753cc58685b43a1f5340054dd65c8fc86b0a3ac4'
out=Path(__file__).resolve().parents[1]/'models'/'monodepth_fcn_mobilenet.onnx'
request=urllib.request.Request(url,headers={'Range':'bytes=0-12000000'})
with urllib.request.urlopen(request,timeout=45) as stream:
    compressed=stream.read(12_000_001)
if len(compressed)>12_000_000:
    raise ValueError('Unexpected archive size')
with tarfile.open(fileobj=io.BytesIO(compressed),mode='r:gz') as archive:
    data=archive.extractfile('MonoDepth-FCN-Mobilenet/monodepth_fcn_mobilenet.onnx').read()
if hashlib.sha256(data).hexdigest()!=digest:
    raise ValueError('Model digest differs from the verified experiment')
out.parent.mkdir(exist_ok=True)
with tempfile.NamedTemporaryFile(dir=out.parent,delete=False) as temp:
    temp.write(data)
Path(temp.name).replace(out)
print(out)
