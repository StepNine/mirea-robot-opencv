"""FCN-Mobilenet RGB preprocessing shared by the CPU demo and offline analysis."""
import hashlib
from pathlib import Path
import time

import cv2
import numpy as np

MODEL_SHA256 = 'edb6c39bc50982d6c68dc104753cc58685b43a1f5340054dd65c8fc86b0a3ac4'


class RelativeDepth:
    def __init__(self, path):
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != MODEL_SHA256:
            raise ValueError('Unexpected FCN-Mobilenet weights')
        self.net = cv2.dnn.readNetFromONNX(str(path))

    def infer(self, bgr):
        start = time.monotonic()
        blob = cv2.dnn.blobFromImage(bgr, 1/255, (224,224), swapRB=True, crop=False)
        self.net.setInput(blob)
        raw = self.net.forward().squeeze()
        if raw.ndim != 2 or not np.isfinite(raw).all():
            raise ValueError('Invalid relative depth output')
        return cv2.resize(raw, (bgr.shape[1],bgr.shape[0])), (time.monotonic()-start)*1000
