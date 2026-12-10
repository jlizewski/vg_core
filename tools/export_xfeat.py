"""Exports XFeat (verlab/accelerated_features, Apache-2.0) to ONNX for vg_core.

One input, 1x3xHxW float RGB (any scale: the model averages the channels and
instance-normalizes), and one output, 1x130x(H/8)x(W/8):
  0-63   dense descriptors, L2-normalized per cell
  64-128 keypoint probabilities (softmax over 64 positions in the 8x8 cell + a dustbin)
  129    reliability heatmap

The landmarks' feature model (include/vg_core/landmarks.hpp, FeatureExtractor).
XFeat's own unfold is replaced by pixel_unshuffle (the same, checked below),
which exports cleanly.

    git clone https://github.com/verlab/accelerated_features
    pip install torch onnx onnxscript
    python tools/export_xfeat.py accelerated_features xfeat_640x352.onnx 640 352

640 x 352 (height x width, both multiples of 32): a portrait phone image
turned upright and fitted; the app ships it (vg_flutter assets/models/).
"""
import sys
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F

SRC = Path(sys.argv[1])  # accelerated_features checkout
OUT = Path(sys.argv[2])
H, W = int(sys.argv[3]), int(sys.argv[4])
sys.path.insert(0, str(SRC))
from modules.model import XFeatModel  # noqa: E402


class Export(nn.Module):
    def __init__(self, net):
        super().__init__()
        self.net = net

    def forward(self, x):
        net = self.net
        x = x.mean(dim=1, keepdim=True)
        x = net.norm(x)
        x1 = net.block1(x)
        x2 = net.block2(x1 + net.skip1(x))
        x3 = net.block3(x2)
        x4 = net.block4(x3)
        x5 = net.block5(x4)
        x4 = F.interpolate(x4, (x3.shape[-2], x3.shape[-1]), mode="bilinear")
        x5 = F.interpolate(x5, (x3.shape[-2], x3.shape[-1]), mode="bilinear")
        feats = net.block_fusion(x3 + x4 + x5)
        heatmap = net.heatmap_head(feats)
        keypoints = net.keypoint_head(F.pixel_unshuffle(x, 8))
        return torch.cat([F.normalize(feats, dim=1), F.softmax(keypoints, 1), heatmap], 1)


net = XFeatModel().eval()
net.load_state_dict(torch.load(SRC / "weights" / "xfeat.pt", map_location="cpu"))
model = Export(net).eval()

# pixel_unshuffle must equal XFeat's own unfold.
x = torch.rand(1, 3, H, W) * 255
with torch.no_grad():
    feats, kpts, heat = net(x)
    ours = model(x)
    assert torch.allclose(ours[:, 64:129], F.softmax(kpts, 1), atol=1e-5)
    assert torch.allclose(ours[:, :64], F.normalize(feats, dim=1), atol=1e-5)
    assert torch.allclose(ours[:, 129:], heat, atol=1e-5)

torch.onnx.export(model, (x,), str(OUT), input_names=["image"], output_names=["xfeat"],
                  opset_version=17, dynamo=False)
import onnx  # noqa: E402

onnx.checker.check_model(onnx.load(str(OUT)))
print("wrote", OUT, OUT.stat().st_size, "bytes")
