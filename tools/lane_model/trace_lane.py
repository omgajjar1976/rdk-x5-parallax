"""Traced copy of TwinLiteNet for the laptop stand-in (no upstream Python needed to run it). Usage: python trace_lane.py <model dir> <out.ts> [height width] (the car uses 176 320)"""

import importlib.util, sys
import torch

spec = importlib.util.spec_from_file_location('TwinLite', sys.argv[1] + '/TwinLite.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
model = mod.TwinLiteNet()
state = torch.load(sys.argv[1] + '/best.pth', map_location='cpu', weights_only=True)
model.load_state_dict({k.removeprefix('module.'): v for k, v in state.items()})
model.eval().cuda()
h, w = (int(v) for v in sys.argv[3:5]) if len(sys.argv) > 3 else (352, 640)
x = torch.rand(1, 3, h, w).cuda()
with torch.no_grad():
    traced = torch.jit.trace(model, x)
    for a, b in zip(model(x), traced(x)):
        d = (a - b).abs()
        print(
            'max diff',
            float(d.max()),
            'range',
            float(a.abs().max()),
            'pixels whose class differs',
            int((a.argmax(1) != b.argmax(1)).sum()),
        )
        assert (a.argmax(1) != b.argmax(1)).float().mean() < 1e-4
traced.save(sys.argv[2])
print('saved', sys.argv[2])
