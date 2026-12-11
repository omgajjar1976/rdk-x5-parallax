#!/usr/bin/env python3
"""Parallax's own lane-line network, small and made only of what the X5's BPU handles well (3x3 convolutions, batch norm, ReLU, nearest
upsampling), taught by a larger float network that does not survive quantisation (TwinLiteNet, see README.md).

    train_lane.py train  <teacher_640x352.ts> <out.pt> <frame folder> ...  [--val <frame folder>]     (a python with torch + GPU)
    train_lane.py trace  <weights.pt> <out.ts>                                                       the laptop stand-in's file
    train_lane.py onnx   <weights.pt> <out.onnx>                                                     for the X5 compiler

Input: the camera picture shrunk to 320x176 (RGB 0..1, as the board's NV12 input reads). Output "lines": 1 x 2 x 88 x 160 scores."""

import glob
import os
import sys

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from torch import nn

IN_H, IN_W = 176, 320


def block(i, o, stride=1):
    return nn.Sequential(nn.Conv2d(i, o, 3, stride, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU())


class LaneLines(nn.Module):
    def __init__(self):
        super().__init__()
        self.e1 = nn.Sequential(block(3, 16, 2), block(16, 16))  # 88 x 160
        self.e2 = nn.Sequential(block(16, 32, 2), block(32, 32))  # 44 x 80
        self.e3 = nn.Sequential(block(32, 64, 2), block(64, 64))  # 22 x 40
        self.e4 = nn.Sequential(block(64, 96, 2), block(96, 96), block(96, 96))  # 11 x 20: sees most of the picture
        self.d3, self.d2, self.d1 = block(96, 64), block(64, 32), block(32, 16)
        self.head = nn.Sequential(block(16, 16), nn.Conv2d(16, 2, 1))

    def forward(self, x):
        a = self.e1(x)
        b = self.e2(a)
        c = self.e3(b)
        d = self.e4(c)
        c = c + F.interpolate(self.d3(d), scale_factor=2.0, mode='nearest')
        b = b + F.interpolate(self.d2(c), scale_factor=2.0, mode='nearest')
        a = a + F.interpolate(self.d1(b), scale_factor=2.0, mode='nearest')
        return self.head(a)


def picture(bgr):
    """What the car's network sees: the frame as NV12 shrunk to 320x176, read back as RGB."""
    h, w = bgr.shape[:2]
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    y = cv2.resize(i420[: w * h].reshape(h, w), (IN_W, IN_H), interpolation=cv2.INTER_AREA)
    u, v = (
        cv2.resize(i420[a:b].reshape(h // 2, w // 2), (IN_W // 2, IN_H // 2), interpolation=cv2.INTER_AREA)
        for a, b in ((w * h, w * h * 5 // 4), (w * h * 5 // 4, w * h * 3 // 2))
    )
    return cv2.cvtColor(np.vstack([y, np.stack([u, v], -1).reshape(IN_H // 2, IN_W)]), cv2.COLOR_YUV2RGB_NV12)


def load(folders, teacher):
    """-> (pictures N x 176 x 320 x 3, labels N x 88 x 160 of 0/1 from the teacher at full size)."""
    pictures, labels = [], []
    paths = [p for f in folders for p in sorted(glob.glob(os.path.join(f, '*.png')))]
    for path in paths:
        bgr = cv2.imread(path)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        with torch.no_grad():
            lines = teacher(torch.from_numpy(rgb).cuda().permute(2, 0, 1)[None].float() / 255)[1]
            mask = (lines[:, 1] > lines[:, 0]).float()[None]
            small = F.avg_pool2d(mask, 4)[0, 0] >= 0.25  # a quarter of the 4 x 4 block lit: thin lines stay
        pictures.append(picture(bgr))
        labels.append(small.cpu().numpy().astype(np.uint8))
    return np.stack(pictures), np.stack(labels)


def augment(x, y):
    """Mirror, shift, zoom, light, colour and noise, on the GPU; x N x 3 x H x W (0..1), y N x h x w."""
    n, device = len(x), x.device
    flip = torch.where(torch.rand(n, device=device) < 0.5, -1.0, 1.0)
    zoom = torch.empty(n, device=device).uniform_(0.8, 1.2)
    theta = torch.zeros(n, 2, 3, device=device)
    theta[:, 0, 0], theta[:, 1, 1] = flip / zoom, 1.0 / zoom
    theta[:, 0, 2], theta[:, 1, 2] = (
        torch.empty(n, device=device).uniform_(-0.2, 0.2),
        torch.empty(n, device=device).uniform_(-0.1, 0.1),
    )
    x = F.grid_sample(
        x, F.affine_grid(theta, x.shape, align_corners=False), padding_mode='reflection', align_corners=False
    )
    labels = y[:, None].float()
    labels = F.grid_sample(
        labels, F.affine_grid(theta, labels.shape, align_corners=False), padding_mode='reflection', align_corners=False
    )
    gain = torch.empty(n, 1, 1, 1, device=device).uniform_(0.5, 1.5) * torch.empty(n, 3, 1, 1, device=device).uniform_(
        0.85, 1.15
    )
    lift = torch.empty(n, 1, 1, 1, device=device).uniform_(-0.1, 0.15)
    x = (x * gain + lift + torch.randn_like(x) * 0.02).clamp(0, 1)
    return x, (labels[:, 0] > 0.4).long()


def iou(model, x, y):
    model.eval()
    both = either = 0
    with torch.no_grad():
        for i in range(0, len(x), 64):
            out = model(x[i : i + 64].cuda().permute(0, 3, 1, 2).float() / 255)
            found, real = out[:, 1] > out[:, 0], y[i : i + 64].cuda() > 0
            both += int((found & real).sum())
            either += int((found | real).sum())
    return both / max(either, 1)


def train(teacher_path, out, folders, val_folders, epochs=60, batch=32):
    torch.manual_seed(1)
    teacher = torch.jit.load(teacher_path, map_location='cuda').eval()
    x, y = (torch.from_numpy(a) for a in load(folders, teacher))
    vx, vy = (torch.from_numpy(a) for a in load(val_folders, teacher)) if val_folders else (x[::10], y[::10])
    del teacher
    print(f'{len(x)} training frames, {len(vx)} held out; line pixels {float(y.float().mean()):.3f}')
    model = LaneLines().cuda()
    print('parameters', sum(p.numel() for p in model.parameters()))
    optimiser = torch.optim.AdamW(model.parameters(), lr=4e-3, weight_decay=1e-2)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimiser, 4e-3, total_steps=epochs * (len(x) // batch))
    weight = torch.tensor([1.0, 5.0]).cuda()
    for epoch in range(epochs):
        model.train()
        order = torch.randperm(len(x))
        total = 0.0
        for i in range(len(x) // batch):
            pick = order[i * batch : (i + 1) * batch]
            images, target = augment(x[pick].cuda().permute(0, 3, 1, 2).float() / 255, y[pick].cuda())
            out_ = model(images)
            p = out_.softmax(1)[:, 1]
            dice = 1 - (2 * (p * target).sum() + 1) / (p.sum() + target.sum() + 1)
            loss = F.cross_entropy(out_, target, weight) + dice
            optimiser.zero_grad()
            loss.backward()
            optimiser.step()
            schedule.step()
            total += float(loss)
        if epoch % 5 == 4 or epoch == epochs - 1:
            print(
                f'epoch {epoch + 1}: loss {total / max(len(x) // batch, 1):.3f}, held-out line IoU with the teacher {iou(model, vx, vy):.3f}',
                flush=True,
            )
            torch.save(model.state_dict(), out)


def weights(path):
    model = LaneLines()
    model.load_state_dict(torch.load(path, map_location='cpu', weights_only=True))
    return model.eval()


def main(argv):
    command, rest = argv[0], argv[1:]
    if command == 'train':
        val = []
        if '--val' in rest:
            i = rest.index('--val')
            val, rest = rest[i + 1 :], rest[:i]
        train(rest[0], rest[1], rest[2:], val)
    elif command == 'trace':
        with torch.no_grad():
            torch.jit.trace(weights(rest[0]), torch.rand(1, 3, IN_H, IN_W)).save(rest[1])
    elif command == 'onnx':
        import onnx

        torch.onnx.export(
            weights(rest[0]),
            torch.zeros(1, 3, IN_H, IN_W),
            rest[1],
            opset_version=11,
            input_names=['image'],
            output_names=['lines'],
            dynamo=False,
        )
        graph = onnx.load(rest[1])
        if graph.ir_version > 9:  # the X5 compiler reads up to IR 9
            graph.ir_version = 9
            onnx.save(graph, rest[1])
        onnx.checker.check_model(graph)
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main(sys.argv[1:])
