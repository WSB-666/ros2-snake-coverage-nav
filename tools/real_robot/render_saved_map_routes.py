#!/usr/bin/env python3
"""Run the repository C++ snake core on saved maps; no ROS or motion output."""
import argparse
import json
from pathlib import Path
import subprocess
import cv2
import numpy as np
from PIL import Image
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--maps', type=Path, required=True)
    p.add_argument('--probe', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    fig, axes = plt.subplots(1, 3, figsize=(13, 5))
    records = []
    for ax, (name, key) in zip(axes, [('Cartographer', 'cartographer'),
            ('SLAM Toolbox', 'slam_toolbox_guarded'), ('Gmapping', 'gmapping')]):
        file = args.maps / f'enclosed_{key}_20261204.yaml'
        meta = yaml.safe_load(file.read_text())
        image = np.asarray(Image.open(file.parent / meta['image']).convert('L'))
        prob = (255.0-image)/255.0
        if meta.get('negate', 0):
            prob = 1-prob
        wall = np.uint8(prob > meta['occupied_thresh'])*255
        contours = cv2.findContours(wall, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]
        contour = max(contours, key=cv2.contourArea)
        assert cv2.contourArea(contour) >= 50, 'No dominant enclosure'
        mask = np.zeros(image.shape, np.uint8)
        cv2.fillConvexPoly(mask, np.rint(cv2.boxPoints(cv2.minAreaRect(contour))).astype(np.int32), 1)
        ys, xs = np.where(mask)
        y0, y1, x0, x1 = ys.min(), ys.max()+1, xs.min(), xs.max()+1
        free = np.flipud(((prob < meta['free_thresh']) & (mask != 0))[y0:y1, x0:x1]).copy()
        h, w = free.shape
        res = meta['resolution']
        dist = cv2.distanceTransform(np.uint8(free), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)*res
        start = int(np.argmax(dist))
        costs = np.where(free, 0, 254)
        text = f'{w} {h} {res} 0.18 {start} 0.25 0 0\n' + ' '.join(map(str, costs.ravel()))
        result = subprocess.run([str(args.probe), '0', 'global'], input=text,
            capture_output=True, text=True, timeout=30, check=True)
        route = np.asarray([int(v) for v in result.stdout.split()], dtype=int)
        assert len(route) > 1, 'Empty snake route'
        assert np.all(free.ravel()[route]), 'Route leaves observed work region'
        xy = np.column_stack((route % w, route // w))
        step = np.abs(np.diff(xy, axis=0))
        assert np.all(step <= 1), 'Route has a discontinuity'
        clearance = float(dist.ravel()[route].min())
        assert clearance >= .18, 'Route violates minimum obstacle clearance'
        length = float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()*res)
        records.append({'method':name,'route_points':len(route),'length_m':round(length,2),
            'min_obstacle_center_distance_m':round(clearance,3),
            'start':'demonstration: maximum-clearance cell, not current robot pose',
            'scope':'static saved-map planning only; not a navigation or collision guarantee'})
        ax.imshow(np.where(free,254,205),origin='lower',cmap='gray',vmin=0,vmax=255,
            extent=[0,w*res,0,h*res],interpolation='nearest')
        # Show original walls without inventing geometry at the work-region boundary.
        cropped = np.flipud(image[y0:y1,x0:x1])
        ax.imshow(np.ma.masked_where(cropped>80,cropped),origin='lower',cmap='gray',vmin=0,vmax=255,
            extent=[0,w*res,0,h*res],interpolation='nearest')
        ax.plot((xy[:,0]+.5)*res,(xy[:,1]+.5)*res,color='#d47d13',lw=1)
        ax.scatter((xy[0,0]+.5)*res,(xy[0,1]+.5)*res,s=25,color='#247948')
        ax.set_aspect('equal');ax.set_title(f'{name}\n{length:.2f} m / {len(route)} points');ax.set_xlabel('m');ax.set_ylabel('m')
    fig.suptitle('三份保存地图的蛇形规划测试（示例起点；非实车行驶轨迹）',fontproperties=font)
    fig.tight_layout()
    fig.savefig(args.output/'saved_maps_snake_routes.png',dpi=150)
    plt.close(fig)
    (args.output/'route_checks.json').write_text(json.dumps(records,ensure_ascii=False,indent=2))
    print(json.dumps(records,ensure_ascii=False))


if __name__ == '__main__':
    main()
