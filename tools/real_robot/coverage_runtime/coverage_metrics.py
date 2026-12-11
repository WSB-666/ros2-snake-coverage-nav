"""Static-map coverage estimates from observed map-frame motion, never goals.

Widths are explicit model assumptions, not measurements of a cleaning tool.
Unknown cells and other free-space components are excluded. A static-map
clearance model estimates safe reachable centers separately from floor area.
"""
import math
import numpy as np
from scipy.ndimage import binary_propagation, distance_transform_edt, label


def component(mask, seed):
    y, x = seed
    if not (0 <= y < mask.shape[0] and 0 <= x < mask.shape[1]) or not mask[y, x]:
        raise ValueError('Seed is outside known free space')
    labels, _ = label(mask)  # Four neighbors cannot squeeze through touching corners.
    return labels == labels[y, x]


class CoverageAudit:
    def __init__(self, snapshot, start_xy, clearance=.23):
        self.snapshot = snapshot
        self.res = float(snapshot['resolution'])
        self.origin = np.array(snapshot['origin'], dtype=float)
        if not math.isfinite(self.res) or self.res <= 0 or abs(snapshot.get('origin_yaw', 0.)) > 1e-6:
            raise ValueError('Require positive resolution and an axis-aligned map')
        self.grid = np.array(snapshot['data']).reshape(snapshot['height'], snapshot['width'])
        self.free = component((self.grid >= 0) & (self.grid < 25), self.cell(start_xy))
        # Match the planner's static lethal/unknown padding, including grid extent.
        self.clearance = clearance
        self.center_padding = clearance + math.sqrt(2) * self.res
        distance = distance_transform_edt(np.pad(self.free, 1))[1:-1, 1:-1] * self.res
        safe = self.free & (distance > self.center_padding + 1e-9)
        cells = np.argwhere(safe)
        if not len(cells):
            raise ValueError('No safe robot-center cells in the start component')
        target = np.array(self.cell(start_xy))
        seed = tuple(cells[np.argmin(np.sum((cells - target)**2, axis=1))])
        if np.linalg.norm(np.array(seed) - target) * self.res > .25:
            raise ValueError('Start is too far from the static safe-center region')
        self.centers = component(safe, seed)

    def cell(self, xy):
        ix, iy = np.floor((np.array(xy) - self.origin) / self.res).astype(int)
        return int(iy), int(ix)

    def paint(self, output, xy, radius):
        """Rasterize a disk, constrained to locally connected free floor.

        Local propagation prevents painting through a thin wall into a nearby
        room. It cannot turn a physical collision footprint into a cleaning tool.
        """
        cy, cx = self.cell(xy)
        if not (0 <= cy < self.free.shape[0] and 0 <= cx < self.free.shape[1]) or not self.free[cy, cx]:
            return
        reach = math.ceil(radius / self.res) + 1
        y0, y1 = max(0, cy-reach), min(self.free.shape[0], cy+reach+1)
        x0, x1 = max(0, cx-reach), min(self.free.shape[1], cx+reach+1)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        mask = self.free[y0:y1, x0:x1] & (
            ((xx+.5)*self.res+self.origin[0]-xy[0])**2 +
            ((yy+.5)*self.res+self.origin[1]-xy[1])**2 <= radius**2 + 1e-12)
        seed = np.zeros(mask.shape, dtype=bool)
        seed[cy-y0, cx-x0] = mask[cy-y0, cx-x0]
        output[y0:y1, x0:x1] |= binary_propagation(seed, mask=mask)

    def swept(self, trace, width):
        if not math.isfinite(width) or width <= 0:
            raise ValueError('Coverage width must be finite and positive')
        output = np.zeros(self.free.shape, dtype=bool)
        previous, gaps = None, 0
        for point in trace:
            xy = np.array([point['x'], point['y']], dtype=float)
            if not np.all(np.isfinite(xy)) or not math.isfinite(point['t']):
                raise ValueError('Trace must have finite coordinates and times')
            self.paint(output, xy, width/2)
            if previous is not None:
                dt = point['t'] - previous['t']
                before = np.array([previous['x'], previous['y']])
                distance = np.linalg.norm(xy-before)
                # Do not bridge stale tracking or localization discontinuities.
                if 0 < dt <= .5 and distance <= .10 + .3*dt:
                    for fraction in np.linspace(0, 1, max(2, math.ceil(distance/(self.res/2))+1)):
                        self.paint(output, before+(xy-before)*fraction, width/2)
                else:
                    gaps += 1
            previous = point
        return output, gaps

    def evaluate(self, trace, width):
        target = np.zeros(self.free.shape, dtype=bool)
        for y, x in np.argwhere(self.centers):
            self.paint(target, [self.origin[0]+(x+.5)*self.res,
                                self.origin[1]+(y+.5)*self.res], width/2)
        swept, gaps = self.swept(trace, width)
        covered = swept & target
        area = self.res**2
        summary = {
            'width_m': width, 'known_connected_free_area_m2': int(self.free.sum())*area,
            'safe_center_area_m2': int(self.centers.sum())*area,
            'serviceable_floor_area_m2': int(target.sum())*area,
            'covered_serviceable_area_m2': int(covered.sum())*area,
            'uncovered_serviceable_area_m2': int((target & ~swept).sum())*area,
            'excluded_clearance_area_m2': int((self.free & ~target).sum())*area,
            'serviceable_coverage_percent': 100*int(covered.sum())/max(1,int(target.sum())),
            'all_free_coverage_percent': 100*int((swept & self.free).sum())/int(self.free.sum()),
            'trace_samples': len(trace), 'unbridged_trace_gaps': gaps,
            'static_center_clearance_m': self.clearance,
            'static_center_grid_padding_m': self.center_padding,
        }
        return summary, {'free':self.free, 'centers':self.centers, 'target':target,
                         'covered':covered, 'missed':target & ~swept, 'swept':swept}
