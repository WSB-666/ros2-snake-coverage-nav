"""Coverage must count observed floor area without crossing walls or gaps."""
import unittest
import numpy as np
from coverage_metrics import CoverageAudit


def snapshot(grid):
    return {'width':grid.shape[1], 'height':grid.shape[0], 'resolution':.1,
            'origin':[0.,0.], 'data':grid.ravel().tolist()}


class CoverageMetricsTest(unittest.TestCase):
    def test_unknown_and_disconnected_floor_are_excluded(self):
        grid = np.full((20,30), -1)
        grid[1:19,1:13] = 0
        grid[1:19,17:29] = 0
        a = CoverageAudit(snapshot(grid), [.65,.65], clearance=.1)
        self.assertEqual(int(a.free.sum()),18*12)
        summary,_ = a.evaluate([], .5)
        self.assertEqual(summary['covered_serviceable_area_m2'],0)
        self.assertEqual(summary['serviceable_coverage_percent'],0)
        self.assertAlmostEqual(summary['known_connected_free_area_m2'],2.16)

    def test_sweep_area_is_not_planned_route_or_repeated_distance(self):
        a = CoverageAudit(snapshot(np.zeros((20,20))), [1.,1.], clearance=.1)
        trace = [{'t':i*.1,'x':.8+i*.01,'y':1.} for i in range(20)]
        first,masks = a.evaluate(trace,.3)
        repeated = trace+[dict(p,t=p['t']+2) for p in trace]
        second,_ = a.evaluate(repeated,.3)
        self.assertEqual(first['covered_serviceable_area_m2'],second['covered_serviceable_area_m2'])
        self.assertTrue(np.all(masks['covered'] <= masks['target']))
        self.assertTrue(np.all(masks['target'] <= masks['free']))
        self.assertLess(first['serviceable_coverage_percent'],20)

    def test_no_paint_through_wall(self):
        grid=np.zeros((30,30));grid[1:29,15]=100
        a=CoverageAudit(snapshot(grid),[1.35,1.55],clearance=.05)
        out=np.zeros(grid.shape,dtype=bool)
        a.paint(out,[1.35,1.55],.45)
        self.assertTrue(out[15,14])
        self.assertFalse(out[15,16])

    def test_no_interpolation_across_time_gap_or_localization_jump(self):
        a=CoverageAudit(snapshot(np.zeros((30,30))),[1.,1.],clearance=.05)
        for dt in [.1,2.]:
            with self.subTest(dt=dt):
                out,gaps=a.swept([{'t':0.,'x':.5,'y':1.5},
                                 {'t':dt,'x':2.5,'y':1.5}],.3)
                self.assertEqual(gaps,1)
                self.assertFalse(out[15,15])

    def test_complete_observed_safe_centers_cover_entire_target(self):
        a=CoverageAudit(snapshot(np.zeros((12,12))),[.6,.6],clearance=.05)
        trace=[{'t':i+1.,'x':(x+.5)*.1,'y':(y+.5)*.1}
               for i,(y,x) in enumerate(np.argwhere(a.centers))]
        result,_=a.evaluate(trace,.3)
        self.assertAlmostEqual(result['serviceable_coverage_percent'],100.)
        with self.assertRaises(ValueError): a.evaluate(trace,float('nan'))


if __name__=='__main__': unittest.main()
