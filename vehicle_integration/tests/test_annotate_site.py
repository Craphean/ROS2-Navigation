import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'hybrid'))
from annotate_site import edit
from finalize_site import finalize

try:
    import matplotlib
    from matplotlib import pyplot as plt
    from matplotlib.backend_bases import MouseEvent
except ImportError:
    matplotlib = None


class ReviewWindow:
    """Exercise the same Matplotlib input events as a person clicking the editor."""

    def __init__(self):
        self.figure = plt.gcf()
        self.canvas = self.figure.canvas
        self.canvas.draw()
        self.map_axes = self.figure.axes[0]

    def click(self, pixels):
        for name in ('button_press_event', 'button_release_event'):
            event = MouseEvent(name, self.canvas, *pixels, button=1)
            self.canvas.callbacks.process(name, event)

    def vertex(self, x, y):
        self.click(self.map_axes.transData.transform((x, y)))

    def control(self, label):
        for axes in self.figure.axes[1:]:
            for text in axes.texts:
                if text.get_text() == label:
                    box = text.get_window_extent(self.canvas.get_renderer())
                    self.click(box.get_points().mean(axis=0))
                    return
        raise AssertionError(f'Control not found: {label}')

    def rectangle(self, role, xmin, ymin, xmax, ymax):
        self.control(role)
        for x, y in [(xmin,ymin), (xmax,ymin), (xmax,ymax), (xmin,ymax)]:
            self.vertex(x, y)
        self.control('Close polygon')


@unittest.skipIf(matplotlib is None, 'Matplotlib required for editor')
class FieldAnnotation(unittest.TestCase):
    def test_click_save_reopen_finalize(self):
        with matplotlib.rc_context({'backend': 'Agg'}), TemporaryDirectory() as tmp:
            folder = Path(tmp)
            floor = np.ones((20, 24), dtype=bool)
            floor[12, 10] = False
            np.savez_compressed(folder/'evidence.npz', floor_candidate=floor,
                                obstacle_candidate=np.zeros_like(floor), ambiguous=np.zeros_like(floor))
            meta = dict(frame_id='world', origin=[-12, -10], resolution=1, pcd_sha256='c'*64)
            (folder/'evidence.json').write_text(json.dumps(meta))
            output = folder/'survey.geojson'

            def first_visit():
                window = ReviewWindow()
                window.rectangle('include', -10, -8, 10, 8)
                window.vertex(-4, -4)
                window.control('Save')
                self.assertFalse(output.exists(), 'A draft must not be silently discarded')
                window.control('Undo')
                window.control('Save')
                plt.close(window.figure)

            with patch.object(plt, 'show', side_effect=first_visit):
                edit(folder, output)
            initial = json.loads(output.read_text())
            self.assertEqual(initial['pcd_sha256'], meta['pcd_sha256'])
            self.assertEqual(len(initial['features']), 1)

            def second_visit():
                window = ReviewWindow()
                self.assertEqual(len(window.map_axes.patches), 1)
                window.rectangle('unknown', 3, 1, 6, 4)
                window.rectangle('no_go', -8, -7, -5, -3)
                window.control('Save')
                plt.close(window.figure)

            with patch.object(plt, 'show', side_effect=second_visit):
                edit(folder, output)
            saved = json.loads(output.read_text())
            self.assertEqual(saved['features'][0], initial['features'][0])
            self.assertEqual([f['properties']['role'] for f in saved['features']],
                             ['include', 'unknown', 'no_go'])
            ring = saved['features'][1]['geometry']['coordinates'][0]
            np.testing.assert_allclose(ring, [[3,1],[6,1],[6,4],[3,4],[3,1]], atol=.1)

            frozen = folder/'frozen'
            finalize(folder, output, frozen, {'robot1': [-2.5, -2.5], 'robot2': [0.5, 0.5]}, 0.)
            with np.load(frozen/'reference.npz') as masks:
                self.assertTrue(masks['eligible'][7, 9])
                self.assertTrue(masks['unknown'][12, 16])       # User-drawn unknown
                self.assertTrue(masks['no_go'][5, 5])           # User-drawn no-go
                self.assertTrue(masks['unknown'][12, 10])       # No LiDAR evidence
                self.assertFalse((masks['eligible'] & (masks['no_go'] | masks['unknown'])).any())
