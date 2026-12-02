"""Draw field-reviewed polygons on the evidence grid in original PCD XY."""
import argparse
import json
from pathlib import Path
import tempfile

import numpy as np

from finalize_site import checked_ring


ROLES = ('include', 'no_go', 'unknown')
EDGES = {'include': '#186138', 'no_go': '#c12544', 'unknown': '#6a46ad'}


def edit(folder, output):
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Polygon
    from matplotlib.widgets import Button, RadioButtons

    meta = json.loads((folder/'evidence.json').read_text())
    with np.load(folder/'evidence.npz', allow_pickle=False) as data:
        states = np.select([data['floor_candidate'], data['obstacle_candidate'], data['ambiguous']],
                           [1, 2, 3], default=0)
    ox, oy = meta['origin']
    height, width = states.shape
    extent = [ox, ox + width*meta['resolution'], oy, oy + height*meta['resolution']]
    collection = {'type': 'FeatureCollection', 'pcd_sha256': meta['pcd_sha256'], 'features': []}
    if output.exists():
        existing = json.loads(output.read_text())
        if (existing.get('type') != 'FeatureCollection' or not isinstance(existing.get('features'), list)
                or existing.get('pcd_sha256', meta['pcd_sha256']) != meta['pcd_sha256']):
            raise ValueError('Existing review file belongs to a different map or has an invalid format')
        for item in existing['features']:
            if item['properties']['role'] not in ROLES:
                raise ValueError('Unsupported polygon role in existing review')
            checked_ring(item['geometry'])
        collection['features'] = existing['features']
    features = collection['features']
    fig, ax = plt.subplots(figsize=(9, 8))
    fig.subplots_adjust(right=.73, bottom=.13)
    ax.imshow(states, origin='lower', extent=extent, interpolation='nearest', vmin=0, vmax=3,
              cmap=ListedColormap(['#f3f4f6', '#62ae93', '#303f55', '#aab7c6']))
    ax.set(xlabel='PCD X (m)', ylabel='PCD Y (m)', title='Field review | PCD XY')
    role = RadioButtons(fig.add_axes([.76,.65,.22,.18]), ROLES)
    notice = fig.text(.08,.035,'Click vertices, close polygon, then save. Use toolbar to zoom or pan.', size=9)
    current, outlines, buttons = [], [], []
    line, = ax.plot([], [], '.-', color='#1d346e', lw=1.8)

    def update(message):
        for artist in outlines:
            artist.remove()
        outlines.clear()
        for feature in features:
            poly = Polygon(feature['geometry']['coordinates'][0], fill=False, linewidth=1.7,
                           edgecolor=EDGES[feature['properties']['role']])
            ax.add_patch(poly)
            outlines.append(poly)
        line.set_data([p[0] for p in current], [p[1] for p in current])
        notice.set_text(message)
        fig.canvas.draw_idle()

    def click(event):
        toolbar = getattr(fig.canvas.manager, 'toolbar', None)
        if event.inaxes is ax and event.button == 1 and not getattr(toolbar, 'mode', ''):
            current.append([round(event.xdata, 4), round(event.ydata, 4)])
            update(f'{len(current)} vertices in draft')

    def finish(event):
        if len(current) < 3:
            return update('Add at least three distinct vertices.')
        geom = {'type': 'Polygon', 'coordinates': [current + [current[0]]]}
        try:
            checked_ring(geom)
        except ValueError as exc:
            return update(str(exc))
        features.append({'type': 'Feature', 'properties': {'role': role.value_selected}, 'geometry': geom})
        current.clear()
        update(f'{len(features)} polygons. Save to write the review file.')

    def undo(event):
        if current:
            current.pop()
        elif features:
            features.pop()
        update(f'{len(features)} polygons, {len(current)} draft vertices')

    def save(event):
        if current:
            return update('Close the draft polygon or undo its vertices before saving.')
        output.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile('w', dir=output.parent, delete=False) as tmp:
            json.dump(collection, tmp, indent=2)
            tmp.write('\n')
        Path(tmp.name).replace(output)
        update(f'Saved {len(features)} polygons to {output.name}')

    for i, (label, action) in enumerate([('Close polygon', finish), ('Undo', undo), ('Save', save)]):
        button = Button(fig.add_axes([.76,.55-i*.075,.21,.055]), label)
        button.on_clicked(action)
        buttons.append(button)
    fig.canvas.mpl_connect('button_press_event', click)
    update('Click vertices, close polygon, then save. Use toolbar to zoom or pan.')
    plt.show()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('review_geojson', type=Path)
    args = parser.parse_args()
    edit(args.evidence, args.review_geojson)
