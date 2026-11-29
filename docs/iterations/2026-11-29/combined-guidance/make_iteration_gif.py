"""One test case, every controller version: animated top-down overlay with a moving zoom.

Panels: the whole route with every version's travelled path (left), a window
that follows the reference point for detail (top right), and each version's
tracking error over time (bottom right). Inputs are saved rollout.npz files of
the same job. Colours: Okabe-Ito (colour-blind safe); identity is also in the
legend text.

  python make_iteration_gif.py --title "rough_side_to_side seed 4" --output out.gif \\
      --run "native N=<path>" --run "DHP-01 (map)=<path>" ...
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
import numpy as np  # noqa: E402

PALETTE = ('#000000', '#E69F00', '#56B4E9', '#009E73', '#CC79A7', '#0072B2', '#D55E00')
INK, MUTED, GRID = '#1f1f1f', '#6b6b6b', '#e3e3e3'


def load(path):
    r = np.load(path)
    t = r['time_s'].astype(float)
    xy, ref = r['qpos'][:, :2].astype(float), r['reference_xy'].astype(float)
    return dict(t=t, xy=xy, ref=ref, err=1000*np.linalg.norm(xy-ref, axis=1))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--run', action='append', required=True, help='"label=path/to/rollout.npz" (also "label|RMS=path")')
    parser.add_argument('--title', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--speed', type=float, default=4.)
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--zoom-m', type=float, default=.08)
    args = parser.parse_args()
    runs = []
    for item, colour in zip(args.run, PALETTE):
        label, path = item.rsplit('=', 1)
        runs.append(dict(load(path), label=label, colour=colour, dashed=label.strip() == 'NRYD'))
    ref_run = runs[0]
    end = min(r['t'][-1] for r in runs)
    times = np.arange(0., end, args.speed/args.fps)
    fig = plt.figure(figsize=(9.6, 6.2), dpi=68)
    grid = fig.add_gridspec(2, 2, width_ratios=(1.25, 1), height_ratios=(1.1, 1), hspace=.38, wspace=.18,
                            bottom=.17, top=.9)
    whole, zoom, errors = fig.add_subplot(grid[:, 0]), fig.add_subplot(grid[0, 1]), fig.add_subplot(grid[1, 1])
    all_xy = np.vstack([r['xy'] for r in runs]+[ref_run['ref']])
    lo, hi = all_xy.min(axis=0), all_xy.max(axis=0)
    pad = .08*max(hi-lo)
    for ax in (whole, zoom):
        ax.set_aspect('equal')
        ax.tick_params(colors=MUTED, labelsize=7)
        ax.grid(color=GRID, lw=.6)
        for side in ax.spines.values():
            side.set_color(GRID)
        ax.plot(ref_run['ref'][:, 0], ref_run['ref'][:, 1], color=MUTED, lw=1, ls='--')
    whole.set_xlim(lo[0]-pad, hi[0]+pad)
    whole.set_ylim(lo[1]-pad, hi[1]+pad)
    whole.set_title('whole route (dashed: reference)', color=INK, fontsize=10)
    zoom.set_title(f'detail: ±{1000*args.zoom_m:.0f} mm around the reference', color=INK, fontsize=10)
    errors.set_title('tracking error', color=INK, fontsize=10)
    errors.set_xlim(0, end)
    errors.set_ylim(0, min(150., max(np.percentile(r['err'], 99) for r in runs)*1.1))
    errors.set_xlabel('time (s)', color=INK, fontsize=8)
    errors.set_ylabel('mm', color=INK, fontsize=8)
    errors.tick_params(colors=MUTED, labelsize=7)
    errors.grid(color=GRID, lw=.6)
    ref_dot, = zoom.plot([], [], marker='+', color=MUTED, ms=12, mew=1.5)
    artists = []
    for r in runs:
        moving = r['t'] > 1.
        rms = float(np.sqrt(np.mean(r['err'][moving]**2)))
        label = f"{r['label']}  (error RMS after start {rms:.1f} mm)"
        style = dict(ls=(0, (4, 2)) if r['dashed'] else '-')
        trail, = whole.plot([], [], color=r['colour'], lw=1.3, alpha=.9, label=label, **style)
        head, = whole.plot([], [], 'o', color=r['colour'], ms=4)
        detail, = zoom.plot([], [], color=r['colour'], lw=1.6, **style)
        tip, = zoom.plot([], [], 'o', color=r['colour'], ms=6)
        curve, = errors.plot([], [], color=r['colour'], lw=1.2, **style)
        artists.append((r, trail, head, detail, tip, curve))
    fig.legend(*whole.get_legend_handles_labels(), loc='lower center', fontsize=7.5, frameon=False, ncol=2)
    fig.suptitle(f'{args.title}: every controller version on the same job ({args.speed:g}x speed)', color=INK, fontsize=12)

    def draw(now):
        i0 = min(int(np.searchsorted(ref_run['t'], now)), len(ref_run['t'])-1)
        centre = ref_run['ref'][i0]
        zoom.set_xlim(centre[0]-args.zoom_m, centre[0]+args.zoom_m)
        zoom.set_ylim(centre[1]-args.zoom_m, centre[1]+args.zoom_m)
        ref_dot.set_data([centre[0]], [centre[1]])
        for r, trail, head, detail, tip, curve in artists:
            i = min(int(np.searchsorted(r['t'], now)), len(r['t'])-1)
            trail.set_data(r['xy'][:i+1, 0], r['xy'][:i+1, 1])
            head.set_data([r['xy'][i, 0]], [r['xy'][i, 1]])
            recent = (r['t'] > now-1.5) & (r['t'] <= now)
            detail.set_data(r['xy'][recent, 0], r['xy'][recent, 1])
            tip.set_data([r['xy'][i, 0]], [r['xy'][i, 1]])
            curve.set_data(r['t'][:i+1], r['err'][:i+1])
        return []
    args.output.parent.mkdir(parents=True, exist_ok=True)
    FuncAnimation(fig, draw, frames=times, blit=False).save(args.output, writer=PillowWriter(fps=args.fps))
    print(f'{args.output}: {len(times)} frames, {args.output.stat().st_size/1e6:.2f} MB')


if __name__ == '__main__':
    main()
