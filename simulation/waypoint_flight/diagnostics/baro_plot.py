#!/usr/bin/env python3
"""Static flight figures from the CSV/JSON files produced by baro_audit.py."""
import argparse
import json
from pathlib import Path

import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np

INK = '#172e42'
MUTED = '#496075'
GRID = '#d8e1ea'
TRUE, LOCAL, LIO, PLAN = '#00786e', '#335bb2', '#bd6100', '#79519f'
COLORS = ['#5c6c80', '#b85514', TRUE, LOCAL, PLAN]
MARKS = ['s', '^', 'o', 'D', 'v']
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'


def font(size):
    return FontProperties(fname=FONT, size=size)


def base(ax, label, ylabel):
    ax.set_title(label, fontproperties=font(13), color=INK, loc='left', pad=13)
    ax.set_ylabel(ylabel, fontproperties=font(11), color=MUTED, labelpad=10)
    ax.set_axisbelow(True)
    ax.grid(axis='y', color=GRID, lw=.7)
    ax.spines['left'].set_visible(False)
    ax.spines['bottom'].set_color(GRID)
    ax.tick_params(axis='both', colors=MUTED, labelsize=10, length=0, pad=7)
    ax.tick_params(axis='x', labelbottom=True)
    for k in ('top', 'right'):
        ax.spines[k].set_visible(False)


def legend(fig, ax, y):
    symbols, words = ax.get_legend_handles_labels()
    fig.legend(symbols, words, loc='upper left', bbox_to_anchor=(.075, y), ncol=len(words),
               frameon=False, prop=font(10.5), columnspacing=1.6, handletextpad=.55)


def save(fig, f):
    fig.savefig(str(f), dpi=165, facecolor='white')
    plt.close(fig)


def compare(cases, out):
    fig, axes = plt.subplots(2, 1, figsize=(11.4, 7.6))
    fig.subplots_adjust(left=.09, right=.965, top=.792, bottom=.117, hspace=.48)
    fig.text(.081, .935, '七次切点的高度对照', fontproperties=font(20), color=INK)
    base(axes[0], 'Gazebo 机体高度与航点目标', '世界高度 (m)')
    base(axes[1], '扣除各自地面起点后，Gazebo 升高量与 PX4 升高量之差', '升高量差 (m)')
    x = np.arange(1, 8)
    target = np.array([p['goal'][2] for p in cases[0][1]['legs']])
    axes[0].plot(x, target, color=INK, lw=1.4, ls='--', marker='x', ms=6, label='航点目标')
    axes[1].axhline(0, color=MUTED, lw=1)
    for i, (_, data, name) in enumerate(cases):
        for ax, y in zip(axes, [[r['gz'][2] for r in data['legs']],
                                [r['gz_minus_px4_rise'] for r in data['legs']]]):
            ax.plot(x, y, color=COLORS[i], marker=MARKS[i], lw=1.8, ms=6,
                    markeredgecolor='white', markeredgewidth=.7, label=name)
    for ax in axes:
        ax.set_xticks(x)
        ax.set_xticklabels(['P%d' % i for i in x])
        ax.set_xlim(.83, 7.17)
        ax.margins(y=.14)
    legend(fig, axes[0], .91)
    fig.text(.088, .032, '每个点均对应原控制器的 wypt_reached。地面基准取各组进入 OFFBOARD 前 5 秒的中位数。连线表示航点顺序。',
             fontproperties=font(10), color=MUTED)
    save(fig, out/'comparison.png')


def trace(folder, data, name, out):
    s = np.genfromtxt(str(folder/'height-trace.csv'), delimiter=',', names=True)
    t = s['sim_s']
    p = data['legs']
    when = np.array([a['t'] for a in p])
    fig, axes = plt.subplots(2, 1, figsize=(11.4, 7.6))
    fig.subplots_adjust(left=.09, right=.965, top=.8, bottom=.13, hspace=.47)
    fig.text(.081, .936, name+'   /   从 OFFBOARD 到第七点', fontproperties=font(18), color=INK)
    a, b = axes
    base(a, '机体高度、原始本地位置与规划输出', '高度 (m)')
    base(b, '各自扣除地面起点后的升高量差', 'Gazebo 减估计 (m)')
    a.plot(t, s['gz_z'], c=TRUE, lw=2.2, label='Gazebo 真值')
    a.plot(t, s['local_z'], c=LOCAL, lw=1.7, label='MAVROS 本地位置')
    a.plot(t, s['plan_z'], c=PLAN, lw=1.2, ls='--', label='EGO 轨迹输出')
    a.scatter(when, [r['goal'][2] for r in p], s=40, marker='x', c=INK, label='切点时的目标', zorder=4)
    a.scatter(when, [r['gz'][2] for r in p], s=24, c=TRUE, edgecolors='white', lw=.6, zorder=5)
    legend(fig, a, .91)
    b.axhline(0, c=MUTED, lw=1)
    b.plot(t, s['gz_minus_lio_rise'], c=LIO, lw=1.4, ls='--', label='相对 FAST-LIO')
    b.plot(t, s['gz_minus_px4_rise'], c=LOCAL, lw=1.9, label='相对 PX4')
    b.legend(frameon=False, prop=font(10), loc='lower right', bbox_to_anchor=(1, 1.01), ncol=2)
    for ax in axes:
        ax.set_xlim(t[0], t[-1]+1.5)
        ax.margins(y=.15)
        for i, q in enumerate(when):
            ax.axvline(q, color='#9aabb7', lw=.7, zorder=0)
            near = i and (q-when[i-1]) < .036*(t[-1]-t[0])
            ax.text(q, .82 if near else .94, 'P%d' % (i+1), transform=ax.get_xaxis_transform(),
                    color=INK, fontsize=9, ha='center', va='center',
                    bbox=dict(boxstyle='square,pad=.12', facecolor='white', alpha=.85, edgecolor='none'))
    b.set_xlabel('仿真时间 (s)', fontproperties=font(11), color=MUTED, labelpad=8)
    save(fig, out/(folder.name+'-height.png'))

    fig, ax = plt.subplots(figsize=(7.6, 7.8))
    fig.subplots_adjust(left=.128, right=.955, bottom=.11, top=.825)
    fig.text(.085, .932, name+'   /   水平轨迹', fontproperties=font(17), color=INK)
    base(ax, '', '北向 Y (m)')
    ax.set_aspect('equal', adjustable='box')
    ax.grid(axis='x', color=GRID, lw=.7)
    ax.plot(s['gz_x'], s['gz_y'], c=TRUE, lw=1.95, label='Gazebo 真值')
    ax.plot(s['local_x'], s['local_y'], c=LOCAL, lw=1.3, ls='--', label='MAVROS 本地位置')
    for k, c, mark in (('gz', TRUE, 'o'), ('local', LOCAL, 's'), ('goal', INK, 'x')):
        xy = np.array([a[k] for a in p])
        ax.scatter(*xy[:, :2].T, s=44 if mark=='x' else 30, c=c, marker=mark, zorder=4,
                   label='目标位置' if k == 'goal' else None)
    for i, a in enumerate(p):
        ax.annotate('P%d' % (i+1), a['goal'][:2], xytext=(8, 7), textcoords='offset points',
                    ha='left', va='bottom', fontsize=10, color=INK,
                    bbox=dict(boxstyle='square,pad=.12', facecolor='white', alpha=.85, edgecolor='none'))
    legend(fig, ax, .895)
    ax.margins(.13)
    ax.set_xlabel('东向 X (m)', fontproperties=font(11), color=MUTED, labelpad=9)
    save(fig, out/(folder.name+'-xy.png'))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out', type=Path)
    ap.add_argument('cases', nargs='+', help='table-folder=label, in comparison order')
    args = ap.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    cases = []
    for spec in args.cases:
        folder, label = spec.split('=', 1)
        folder = Path(folder)
        data = json.loads((folder/'height.json').read_text())
        if len(data['legs']) != 7 or data['result'] != 'FLIGHT_PASS':
            raise ValueError('Only completed seven-point flights can be compared')
        cases.append((folder, data, label))
    compare(cases, args.out)
    for case in cases:
        trace(*case, args.out)
