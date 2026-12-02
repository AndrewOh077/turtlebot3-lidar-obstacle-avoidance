#!/usr/bin/env python3
"""Plot v1 vs v2 vs v3 from results/results.csv -> media/comparison.png"""
import csv
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
rows = list(csv.DictReader(open(os.path.join(ROOT, 'results', 'results.csv'))))

# Use the runs that have state_switches (same metrics version) for each version
pick = {('v1', '0.5'): 'v1_safe0.5_run2', ('v1', '0.7'): 'v1_safe0.7_run2',
        ('v2', '0.5'): 'v2_safe0.5', ('v2', '0.7'): 'v2_safe0.7',
        ('v3', '0.5'): 'v3_safe0.5', ('v3', '0.7'): 'v3_safe0.7'}
VERSIONS = ['v1', 'v2', 'v3']
by_label = {r['label']: r for r in rows}

COLORS = {'v1': '#257de0', 'v2': '#f47230', 'v3': '#00b894'}  # fixed categorical order
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'
panels = [('distance_m', 'Distance traveled (m)', '{:.1f}', 'higher is better'),
          ('stuck_time_s', 'Time stuck (s)', '{:.0f}', 'lower is better'),
          ('state_switches', 'Command switches', '{:.0f}', 'lower is better'),
          ('min_clearance_m', 'Closest approach to an obstacle (m)', '{:.2f}', 'higher is safer')]

plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11})
fig, axes = plt.subplots(2, 2, figsize=(12, 7.6), dpi=150)
x = [0, 1]
w = 0.26
for ax, (key, title, fmt, hint) in zip(axes.flat, panels):
    ymax = 0
    for i, ver in enumerate(VERSIONS):
        vals = [float(by_label[pick[(ver, d)]][key]) for d in ('0.5', '0.7')]
        ymax = max(ymax, *vals)
        for xi, v in zip(x, vals):
            xpos = xi + (i - 1) * (w + 0.025)
            ax.bar(xpos, v, width=w, color=COLORS[ver], linewidth=0)
            ax.text(xpos, v, fmt.format(v), ha='center', va='bottom',
                    fontsize=10, color=TEXT, fontweight='bold')
    ax.set_xlim(-0.5, 1.5)
    ax.set_ylim(0, ymax * 1.18 if ymax else 1)
    ax.set_xticks(x, ['safe 0.5 m', 'safe 0.7 m'], color=TEXT)
    ax.set_title(title, loc='left', fontsize=12, color=TEXT, fontweight='bold', pad=18)
    ax.text(0, 1.02, hint, transform=ax.transAxes, fontsize=9, color=TEXT2)
    ax.grid(axis='y', color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right', 'left'):
        ax.spines[s].set_visible(False)
    ax.spines['bottom'].set_color('#bbbbbb')
    ax.tick_params(axis='y', colors=TEXT2, length=0)
    ax.tick_params(axis='x', length=0)

handles = [plt.Rectangle((0, 0), 1, 1, color=COLORS[v]) for v in VERSIONS]
fig.legend(handles, ['v1: reactive, no memory', 'v2: + state machine & hysteresis',
                     'v3: + robot-width corridor check'],
           loc='upper center', ncol=3, frameon=False, bbox_to_anchor=(0.5, 1.0),
           labelcolor=TEXT)
fig.tight_layout(rect=(0, 0, 1, 0.95), h_pad=2.5)
out = os.path.join(ROOT, 'media', 'comparison.png')
fig.savefig(out, facecolor='white')
print('saved', out)
