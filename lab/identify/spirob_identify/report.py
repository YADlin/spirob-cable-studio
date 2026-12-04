"""Fit report: JSON, parameter table, convergence graph and validation error graph."""
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

BLUE, ORANGE, GREY = '#1f6fb2', '#d9822b', '#9aa0a6'


def _encode(v):
    if isinstance(v, np.ndarray):
        return v.tolist()
    if isinstance(v, np.generic):
        return v.item()
    if isinstance(v, float) and not np.isfinite(v):
        return None
    raise TypeError(type(v).__name__)


def write_json(path, doc):
    Path(path).write_text(json.dumps(doc, indent=2, default=_encode) + '\n')


def parameter_table(path, params, x_fit, x_start, truth=None):
    rows = []
    fitted, start = params.as_dict(x_fit), params.as_dict(x_start)
    for s in params.all_specs:
        active = s.name in params.names
        row = dict(parameter=s.name, stage=s.stage, active=active, unit=s.unit, meaning=s.meaning,
                   xml=s.physical(s.x_xml), start=s.physical(start[s.name]), fitted=s.physical(fitted[s.name]),
                   lower=s.physical(s.lo), upper=s.physical(s.hi),
                   at_bound=active and (abs(fitted[s.name] - s.lo) < 1e-3 * (s.hi - s.lo)
                                        or abs(fitted[s.name] - s.hi) < 1e-3 * (s.hi - s.lo)))
        if truth is not None:
            row['truth'] = s.physical(truth[s.name])
        rows.append(row)
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader(); w.writerows(rows)
    return rows


def convergence_plot(path, stats, title):
    ev = np.array([s['evaluations'] for s in stats])
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6), layout='constrained')
    ax[0].plot(ev, [s['generation_median'] for s in stats], color=GREY, lw=1, label='generation median')
    ax[0].plot(ev, [s['best'] for s in stats], color=BLUE, lw=2, label='best so far')
    ax[0].set_yscale('log'); ax[0].set_xlabel('simulated candidates'); ax[0].set_ylabel('loss J (per point)')
    ax[0].legend(frameon=False); ax[0].grid(alpha=.3)
    ax[1].plot(ev, [s['sigma'] for s in stats], color=ORANGE, lw=2)
    ax[1].set_yscale('log'); ax[1].set_xlabel('simulated candidates'); ax[1].set_ylabel('CMA-ES step size σ')
    ax[1].grid(alpha=.3)
    fig.suptitle(title)
    fig.savefig(path, dpi=130); plt.close(fig)


def validation_plot(path, scores, title):
    """Per-segment landmark RMSE at the start (XML, or the earlier stage's fit) and after the fit."""
    groups = [('fit', 'Fit set'), ('validate', 'Validation set')]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), layout='constrained', sharey=True)
    for ax, (key, label) in zip(axes, groups):
        before = scores[key]['xml']['segments']; after = scores[key]['fitted']['segments']
        n = np.arange(len(after))
        b = [r['rmse_mm'] if r['ok'] else np.nan for r in before]
        a = [r['rmse_mm'] if r['ok'] else np.nan for r in after]
        ax.bar(n - .2, b, .4, color=GREY, label=f"start: XML or earlier stage (RMSE {scores[key]['xml']['rmse_mm'] or float('nan'):.2f} mm)")
        ax.bar(n + .2, a, .4, color=BLUE, label=f"fitted (RMSE {scores[key]['fitted']['rmse_mm'] or float('nan'):.2f} mm)")
        kinds = ['m' if r['kind'] == 'transient' else '' for r in after]
        ax.set_xticks(n, [f"{r['number']}{k}" for r, k in zip(after, kinds)], fontsize=6, rotation=90)
        ax.set_title(f'{label} ({len(after)} segments; m = move)'); ax.set_xlabel('pose / move')
        ax.legend(frameon=False, fontsize=8); ax.grid(axis='y', alpha=.3)
    axes[0].set_ylabel('landmark RMSE [mm]')
    fig.suptitle(title)
    fig.savefig(path, dpi=130); plt.close(fig)


def markdown(path, doc):
    s = doc['scores']
    L = [f"# Fit report — {doc['xml_out_name']}", '',
         f"Date {doc['date']}. Stages {doc['stages']}. Tool {doc['tool_version']}.", '',
         f"Command: `{doc['command']}`", '',
         '## Data', '']
    for c in doc['campaigns']:
        L.append(f"- **{c['name']}** ({c['set']}): {c['segments']} segments, camera: {c['camera']}")
        for w in c['warnings']:
            L.append(f'  - ⚠ {w}')
    L += ['', f"Landmark noise σ = {doc['sigma_mm']:.3f} mm ({doc['sigma_note']}).", '',
          '## Error (landmark RMSE, mm)', '', '| set | start (XML or earlier stage) | fitted |', '|---|---|---|']
    for k in ('fit', 'validate'):
        if k in s:
            L.append(f"| {k} | {s[k]['xml']['rmse_mm']:.3f} | {s[k]['fitted']['rmse_mm']:.3f} |")
    L += ['', f"CPU cross-check of the fitted XML: max landmark difference {doc['cpu_check']['max_mm']:.4f} mm "
              f"over {doc['cpu_check']['poses']} held poses ({'PASS' if doc['cpu_check']['pass'] else 'FAIL'}, gate 0.5 mm).",
          '', '## Parameters', '', 'See parameters.csv.']
    if doc.get('agreement'):
        a = doc['agreement']
        L += ['', f"## Agreement on the validation campaign: {'GOOD' if a['good'] else 'NOT YET'}", '',
              '| check | value | target | |', '|---|---|---|---|']
        for r in a['checks']:
            v = '—' if r['value'] is None else f"{r['value']:.2f}"
            L.append(f"| {r['check']} | {v} | ≤ {r['target']:g} | {'' if r['passed'] is None else ('pass' if r['passed'] else 'FAIL')} |")
    if doc.get('warnings'):
        L += ['', '## Warnings', ''] + [f'- {w}' for w in doc['warnings']]
    Path(path).write_text('\n'.join(L) + '\n')
