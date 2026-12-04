"""Fit the XML to recorded campaigns with CMA-ES and score it on held-out campaigns."""
import datetime as dt
import hashlib
import time
from pathlib import Path
import numpy as np
from . import __version__
from .export import export_xml, fitted_name
from .lab import cma_minimize, git_state
from .loss import Evaluator
from .params import ParamSet, load_model
from .report import convergence_plot, markdown, parameter_table, validation_plot, write_json
from .sim import control, cpu_rollout, landmarks_for, neutral_lengths, settle_schedule
from .data import estimate_sigma

CPU_GATE_MM = .5

# "Good agreement" on the VALIDATION campaign (engineering judgement, 4 Dec 2026; adjustable).
# Measurement: the black centre strip lands within ~0.8 mm (1.3 px at 720p) of hand-placed
# joints, so ~1.0–1.4 mm RMS is the floor any model can reach. 2 mm leaves room for that plus a
# small model error. The tip carries the task (egg contact): 4 mm is 1.6 % of the 245 mm body.
# A fit that is much better on its own data than on new data is overfitted: ratio ≤ 1.3.
AGREEMENT = dict(landmark_rmse_mm=2.0, tip_rmse_mm=4.0, worst_pose_rmse_mm=5.0, moves_rmse_mm=3.0,
                 validation_over_fit=1.3)


def agreement(scores, targets=AGREEMENT):
    """Pass/fail of the fitted model against the targets, on the validation set."""
    val, fit = scores['validate']['fitted'], scores['fit']['fitted']
    seg = [r for r in val['segments'] if r['ok']]
    held = [r for r in seg if r['kind'] == 'static']
    moves = [r for r in seg if r['kind'] == 'transient']
    tips = [r['tip_mm'] for r in held if r.get('tip_mm') is not None]
    checks = [('landmark_rmse_mm', 'Landmark RMSE, validation', val['rmse_mm']),
              ('tip_rmse_mm', 'Tip RMSE, validation held poses', float(np.sqrt(np.mean(np.square(tips)))) if tips else None),
              ('worst_pose_rmse_mm', 'Worst validation held pose', max((r['rmse_mm'] for r in held), default=None)),
              ('moves_rmse_mm', 'Moves RMSE, validation', float(np.sqrt(np.mean([r['rmse_mm'] ** 2 for r in moves]))) if moves else None),
              ('validation_over_fit', 'Validation RMSE / fit RMSE', val['rmse_mm'] / fit['rmse_mm'] if fit['rmse_mm'] else None)]
    rows = [dict(key=k, check=t, value=v, target=targets[k], passed=None if v is None else bool(v <= targets[k]))
            for k, t, v in checks]
    failed = [r for r in rows if r['passed'] is False]
    return dict(targets=targets, checks=rows, good=not failed and val['failed'] == 0,
                failed_segments=val['failed'])


def _segments(campaigns):
    return [s for c in campaigns for s in c.segments]


def cpu_check(xml, params, x, segments, settle_s, antagonist, gpu_points, n=5):
    """Fitted XML on CPU MuJoCo must reproduce the GPU held poses within CPU_GATE_MM."""
    mjm = load_model(xml)
    gain, offset = params.apply_cpu(mjm, x)
    L0 = neutral_lengths(mjm)
    steps = int(round(settle_s / mjm.opt.timestep))
    diffs, used = [], 0
    for seg, pred in zip(segments, gpu_points):
        if seg.kind != 'static' or pred is None:
            continue
        ctrl = settle_schedule(L0, control(L0, seg.disp_mm[0], gain, offset, antagonist), steps,
                               mjm.opt.timestep)
        joints, _ = cpu_rollout(mjm, ctrl)
        lm = landmarks_for(joints, seg.mode)
        diffs.append(float(np.max(np.linalg.norm(lm - np.asarray(pred)[0], axis=-1))))
        used += 1
        if used >= n:
            break
    worst = max(diffs) if diffs else float('nan')
    return dict(poses=used, max_mm=worst, pass_=bool(diffs) and worst <= CPU_GATE_MM)


def least_squares_polish(ev, x0, lo, hi, max_iterations=30, rel_step=1e-3, log=print):
    """Trust-region least squares from the CMA-ES result; Jacobian columns in one GPU batch."""
    from scipy.optimize import least_squares
    span = hi - lo
    cache = {}
    count = [0]

    def batch(X):
        count[0] += len(X)
        return ev.residuals(X)

    def fun(x):
        key = x.tobytes()
        if key not in cache:
            cache.clear(); cache[key] = batch(x[None])[0]
        return cache[key]

    def jac(x):
        h = rel_step * span
        step = np.where(x + h <= hi, h, -h)
        X = np.vstack([x[None], x[None] + np.diag(step)])
        R = batch(X)
        return (R[1:] - R[0]).T / step

    J0 = .5 * float(np.sum(fun(x0) ** 2)) / max(ev.n_points, 1)
    res = least_squares(fun, x0, jac=jac, bounds=(lo, hi), method='trf', x_scale='jac', max_nfev=max_iterations)
    x = np.clip(res.x, lo, hi)
    J1 = .5 * float(np.sum(fun(x) ** 2)) / max(ev.n_points, 1)
    if J1 > J0:                       # never return something worse than the global search found
        x, J1 = x0, J0
    log(f'Least-squares polish: J {J0:.4f} -> {J1:.4f} ({res.nfev} steps, {count[0]} candidates, {res.message})')
    return x, dict(J_start=J0, J=J1, steps=int(res.nfev), candidates=count[0], message=str(res.message))


def run_fit(fit_campaigns, val_campaigns, xml, out_dir, stages='A', version='0.1', popsize=32,
            max_evaluations=8000, seed=0, sigma0=.1, settle_s=2.0, antagonist='slack', sigma_mm=None,
            allow_uncalibrated=False, command='', truth=None, fixed=None, timestep=2e-3, polish_iterations=30,
            log=print):
    uncal = [c.name for c in fit_campaigns + val_campaigns if not c.calibrated]
    if uncal and not allow_uncalibrated:
        raise ValueError('Camera not lens/plane-calibrated for: ' + ', '.join(uncal) +
                         '. Redo the 720p calibration (camera_calibration.json) before a camera-based fit, '
                         'or pass --allow-uncalibrated-camera for a labelled method test.')
    if not fit_campaigns or not val_campaigns:
        raise ValueError('Give at least one fit campaign and one validation campaign (split by campaign).')
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=False)
    xml = Path(xml).resolve()
    mjm = load_model(xml, timestep)
    params = ParamSet(mjm, stages)
    params.set_stages(stages, fixed)
    fit_segs, val_segs = _segments(fit_campaigns), _segments(val_campaigns)
    if not set(stages) & set('BF'):
        # Held-pose stages: moves add cost, and their many frames would swamp the prior.
        fit_segs = [x for x in fit_segs if x.kind == 'static']
        val_segs = [x for x in val_segs if x.kind == 'static']
    if fixed:
        log('Held fixed from an earlier stage: ' + ', '.join(sorted(fixed)))
    if sigma_mm is None:
        sigma_mm, groups, note = estimate_sigma(fit_segs)
    else:
        note = 'given on the command line'
    log(f'{len(fit_segs)} fit segments, {len(val_segs)} validation segments, σ = {sigma_mm:.3f} mm ({note})')
    log(f'{len(params.names)} active parameters (stages {stages}); population {popsize}; budget {max_evaluations}')
    ev = Evaluator(mjm, params, fit_segs, sigma_mm, popsize, settle_s=settle_s, antagonist=antagonist)
    x0 = params.x0(); lo, hi = params.bounds()
    t0 = time.time()

    def progress(n, total, best):
        log(f'  {n:5d}/{total} candidates  best J {best:.4f}  ({time.time() - t0:.0f} s)')

    # tol=0: run the whole budget (the Lab's 30-generation stagnation stop ends too early here).
    result = cma_minimize(None, x0, lo, hi, sigma0=sigma0, popsize=popsize, max_evaluations=max_evaluations,
                          seed=seed, callback=progress, f_batch=ev, tol=0.)
    x_cma = np.clip(result['x'], lo, hi)
    log(f'CMA-ES: {result["evaluations"]} candidates, {result["generations"]} generations, '
        f'J {result["f"]:.4f}, {time.time() - t0:.0f} s')
    x_fit, polish = least_squares_polish(ev, x_cma, lo, hi, max_iterations=polish_iterations, log=log)
    elapsed = time.time() - t0
    result['stats'].append(dict(evaluations=result['evaluations'] + polish['candidates'], best=polish['J'],
                                generation_best=polish['J'], generation_median=polish['J'],
                                sigma=result['stats'][-1]['sigma']))

    scores = {}
    for key, segs in (('fit', fit_segs), ('validate', val_segs)):
        one = Evaluator(mjm, params, segs, sigma_mm, 1, settle_s=settle_s, antagonist=antagonist)
        scores[key] = dict(xml=one.score(x0), fitted=one.score(x_fit))
        log(f"{key:9s} RMSE  XML {scores[key]['xml']['rmse_mm']:.3f} mm  ->  fitted {scores[key]['fitted']['rmse_mm']:.3f} mm")
    check = cpu_check(xml, params, x_fit, fit_segs, settle_s, antagonist,
                      [r['predicted_mm'] for r in scores['fit']['fitted']['segments']])
    check['pass'] = check.pop('pass_')
    log(f"CPU cross-check: max {check['max_mm']:.4f} mm over {check['poses']} poses -> {'PASS' if check['pass'] else 'FAIL'}")

    date = dt.date.today()
    name = fitted_name(version, date)
    provenance = dict(tool_version=__version__, date=str(date), fit=[c.name for c in fit_campaigns],
                      validate=[c.name for c in val_campaigns], stages=stages, command=command)
    xml_out = export_xml(xml, _fitted_cpu_model(xml, params, x_fit), params, x_fit, out_dir / name, provenance)
    rows = parameter_table(out_dir / 'parameters.csv', params, x_fit, x0, truth)
    convergence_plot(out_dir / 'convergence.png', result['stats'], f'CMA-ES convergence — {name}')
    validation_plot(out_dir / 'validation_error.png', scores, f'Landmark error per pose — {name}')
    warnings = [w for c in fit_campaigns + val_campaigns for w in c.warnings]
    if uncal:
        warnings.insert(0, 'METHOD TEST ONLY: camera not calibrated for ' + ', '.join(uncal) + '.')
    if not check['pass']:
        warnings.append('CPU cross-check failed: the fitted XML does not reproduce the GPU poses on CPU MuJoCo.')
    at_bound = [r['parameter'] for r in rows if r['at_bound']]
    if at_bound:
        warnings.append('Parameters at a search bound: ' + ', '.join(at_bound))
    doc = dict(kind='spirob_identify_fit', tool_version=__version__, date=str(date), command=command,
               stages=stages, fixed=fixed, xml_in=str(xml), xml_in_sha256=hashlib.sha256(xml.read_bytes()).hexdigest(),
               xml_out=str(xml_out), xml_out_name=name, timestep_s=timestep, integrator='implicitfast',
               settle_s=settle_s, antagonist=antagonist, sigma_mm=sigma_mm, sigma_note=note,
               loss=dict(form='J = w_s mean_static huber(|e|/σ) + w_d mean_dynamic huber(|e|/σ) + (prior + smooth)/N',
                         w_static=ev.ws, w_dynamic=ev.wd, huber_c=3., n_points=ev.n_points),
               campaigns=[dict(name=c.name, set=s, segments=len(c.segments), camera=c.meta.get('camera', 'synthetic'),
                               warnings=c.warnings, root=c.root)
                          for s, cs in (('fit', fit_campaigns), ('validate', val_campaigns)) for c in cs],
               optimizer=dict(method='CMA-ES (lab/cmaes.py, batched) + least-squares polish', polish=polish,
                              cma_x=x_cma, popsize=popsize, budget=max_evaluations,
                              seed=seed, sigma0=sigma0, evaluations=result['evaluations'],
                              generations=result['generations'], seconds=elapsed, stats=result['stats']),
               parameters=dict(names=params.names, start=x0, fitted=x_fit, table=rows),
               transmission=dict(gain=[params.as_dict(x_fit)['gain_0'], params.as_dict(x_fit)['gain_1']],
                                 offset_mm=[params.as_dict(x_fit)['offset_0_mm'], params.as_dict(x_fit)['offset_1_mm']]),
               scores=scores, cpu_check=check, git=git_state(), warnings=warnings, truth=truth)
    doc['agreement'] = agreement(scores)
    log('Agreement on validation: ' + ('GOOD' if doc['agreement']['good'] else 'NOT YET') + ' — ' +
        '; '.join(f"{r['check']} {r['value']:.2f} (≤ {r['target']:g})" for r in doc['agreement']['checks'] if r['value'] is not None))
    write_json(out_dir / 'fit_report.json', doc)
    markdown(out_dir / 'fit_report.md', doc)
    log(f'Wrote {xml_out}')
    return doc


def _fitted_cpu_model(xml, params, x):
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(xml))        # XML's own timestep/integrator; only fields change
    params.apply_cpu(m, x)
    return m
