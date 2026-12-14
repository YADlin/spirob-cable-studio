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
    params.apply_cpu(mjm, x)
    _, t = params.fields(np.asarray(x)[None])
    gain = t['gain'][0]
    L0 = neutral_lengths(mjm)
    steps = int(round(settle_s / mjm.opt.timestep))
    diffs, used = [], 0
    for seg, pred in zip(segments, gpu_points):
        if seg.kind != 'static' or pred is None:
            continue
        offset = params.offset_for(t, seg.campaign, 0)
        mjm.qpos_spring[:] = params.spring_ref(t, seg.campaign, 0)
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


def cuda_available():
    try:
        import warp as wp
        wp.init()
        return wp.get_cuda_device_count() > 0
    except Exception:
        return False


def make_evaluator(engine, mjm, params, segs, sigma_mm, C, settle_s, antagonist, xml, timestep):
    if engine == 'gpu':
        return Evaluator(mjm, params, segs, sigma_mm, C, settle_s=settle_s, antagonist=antagonist)
    from .cpu import CpuEvaluator
    return CpuEvaluator(mjm, params, segs, sigma_mm, C, settle_s=settle_s, antagonist=antagonist, xml=xml,
                        timestep=timestep)


REST_MM = .05


def rest_offsets(engine, mjm, xml, timestep, base, stages, campaign, sigma_mm, settle_s, antagonist):
    """Rest bend of one campaign, fitted on its rest poses only (both cables at rest).

    The body's rest bend is a property of the session (the TPU takes a set), so a validation
    campaign's is measured from its rest poses; its bent poses stay an honest prediction."""
    rest = [s for s in campaign.segments if s.kind == 'static' and np.abs(s.disp_mm[0]).max() < REST_MM]
    if not rest:
        return {f'rest_bend_deg@{campaign.name}': 0.}, 0
    params = ParamSet(mjm, stages, campaigns=[campaign.name])
    names = [f'rest_bend_deg@{campaign.name}']
    params.set_active(names, fixed={k: v for k, v in base.items() if '@' not in k})
    ev = make_evaluator(engine, mjm, params, rest, sigma_mm, 16, settle_s, antagonist, xml, timestep)
    lo, hi = params.bounds()
    res = cma_minimize(None, params.x0(), lo, hi, sigma0=.05, popsize=16, max_evaluations=480, seed=1,
                       f_batch=ev, tol=0.)
    x, _ = least_squares_polish(ev, np.clip(res['x'], lo, hi), lo, hi, max_iterations=15, log=lambda *_: None)
    if hasattr(ev, 'close'):
        ev.close()
    return dict(zip(names, map(float, x))), len(rest)


def score_campaigns(engine, mjm, xml, timestep, base, stages, campaigns, sigma_mm, settle_s, antagonist, log):
    """Score campaigns with fixed model parameters and each campaign's rest-fitted offsets."""
    fixed = {k: v for k, v in base.items() if '@' not in k}
    offsets, counts = {}, {}
    for camp in campaigns:
        o, n = rest_offsets(engine, mjm, xml, timestep, base, stages, camp, sigma_mm, settle_s, antagonist)
        offsets.update(o); counts[camp.name] = n
    params = ParamSet(mjm, stages, campaigns=[c.name for c in campaigns])
    params.set_active([], fixed=dict(fixed, **offsets))
    segs = _segments(campaigns)
    one = make_evaluator(engine, mjm, params, segs, sigma_mm, 1, settle_s, antagonist, xml, timestep)
    result = one.score(np.zeros(0))
    if hasattr(one, 'close'):
        one.close()
    result['rest_offsets_mm'] = offsets
    result['rest_poses_used'] = counts
    return result


def run_fit(fit_campaigns, val_campaigns, xml, out_dir, stages='A', version='0.1', popsize=32,
            max_evaluations=8000, seed=0, sigma0=.1, settle_s=2.0, antagonist='slack', sigma_mm=None,
            allow_uncalibrated=False, command='', truth=None, fixed=None, timestep=2e-3, polish_iterations=30,
            log=print, engine='auto', per_campaign_offsets=True):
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
    params = ParamSet(mjm, stages, campaigns=[c.name for c in fit_campaigns] if per_campaign_offsets else None)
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
    if engine == 'auto':
        engine = 'gpu' if cuda_available() else 'cpu'
    log(f'Simulation engine: {engine}' + ('' if engine == 'gpu' else ' (no CUDA device visible; MuJoCo in worker processes)'))
    ev = make_evaluator(engine, mjm, params, fit_segs, sigma_mm, popsize, settle_s, antagonist, xml, timestep)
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
    if hasattr(ev, 'close'):
        ev.close()
    elapsed = time.time() - t0
    result['stats'].append(dict(evaluations=result['evaluations'] + polish['candidates'], best=polish['J'],
                                generation_best=polish['J'], generation_median=polish['J'],
                                sigma=result['stats'][-1]['sigma']))

    scores = {}
    one = make_evaluator(engine, mjm, params, fit_segs, sigma_mm, 1, settle_s, antagonist, xml, timestep)
    scores['fit'] = dict(xml=one.score(x0), fitted=one.score(x_fit))
    if hasattr(one, 'close'):
        one.close()
    if per_campaign_offsets:
        # Each validation campaign's cable offsets come from its own rest poses (for the XML and the
        # fit alike); its bent poses and moves are then predicted from the measured cable lengths.
        def val_campaigns_of(kind):
            return [type(c)(c.name, c.root, [x for x in c.segments if kind(x)], c.camera, c.warnings, c.meta)
                    for c in val_campaigns]
        keep = (lambda x: True) if set(stages) & set('BF') else (lambda x: x.kind == 'static')
        vc = val_campaigns_of(keep)
        scores['validate'] = dict(
            xml=score_campaigns(engine, mjm, xml, timestep, params.as_dict(x0), stages, vc, sigma_mm, settle_s,
                                antagonist, log),
            fitted=score_campaigns(engine, mjm, xml, timestep, params.as_dict(x_fit), stages, vc, sigma_mm,
                                   settle_s, antagonist, log))
        log('Validation rest bend from its rest poses (fitted model): ' +
            ', '.join(f'{k} {v:+.1f} deg' for k, v in scores['validate']['fitted']['rest_offsets_mm'].items()))
    else:
        one = make_evaluator(engine, mjm, params, val_segs, sigma_mm, 1, settle_s, antagonist, xml, timestep)
        scores['validate'] = dict(xml=one.score(x0), fitted=one.score(x_fit))
        if hasattr(one, 'close'):
            one.close()
    for key in ('fit', 'validate'):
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
               xml_out=str(xml_out), xml_out_name=name, timestep_s=timestep, integrator='implicitfast', engine=engine,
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
                                 offset_mm=[params.as_dict(x_fit)['offset_0_mm'], params.as_dict(x_fit)['offset_1_mm']],
                                 rest_bend_deg={k: v for k, v in params.as_dict(x_fit).items() if k.startswith('rest_bend')},
                                 per_campaign_rest_bend=per_campaign_offsets),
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
