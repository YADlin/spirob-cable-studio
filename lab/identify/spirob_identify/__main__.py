"""Command line.

  uv run python -m spirob_identify check CAMPAIGN_DIR [...]
  uv run python -m spirob_identify fit --fit C1_DIR --validate C2_DIR --out results/<name> [--stage A]
  uv run python -m spirob_identify synth-test --out results/<name> [--stage A|AB]

The optimiser only reads campaign folders. Nothing here opens a motor or a camera.
"""
import argparse
import shlex
import sys
from pathlib import Path
import numpy as np
from .data import estimate_sigma, load_campaign
from .lab import DEFAULT_XML
from .params import ParamSet, load_model


def fixed_from(report):
    """Fitted values of an earlier stage, to hold fixed in the next one."""
    if not report:
        return None
    import json
    doc = json.loads(Path(report).read_text())
    return dict(zip(doc['parameters']['names'], doc['parameters']['fitted']))


def _stage(text):
    if not text or set(text) - set('ABCFR'):
        raise argparse.ArgumentTypeError('stage letters must be from A, B, C, F, R')
    return ''.join(sorted(set(text)))


def _common(p):
    p.add_argument('--xml', default=str(DEFAULT_XML), help='model to fit (default: lab/model/spirob_robot.xml)')
    p.add_argument('--out', required=True, help='new output folder (must not exist)')
    p.add_argument('--stage', default='A', type=_stage,
                   help='letters: A held poses (stiffness ratios, cable gain/offset); B moves (damping law); '
                        'C cable kp; F joint friction; R routing moment-arm scale. Default A.')
    p.add_argument('--sigma0', type=float, default=.1, help='initial CMA-ES step, as a fraction of each bound range')
    p.add_argument('--version', default='0.1', help='version written into the fitted XML file name')
    p.add_argument('--popsize', type=int, default=32)
    p.add_argument('--evaluations', type=int, default=8000)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--settle', type=float, default=2.0, help='seconds to reach and settle each held pose (0.8 s ramp + hold)')
    p.add_argument('--antagonist', default='slack', choices=['slack', 'taut'])
    p.add_argument('--engine', default='auto', choices=['auto', 'gpu', 'cpu'],
                   help='auto: GPU (MuJoCo-Warp) when CUDA is visible, else CPU worker processes')


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(prog='spirob_identify')
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('check', help='read campaigns and report what a fit would use')
    c.add_argument('campaigns', nargs='+')
    c.add_argument('--xml', default=str(DEFAULT_XML))
    c.add_argument('--camera-calibration')
    f = sub.add_parser('fit', help='fit on recorded campaigns, score on held-out campaigns')
    f.add_argument('--fit', nargs='+', required=True)
    f.add_argument('--validate', nargs='+', required=True)
    f.add_argument('--camera-calibration', help='lens + plane calibration JSON for the campaigns\' image size')
    f.add_argument('--allow-uncalibrated-camera', action='store_true',
                   help='method test only; the report is labelled as such')
    f.add_argument('--sigma-mm', type=float)
    f.add_argument('--fixed-from', help='fit_report.json of an earlier stage: its fitted values are held fixed')
    _common(f)
    k = sub.add_parser('calibrate', help='lens + bending-plane calibration from checkerboard photos (no robot motion)')
    k.add_argument('--board-images', nargs='+', required=True,
                   help='15-30 photos of the board at varied angles and positions, any height')
    k.add_argument('--pattern', required=True, help='inner corners, e.g. 9x6')
    k.add_argument('--square-mm', type=float, required=True)
    k.add_argument('--table-images', nargs='+', required=True,
                   help='1-3 photos of the board lying flat on the breadboard, any free area')
    k.add_argument('--board-thickness-mm', type=float, default=0.,
                   help='printed face above the breadboard when the board lies on it (card thickness)')
    k.add_argument('--strip-height-mm', default='94,86',
                   help='top of the black strip above the breadboard at base,tip (measured 8 Dec 2026: 94,86)')
    k.add_argument('--camera-height-mm', type=float, help='your tape-measure height of the lens, for comparison')
    k.add_argument('--no-strip-scale', action='store_true',
                   help='do not adjust the breadboard plane so the rest strip measures its known length')
    k.add_argument('--rest-campaign', help='campaign folder with a manually pointed pose at rest')
    k.add_argument('--rest-pose', type=int, help='pose number in --rest-campaign (default: first pose at rest)')
    k.add_argument('--rest-points', help='JSON {"j_002": [x, y], ..., "tip": [x, y]} of the robot at rest')
    k.add_argument('--rest-image', help='photo of the robot straight at rest: joints from the black centre strip')
    k.add_argument('--line-start', help='x,y near the top end of the black strip (default: the Lab comparison setup origin)')
    k.add_argument('--ruler', help='x1,y1,x2,y2,length_mm[,height_mm] of a ruler (default: lying on the breadboard)')
    k.add_argument('--size', default='1280x720', help='expected image size')
    k.add_argument('--xml', default=str(DEFAULT_XML))
    k.add_argument('--out', required=True, help='calibration JSON to write (must not exist)')
    mp = sub.add_parser('motion-plan', help='safe cable travel from MuJoCo and the Lab plan files (no robot)')
    mp.add_argument('--xml', default=str(DEFAULT_XML))
    mp.add_argument('--profile-from', action='append', default=[],
                    help='joint_fit.json or fit_report.json whose stiffness profile is checked too (repeatable)')
    mp.add_argument('--out', required=True, help='new folder for bounds, graph and plan files')
    t = sub.add_parser('timestep-check', help='landmark difference between the 2 ms fitting step and 0.1 ms (C1 design)')
    t.add_argument('--xml', default=str(DEFAULT_XML))
    t.add_argument('--fine', type=float, default=1e-4)
    t.add_argument('--coarse', type=float, default=2e-3)
    s = sub.add_parser('synth-test', help='recover a known parameter vector from synthetic C1, validate on C2')
    s.add_argument('--noise-mm', type=float, default=1.0)
    s.add_argument('--no-transients', action='store_true')
    s.add_argument('--sequential', action='store_true',
                   help='fit stage A on held poses first, then the other stages with A held fixed')
    _common(s)
    a = ap.parse_args(argv)
    command = 'uv run python -m spirob_identify ' + ' '.join(shlex.quote(x) for x in argv)
    mjm = load_model(a.xml)

    if a.cmd == 'check':
        for root in a.campaigns:
            camp = load_campaign(root, mjm.njnt, a.camera_calibration)
            kinds = {k: sum(s.kind == k for s in camp.segments) for k in ('static', 'transient')}
            sigma, groups, note = estimate_sigma(camp.segments)
            print(f'{camp.name}: {kinds["static"]} held poses, {kinds["transient"]} moves, '
                  f'{sum(s.n_points for s in camp.segments)} landmark points')
            print(f'  camera: {camp.meta["camera"]}; calibrated: {camp.calibrated}')
            print(f'  σ: {sigma:.3f} mm ({note})')
            d = np.array([s.disp_mm[-1] for s in camp.segments])
            if len(d):
                print(f'  cable displacement range: cable 0 {d[:, 0].min():+.1f}..{d[:, 0].max():+.1f} mm, '
                      f'cable 1 {d[:, 1].min():+.1f}..{d[:, 1].max():+.1f} mm')
            for w in camp.warnings:
                print('  ! ' + w)
        return 0

    if a.cmd == 'calibrate':
        import json
        from .calibrate import calibrate, rest_points_from_campaign, summary
        out = Path(a.out)
        if out.exists():
            raise SystemExit(f'{out} exists; choose a new name.')
        if sum(map(bool, (a.rest_campaign, a.rest_points, a.rest_image))) != 1:
            raise SystemExit('Give exactly one of --rest-image, --rest-campaign or --rest-points.')
        hint = None
        if a.rest_image:
            if a.line_start:
                hint = [float(v) for v in a.line_start.split(',')]
            else:
                from .lab import LAB
                setup = json.loads((LAB / 'lab.local.json').read_text())['comparison_setup']
                hint = [setup['translation_x_px'], setup['translation_y_px']]
            rest, source = None, dict(rest_image=str(a.rest_image))
        elif a.rest_campaign:
            rest, number, shape = rest_points_from_campaign(a.rest_campaign, a.rest_pose)
            source = dict(rest_campaign=str(a.rest_campaign), rest_pose=number)
        else:
            rest, source = json.loads(Path(a.rest_points).read_text()), dict(rest_points=str(a.rest_points))
        pattern = tuple(int(v) for v in a.pattern.lower().split('x'))
        size = tuple(int(v) for v in a.size.lower().split('x'))
        ruler = [float(v) for v in a.ruler.split(',')] if a.ruler else None
        heights = tuple(float(v) for v in a.strip_height_mm.split(','))
        cal = calibrate(sorted(a.board_images), pattern, a.square_mm, sorted(a.table_images), rest, a.xml,
                        strip_heights_mm=heights, board_thickness_mm=a.board_thickness_mm, ruler=ruler,
                        image_size=size, camera_height_mm=a.camera_height_mm, strip_scale=not a.no_strip_scale,
                        provenance=dict(command=command, xml=str(a.xml), pattern=list(pattern),
                                        square_mm=a.square_mm, **source),
                        rest_image=a.rest_image, line_hint=hint)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(cal, indent=2) + '\n')
        print(summary(cal)); print(f'Wrote {out}')
        from .lab import LAB
        full = out.resolve()
        rel = str(full.relative_to(LAB)) if full.is_relative_to(LAB) else str(full)   # the Lab reads it from lab/
        print('\nTo use it in the Lab, add to lab/config.json:')
        cl = {'start_px': [round(v, 1) for v in cal['centreline']['start_px']]} if 'centreline' in cal else None
        print(json.dumps(dict(camera_calibration=rel, **({'centreline': cl} if cl else {})), indent=2))
        return 0

    if a.cmd == 'motion-plan':
        import json
        from . import motion as M
        from .lab import LAB
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=False)
        extra = {}
        for f in a.profile_from:
            doc = json.loads(Path(f).read_text())
            if doc.get('kind') == 'spirob_identify_fit':
                # A spirob_identify fit: factors on the XML stiffness for j_003 … j_N (j_002 is the reference).
                factors = [r['fitted'] for r in doc['parameters']['table'] if r['parameter'].startswith('log_k_')]
                k_xml = load_model(a.xml).jnt_stiffness[1:]
                extra[f'fit {Path(f).parent.name}'] = list(k_xml / k_xml[0] * np.r_[1., factors])
            else:
                extra[f'joint fit {Path(f).parent.name}'] = M.measured_profile(f)
        bounds = M.derive(a.xml, extra=extra)
        local = json.loads((LAB / 'lab.local.json').read_text())
        rest = local['motion_profile']['rest_lengths_mm']
        setup = local['comparison_setup']
        plans = M.plans(bounds, rest, setup['mapping'], setup['signs'])
        (out / 'motion_bounds.json').write_text(json.dumps(bounds, indent=1, default=str) + '\n')
        M.plot(bounds, out / 'motion_bounds.png')
        for name, rows in plans.items():
            M.write_plan(out / f'plan_{name}.json', rows)
        lo = min(min(r['x'], r['y']) for rows in plans.values() for r in rows)
        hi = max(max(r['x'], r['y']) for rows in plans.values() for r in rows)
        print(f"Safe pulled travel P_safe = {bounds['p_safe_mm']:.1f} mm per cable "
              f"(limited by {bounds['limited_by']['variant']}, cable {bounds['limited_by']['side']}).")
        for k, v in bounds['sweeps'].items():
            print(f"  {k:50s} limit {v['limit_p_mm']:.1f} mm")
        print(f"Antagonist needs q - p <= {bounds['symmetric_payout_check']['max_q_minus_p_mm']:.3f} mm "
              f"more than the pulled cable gives; plans add {M.ANTAGONIST_SLACK_MM:g} mm slack.")
        print(f"Rest lengths {rest} mm (lab.local.json); plan lengths span {lo:.1f}..{hi:.1f} mm.")
        for name, rows in plans.items():
            print(f"  plan_{name}.json: {len(rows)} held poses")
        return 0

    if a.cmd == 'timestep-check':
        from .sim import timestep_check
        from .synth import design_c1, segments_from_design
        segs = segments_from_design('C1', design_c1(True), mjm.njnt)
        picks = [segs[0], segs[6], segs[14]] + [x for x in segs if x.kind == 'transient'][:4]
        rows = timestep_check(a.xml, picks, a.fine, a.coarse)
        for r in rows:
            print(f"{r['label']:24s} {r['kind']:9s} max {r['max_mm']:.3f} mm  final {r['final_mm']:.3f} mm")
        worst = max(r['max_mm'] for r in rows)
        print(f'worst {worst:.3f} mm -> {"OK" if worst < .5 else "too large: fit at a smaller timestep"} (gate 0.5 mm)')
        return 0

    from .fit import run_fit
    if a.cmd == 'fit':
        fits = [load_campaign(r, mjm.njnt, a.camera_calibration) for r in a.fit]
        vals = [load_campaign(r, mjm.njnt, a.camera_calibration) for r in a.validate]
        overlap = {c.name for c in fits} & {c.name for c in vals}
        if overlap:
            raise SystemExit('A campaign cannot be in both the fit and the validation set: ' + ', '.join(overlap))
        run_fit(fits, vals, a.xml, a.out, stages=a.stage, version=a.version, popsize=a.popsize,
                max_evaluations=a.evaluations, seed=a.seed, sigma0=a.sigma0, settle_s=a.settle,
                antagonist=a.antagonist, sigma_mm=a.sigma_mm, allow_uncalibrated=a.allow_uncalibrated_camera,
                command=command, fixed=fixed_from(a.fixed_from), engine=a.engine)
        return 0

    from .synth import design_c1, design_c2, make_truth, segments_from_design, synthesize, synthetic_campaign
    params = ParamSet(mjm, a.stage)
    truth = make_truth(params, stages=a.stage)
    tr = not a.no_transients and 'B' in a.stage
    c1 = segments_from_design('synthetic_C1', design_c1(tr), mjm.njnt)
    c2 = segments_from_design('synthetic_C2', design_c2(transients=tr), mjm.njnt)
    from .fit import cuda_available
    engine = a.engine if a.engine != 'auto' else ('gpu' if cuda_available() else 'cpu')
    a.engine = engine
    synthesize(mjm, params, truth, c1, a.noise_mm, seed=11, settle_s=a.settle, antagonist=a.antagonist, engine=engine,
               xml=a.xml)
    synthesize(mjm, params, truth, c2, a.noise_mm, seed=12, settle_s=a.settle, antagonist=a.antagonist, engine=engine,
               xml=a.xml)
    kw = dict(version=a.version, popsize=a.popsize, max_evaluations=a.evaluations, seed=a.seed, sigma0=a.sigma0,
              settle_s=a.settle, antagonist=a.antagonist, sigma_mm=a.noise_mm, command=command, truth=truth,
              engine=a.engine, per_campaign_offsets=False)   # synthetic design: one truth, no rest poses
    fit_c, val_c = [synthetic_campaign('synthetic_C1', c1)], [synthetic_campaign('synthetic_C2', c2)]
    if a.sequential and 'A' in a.stage and a.stage != 'A':
        first = run_fit(fit_c, val_c, a.xml, Path(a.out) / 'stage_A', stages='A', **kw)
        rest = a.stage.replace('A', '')
        fixed = dict(zip(first['parameters']['names'], first['parameters']['fitted']))
        n_rest = len(ParamSet(mjm, rest).names)
        kw['max_evaluations'] = min(a.evaluations, max(640, 320 * n_rest))   # few parameters: smaller budget
        doc = run_fit(fit_c, val_c, a.xml, Path(a.out) / f'stage_{rest}', stages=rest, fixed=fixed, **kw)
        fitted_names = set(first['parameters']['names']) | set(doc['parameters']['names'])
    else:
        doc = run_fit(fit_c, val_c, a.xml, a.out, stages=a.stage, **kw)
        fitted_names = set(doc['parameters']['names'])
    rows = doc['parameters']['table']
    print('\nParameter recovery (fitted parameters):')
    print(f'{"parameter":18s} {"truth":>10s} {"fitted":>10s} {"xml":>10s}')
    for r in rows:
        if r['parameter'] in fitted_names:
            print(f"{r['parameter']:18s} {r['truth']:10.4g} {r['fitted']:10.4g} {r['xml']:10.4g}")
    k = [r for r in rows if r['parameter'] in fitted_names and r['parameter'].startswith('log_k_')]
    if k:
        err = np.log([r['fitted'] / r['truth'] for r in k])
        print(f'stiffness ratio error: RMS {np.sqrt(np.mean(err ** 2)):.3f} in log (factor {np.exp(np.sqrt(np.mean(err ** 2))):.3f}),'
              f' worst {np.abs(err).max():.3f}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
