"""Estimator-only paired Monte Carlo; truth is used for scoring, never updating."""
import argparse
import copy
import json
from pathlib import Path
import numpy as np
from scipy.stats import chi2
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.estimation.grasp_prediction import PositionPredictor,PositionMeasurement


def validate(output,trials=300):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    settings=json.loads((CONFIG_DIR/'grasp_prediction_config.json').read_text())
    adaptation=json.loads((CONFIG_DIR/'adaptive_noise_config.json').read_text())
    rows=[]
    for seed in range(trials):
        rng=np.random.default_rng(910000+seed)
        fixed=PositionPredictor('grasp_motion',np.zeros(3),np.eye(3),settings)
        adaptive=PositionPredictor('grasp_motion',np.zeros(3),np.eye(3),{**settings,'measurement_noise_adaptation':adaptation})
        truth=rng.normal(0,settings['grasp_prior_std_m'],3)
        for tick in range(120):
            now=tick*.1
            if tick:
                truth+=rng.normal(0,settings['offset_diffusion_m_sqrt_s']*np.sqrt(.1),3)
                fixed.predict(.1);adaptive.predict(.1)
            noise_scale=16. if 4<=now<7 else 1.
            noise=rng.normal(0,.003*np.sqrt(noise_scale),(2,3))
            batch=[] if 5<=now<6.2 else [PositionMeasurement(name,now,truth+error,np.eye(3)*.003**2) for name,error in zip(['a','b'],noise)]
            for name,estimator in [('fixed',fixed),('adaptive',adaptive)]:
                estimator.update_batch(batch)
                error=estimator.x-truth;nees=float(error@np.linalg.solve(estimator.P,error))
                rows.append(dict(seed=seed,time_s=now,mode=name,nees=nees,squared_error_m2=float(error@error),
                    covered95=bool(nees<=chi2.ppf(.95,3)),scale=estimator.measurement_noise_scale))
    windows={'nominal_before':[0.,4.],'noise':[4.,7.],'recovery':[7.,12.]}
    summary=[]
    for window,(start,end) in windows.items():
        for mode in ['fixed','adaptive']:
            selected=[r for r in rows if r['mode']==mode and start<=r['time_s']<end]
            summary.append(dict(window=window,mode=mode,samples=len(selected),mean_nees=float(np.mean([r['nees'] for r in selected])),
                coverage95=float(np.mean([r['covered95'] for r in selected])),
                rms_error_mm=float(np.sqrt(np.mean([r['squared_error_m2'] for r in selected]))*1000),
                mean_variance_scale=float(np.mean([r['scale'] for r in selected]))))
    lookup={(r['window'],r['mode']):r for r in summary}
    passed=lookup['noise','adaptive']['mean_nees']<lookup['noise','fixed']['mean_nees']*.6 and lookup['noise','adaptive']['coverage95']>.85
    result=dict(scope='Independent matched synthetic trajectories; not manipulation outcomes or a safety certificate',trials=trials,
        settings=settings,adaptation=adaptation,summary=summary,engineering_gate=dict(passed=bool(passed),
        criterion='Noisy-window mean NEES reduces by >=40% and empirical 95% coverage exceeds 85%; not a formal calibration certificate'))
    (output/'report.json').write_text(json.dumps(result,indent=2)+'\n')
    import gzip
    with gzip.open(output/'samples.json.gz','wt') as stream:json.dump(rows,stream)
    print(json.dumps(result,indent=2));return passed


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--trials',type=int,default=300)
    args=parser.parse_args()
    if not validate(args.output,args.trials):raise SystemExit(1)
