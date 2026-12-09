"""Evaluator-only posterior position scoring with exact held-window completeness."""
import numpy as np
from scipy.stats import chi2
from perception_mpc.simulation.replay import RecordedEpisode


def score_positions(times, errors, covariances, held, window, period=.1):
    times=np.asarray(times,dtype=float)
    errors=np.asarray(errors,dtype=float)
    covariances=np.asarray(covariances,dtype=float)
    held=np.asarray(held,dtype=bool)
    if errors.shape!=(len(times),3) or covariances.shape!=(len(times),3,3) or held.shape!=times.shape:
        raise ValueError('Mismatched scoring arrays')
    selected=(times>=window[0]-1e-8)&(times<window[1]-1e-8)&held
    expected=np.arange(round((window[1]-window[0])/period))*period+window[0]
    stamp=times[selected]
    complete=bool(len(stamp)==len(expected) and np.allclose(stamp,expected,atol=1e-8,rtol=0))
    result=dict(complete_window=complete,observed_held_ticks=len(stamp),expected_ticks=len(expected),metrics=None)
    if not len(stamp):return result
    e,p=errors[selected],covariances[selected]
    if not np.isfinite(e).all() or not np.isfinite(p).all() or not np.allclose(p,p.transpose(0,2,1),atol=1e-12,rtol=1e-8):
        raise ValueError('Invalid posterior values')
    roots=np.linalg.cholesky(p)
    whitened=np.linalg.solve(roots,e[...,None])[...,0]
    nees=np.sum(whitened**2,axis=1)
    logdet=2*np.log(np.diagonal(roots,axis1=1,axis2=2)).sum(axis=1)
    coverage={str(level):float(np.mean(nees<=chi2.ppf(level,3))) for level in [.5,.8,.9,.95,.99]}
    result['metrics']=dict(coverage=coverage,absolute_coverage95_error=abs(coverage['0.95']-.95),
        mean_nees=float(nees.mean()),rmse_mm=float(1000*np.sqrt(np.mean(np.sum(e**2,axis=1)))),
        mean_volume95_mm3=float(np.mean((4*np.pi/3)*chi2.ppf(.95,3)**1.5*np.exp(logdet/2))*1e9),
        mean_gaussian_nll=float(np.mean(.5*(3*np.log(2*np.pi)+logdet+nees))))
    return result


def score_recording(path,window):
    episode=RecordedEpisode(path)
    kind=episode.metadata['sample_kinds']['command']
    lookup={round(float(episode.times[i]),8):int(i) for i in np.flatnonzero(episode.arrays['kinds']==kind)}
    obj=episode.model.body('object').id
    weld=episode.model.equality('transport_grasp').id
    times,errors,covariances,held=[],[],[],[]
    for u in episode.updates:
        stamp=round(u['simulation_time_s'],8)
        if stamp not in lookup or u.get('estimate_position') is None or u.get('estimate_covariance') is None:continue
        data=episode.restore(lookup[stamp])
        times.append(stamp);errors.append(np.array(u['estimate_position'])-data.xpos[obj])
        covariances.append(u['estimate_covariance']);held.append(bool(data.eq_active[weld]))
    return score_positions(times,np.asarray(errors).reshape(-1,3),np.asarray(covariances).reshape(-1,3,3),held,window)
