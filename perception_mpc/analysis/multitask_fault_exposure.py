"""Observed exposure from recorded command states and camera observations."""
import numpy as np


def exposure(episode):
    held = {}
    weld = episode.model.equality('transport_grasp').id
    command_kind = episode.metadata['sample_kinds']['command']
    for i in np.flatnonzero(episode.arrays['kinds'] == command_kind):
        held[round(float(episode.times[i]), 8)] = bool(episode.restore(int(i)).eq_active[weld])
    updates = episode.updates
    outage = [u for u in updates if 7.2-1e-8 <= u['simulation_time_s'] < 8.-1e-8]
    prior = [u for u in updates if 6.-1e-8 <= u['simulation_time_s'] < 7.2-1e-8
             and u['phase']=='lower' and held.get(round(u['simulation_time_s'],8),False) and any(o is not None for o in u['observations'])]
    clean = [not any(o is not None for o in u['observations']) and u['phase']=='lower' and held.get(round(u['simulation_time_s'],8),False) for u in outage]
    recovery = next((u['simulation_time_s'] for u in updates if u['simulation_time_s']>=8.-1e-8 and any(o is not None for o in u['observations'])),None)
    release = next((u['simulation_time_s'] for u in updates if not held.get(round(u['simulation_time_s'],8),True)),None)
    return dict(passed=bool(len(outage)==8 and all(clean) and len(prior)>=5 and recovery is not None),
                outage_ticks=len(outage), outage_ticks_lowering_held_without_observations=sum(clean),
                noisy_lowering_observed_ticks_before_outage=len(prior), first_observation_after_outage_s=recovery,
                release_time_s=release, outage_phases=[u['phase'] for u in outage],
                outage_commands_constant=bool(outage and all(np.array_equal(u['command'],outage[0]['command']) for u in outage)))
