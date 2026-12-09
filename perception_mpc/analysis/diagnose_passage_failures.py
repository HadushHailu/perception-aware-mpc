"""Audit frozen solver outcomes; feasibility is not optimizer convergence."""
import argparse,json,hashlib
from collections import Counter
from pathlib import Path
from perception_mpc.paths import ROOT


def diagnose(source):
    manifest=json.loads((source/'manifest.json').read_text());tolerance=manifest['nmpc']['feasibility_tolerance'];groups=[]
    for method in manifest['settings']['methods']:
        failures=[];episodes=[]
        for path in sorted((source/'width_0.140').rglob('optimizer.json')):
            if path.parent.name!=method:continue
            rows=json.loads(path.read_text());bad=[r for r in rows if r.get('kind','optimizer')=='optimizer' and not r['accepted']]
            result=json.loads((path.parent/'result.json').read_text())
            episodes.append({'path':str(path.parent.relative_to(ROOT)),'rejections':len(bad),'collision_events':result['collision_events']})
            failures += [dict(path=str(path.relative_to(ROOT)),**r) for r in bad]
        groups.append({'method':method,'rejections':len(failures),
                       'recorded_feasible_rejections':sum(r['constraint_violation']<=tolerance for r in failures),
                       'status_counts':dict(Counter(str(r['status']) for r in failures)),
                       'episodes':episodes,'failures':failures})
    return {'source':str(source.relative_to(ROOT)),'source_manifest_sha256':hashlib.sha256((source/'manifest.json').read_bytes()).hexdigest(),
            'feasibility_tolerance':tolerance,'interpretation':'A status-9 candidate within tolerance is not proof of convergence or full-robot/continuous-time safety. Failed candidates were not saved, so retrospective feasibility cannot be revalidated.',
            'groups':groups}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--source',type=Path,default=ROOT/'outputs/runs/passage_width_v2');parser.add_argument('--output',type=Path,default=ROOT/'results/passage_failure_diagnostic_v1/report.json');args=parser.parse_args()
    if args.output.exists():raise RuntimeError('Preserve prior diagnostic; choose a new output')
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(diagnose(args.source),indent=2)+'\n')
