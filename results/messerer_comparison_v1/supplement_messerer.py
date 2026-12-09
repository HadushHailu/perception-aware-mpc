import json,shutil
from pathlib import Path
import numpy as np
archive=Path('results/messerer_comparison_v1');report=json.loads((archive/'report.json').read_text());summary=[]
for group in report['summary']:
 method=group['method'];records=[];failed=[]
 for p in (archive/'episodes').glob('seed_*/'+method+'/episode.json'):
  episode=json.loads(p.read_text());records+=episode['solves']
  failed += [s for s in episode['solves'] if not s['accepted']]
 times=[s['wall_time_s'] for s in records]
 summary.append({'method':method,'attempted_solves':len(times),'failed_solves':len(failed),
                 'mean_all_attempts_ms':float(np.mean(times)*1000),'p95_all_attempts_ms':float(np.quantile(times,.95)*1000),
                 'maximum_all_attempts_ms':float(max(times)*1000),'deadline_misses_300ms':sum(x>.3 for x in times),
                 'failed_return_statuses':[s['return_status'] for s in failed]})
(archive/'runtime_all_attempts.json').write_text(json.dumps(summary,indent=2)+'\n')
p=Path('docs/MESSERER_BENCHMARK_RESULTS.md');text=p.read_text();point='## Matched differences against the author output-feedback solver'
extra='''## Timing including failed attempts

The table above conditions runtime on completed episodes. The following pooled
solve timings include every attempted solve, including unsuccessful attempts;
this exposes the computational cost of failures. The command period is 300 ms.

| Method | Attempted solves | Mean (ms) | P95 (ms) | Deadline misses | Failed solves |
|---|---|---|---|---|---|
'''
for r in summary:
 extra+=f"| {r['method']} | {r['attempted_solves']} | {r['mean_all_attempts_ms']:.1f} | {r['p95_all_attempts_ms']:.1f} | {r['deadline_misses_300ms']} | {r['failed_solves']} |\n"
extra+='\nSee `runtime_all_attempts.json` for return statuses and maximum times.\n\n';text=text.replace(point,extra+point);p.write_text(text)
for source in ['/tmp/audit_messerer.py','/tmp/check_messerer_native.py','/tmp/supplement_messerer.py']:
 shutil.copy2(source,archive/Path(source).name)
print(json.dumps(summary,indent=2))
