"""Export portable plots from the completed exploratory mechanism audit."""
from pathlib import Path
import json,hashlib
P=Path(__file__).resolve().parent
A=P.parent/'outputs/covariance_motion_mechanism_audit_v1'
s=json.loads((A/'summary.json').read_text());t=json.loads((A/'timeseries.json').read_text())
d={'aggregated':s['aggregated'],'timeseries':t['S2'],'scope':s['scope'],
 'sources_sha256':{str((A/f).relative_to(P.parent)):hashlib.sha256((A/f).read_bytes()).hexdigest() for f in ['summary.json','timeseries.json','protocol.json','independent_checks.json']}}
(P/'motion_mechanism_data.json').write_text(json.dumps(d,separators=(',',':'))+'\n')
