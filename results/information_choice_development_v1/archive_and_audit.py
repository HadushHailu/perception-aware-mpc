import gzip,hashlib,json,shutil
from pathlib import Path
from perception_mpc.simulation.replay import RecordedEpisode
root=Path.cwd();raw=root/'outputs/runs/information_choice_development_v1';dest=root/'results/information_choice_development_v1';dest.mkdir(exist_ok=False)
assert json.loads((raw/'STATUS.json').read_text())['status']=='gates_passed'
artifacts=[]
for file in raw.rglob('*'):
 if not file.is_file():continue
 relative=file.relative_to(raw)
 if file.suffix in ['.mjb','.npz'] or file.name=='clearance.csv.gz':
  artifacts.append(dict(path=str(file.relative_to(root)),sha256=hashlib.sha256(file.read_bytes()).hexdigest(),bytes=file.stat().st_size));continue
 target=dest/relative;target.parent.mkdir(parents=True,exist_ok=True)
 if file.stat().st_size>300000:
  with gzip.open(str(target)+'.gz','wb') as stream:stream.write(file.read_bytes())
 else:shutil.copy2(file,target)
audits=[]
for file in raw.glob('gate/*/*/recording/recording.json'):
 audit=RecordedEpisode(file.parent).audit();assert audit['passed'];audits.append(dict(episode=str(file.parent.parent.relative_to(raw)),audit=audit))
(dest/'replay_audit.json').write_text(json.dumps(audits,indent=2)+'\n');(dest/'raw_artifacts.json').write_text(json.dumps(artifacts,indent=2)+'\n')
shutil.copy2('/tmp/information_choice_gate.log',dest/'execution.txt');shutil.copy2('/tmp/archive_information_gate.py',dest/'archive_and_audit.py')
(dest/'INTERPRETATION.md').write_text('Initial gate-only development run. All three retired-seed gates passed; no full tasks were run here. The subsequent full study is archived separately in information_choice_development_v2 and failed full-task admission.\n')
print('Gate replays',len(audits))
