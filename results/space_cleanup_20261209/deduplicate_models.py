"""Deduplicate byte-identical completed-episode models; preserve all paths."""
import hashlib,json,os,shutil,time
from pathlib import Path
root=Path(__file__).resolve().parents[2]
out=Path(__file__).resolve().parent
plan=json.loads((out/'model_dedup_plan.json').read_text())
def sha(path):
 h=hashlib.sha256()
 with path.open('rb') as stream:
  for block in iter(lambda:stream.read(4*1024*1024),b''):h.update(block)
 return h.hexdigest()
free_before=shutil.disk_usage(root).free
# Verify every candidate before changing any directory entry.
for group in plan:
 for name in group['files']:
  p=root/name
  if p.is_symlink() or not p.is_file() or sha(p)!=group['sha256']:
   raise ValueError('Model checksum mismatch: '+name)
  metadata=json.loads((p.parent/'recording.json').read_text())
  if metadata.get('status')=='in_progress' or metadata.get('model_sha256')!=group['sha256']:
   raise ValueError('Recording not frozen or hash differs: '+name)
print('All candidate bytes and completed-recording checksums verified.',flush=True)
records=[]
with (out/'dedup_actions.jsonl').open('x') as log:
 for group in plan:
  canonical=root/group['files'][0]
  for name in group['files'][1:]:
   target=root/name
   if os.path.samefile(canonical,target):continue
   old=target.stat()
   if old.st_dev!=canonical.stat().st_dev:raise ValueError('Cross-filesystem model')
   temporary=target.with_name(target.name+'.dedup-20261209')
   os.link(canonical,temporary)
   os.replace(temporary,target)
   if not os.path.samefile(canonical,target) or target.stat().st_size!=old.st_size:
    raise ValueError('Deduplication verification failed')
   action=dict(path=name,canonical=str(canonical.relative_to(root)),sha256=group['sha256'],size=old.st_size)
   log.write(json.dumps(action)+'\n');log.flush();records.append(action)
# Recheck one shared inode per group; each original path must resolve to it.
for group in plan:
 canonical=root/group['files'][0]
 if sha(canonical)!=group['sha256']:raise ValueError('Final shared model checksum mismatch')
 for name in group['files'][1:]:
  if not os.path.samefile(canonical,root/name):raise ValueError('Original model path missing')
free_after=shutil.disk_usage(root).free
summary=dict(status='verified',duplicate_paths_consolidated=len(records),free_before_bytes=free_before,
 free_after_bytes=free_after,net_space_reclaimed_bytes=free_after-free_before,
 unique_data_deleted=False,all_original_paths_preserved=True,
 method='Hard links between verified identical immutable completed-episode model files',
 scope='outputs and results model.mjb files only; recordings, logs, configurations and paper unchanged')
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2),flush=True)
