"""Restore exact original run files into a new directory; no simulation rerun."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import shutil

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args()
root=Path(__file__).resolve().parent
output=args.output.resolve()
if output==root or root in output.parents:
    raise ValueError('Choose a new output directory outside the archive')
shutil.copytree(root,output)
for row in json.loads((root/'compression_manifest.json').read_text()):
    source=output/row['archive_path'];target=output/row['original_path']
    if hashlib.sha256(source.read_bytes()).hexdigest()!=row['compressed_sha256']:
        raise ValueError('Compressed checksum mismatch')
    data=gzip.decompress(source.read_bytes())
    if hashlib.sha256(data).hexdigest()!=row['original_sha256']:
        raise ValueError('Restored checksum mismatch')
    target.write_bytes(data);source.unlink()
print('Exact original run restored to',output)
