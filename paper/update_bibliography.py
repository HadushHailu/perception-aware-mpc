"""Refresh the inline IEEE bibliography from references.bib without changing prose."""
from pathlib import Path
import re
import subprocess

root = Path(__file__).resolve().parent
source = root / 'main.tex'
text = source.read_text()
keys = []
for group in re.findall(r'\\cite(?:\[[^\]]*\])?\{([^}]+)\}', text):
    for key in group.split(','):
        if key not in keys:
            keys.append(key)
aux = '\\relax\n' + ''.join('\\citation{' + key + '}\n' for key in keys)
aux += '\\bibstyle{IEEEtran}\n\\bibdata{references}\n'
(root / 'bibliography.aux').write_text(aux)
subprocess.run(['bibtex', 'bibliography'], cwd=root, check=True)
bbl = (root / 'bibliography.bbl').read_text()
bbl = bbl[bbl.index(r'\begin{thebibliography}'):].strip()
updated, count = re.subn(r'\\begin\{thebibliography\}.*?\\end\{thebibliography\}',
                         lambda _: bbl, text, flags=re.S)
if count != 1:
    raise RuntimeError('Expected exactly one inline bibliography; source preserved.')
source.write_text(updated)
(root / 'build').mkdir(exist_ok=True)
for extension in ('aux', 'bbl', 'blg'):
    (root / f'bibliography.{extension}').replace(root / 'build' / f'bibliography.{extension}')
