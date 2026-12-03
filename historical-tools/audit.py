"""Inspect historical code as data; never import or execute the patchers."""
from pathlib import Path
import ast
import hashlib
import json

ROOT = Path(__file__).resolve().parent
rows = json.loads((ROOT / 'manifest.json').read_text())
scripts = 0
for row in rows:
    path = ROOT / row['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['published_sha256'], row['path']
    if path.suffix == '.py':
        ast.parse(path.read_text(encoding='utf8'))
        scripts += 1
    elif path.suffix == '.json':
        json.loads(path.read_text(encoding='utf8'))
assert scripts == 19
print(json.dumps({'verified_files': len(rows), 'parsed_python_files': scripts,
                  'historical_scripts_executed': False}, indent=2))
