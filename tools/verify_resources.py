#!/usr/bin/env python3
import hashlib
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
for file,key in [('assets/manifest.json','assets'),('models/manifest.json','models')]:
    data=json.loads((ROOT/file).read_text())
    for name,item in data[key].items():
        p=Path(item['path'])
        if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=item['sha256']:
            raise SystemExit(f'FAIL {name}: missing or changed resource')
        print('PASS',name)
