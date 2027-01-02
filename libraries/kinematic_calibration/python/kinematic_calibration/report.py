"""生成不需要网络或 Web 服务的单文件复核页。"""

import csv
import json
from pathlib import Path


def write_report(out, result):
    out = Path(out)
    with (out / 'residuals.csv').open(encoding='utf-8') as f:
        residuals = list(csv.DictReader(f))
    data = json.dumps({'fit': result, 'rows': residuals}, ensure_ascii=False, allow_nan=False).replace('<', r'\u003c')
    template = Path(__file__).with_name('report.html').read_text(encoding='utf-8')
    (out / 'index.html').write_text(template.replace('/*DATA*/', data), encoding='utf-8')
