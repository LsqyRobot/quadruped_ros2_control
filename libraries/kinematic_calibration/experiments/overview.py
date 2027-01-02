"""由各次留出验证和控制器回放结果生成离线索引。"""

from html import escape


def write_overview(out, results, evaluation):
    cards = []
    metrics = evaluation['metrics']
    for robot, title in [('ur5', 'UR5'), ('irb120', 'ABB IRB 120')]:
        cases = [r for r in results if r['robot'] == robot]
        rows = []
        for task, label in [('urdf/measured_rms', '留出测量 RMSE'), ('urdf/holdout_rms', '新构型真值 RMSE'),
                            ('urdf/ik_rms', '逆解真值回放 RMSE'), ('dynamic/endpoint', 'OCS2 停稳终点')]:
            s = metrics[f'{robot}/{task}']
            before, after = s['median']
            cells = ''.join(f'<td>{1000*a:.3f} → <b>{1000*b:.4f}</b></td>' for a, b in zip(before, after))
            rows.append(f'<tr><td>{label}</td>{cells}<td>{s["improved"]}/{s["pairs"]}</td></tr>')
        links = []
        for case in cases:
            seed = case['seed']
            prefix = f'{robot}/{seed}'
            buttons = ''.join(f'<a href="{prefix}/{kind}/index.html">{title}</a>' for kind, title in
                              [('urdf', 'URDF · POE'), ('dh', '标准 DH'), ('mdh', 'Craig MDH')])
            links.append(f'<div class="links"><span>种子 {seed}</span>{buttons}<a href="{prefix}/summary.json">控制与回放</a></div>')
        cards.append(f"""<section><h2>{title}</h2><div class="wrap"><table>
        <thead><tr><th>名义 → 校正</th><th>位置 / mm</th><th>姿态 / mrad</th><th>达标对数</th></tr></thead>
        <tbody>{''.join(rows)}</tbody></table></div><h3>按种子查看三种模型的拟合</h3>{''.join(links)}</section>""")

    note = ('未达标 ' + escape(', '.join(evaluation['failures']))) if evaluation['failures'] else '全部对照通过'
    html = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>运动学标定 · 两款工业臂对照</title><style>
body{{max-width:1000px;margin:32px auto;padding:0 18px 40px;background:#f1f6f7;color:#142e37;font:15px/1.65 system-ui,"Microsoft YaHei",sans-serif}}
h1{{font-size:28px;margin:6px 0}}h2{{margin:0}}h3{{font-size:15px;margin:15px 0 6px}}p{{margin:5px 0;color:#496672}}
section{{background:white;padding:22px;border:1px solid #d6e2e6;border-radius:14px;margin:18px 0}}
.wrap{{overflow:auto}}table{{width:100%;text-align:right;border-collapse:collapse;white-space:nowrap;font-variant-numeric:tabular-nums}}
th,td{{padding:6px 10px;border-bottom:1px solid #dce7eb}}th{{color:#486572;font-weight:500}}th:first-child,td:first-child{{text-align:left}}
.links{{display:flex;align-items:center;gap:8px 22px;flex-wrap:wrap;border-top:1px solid #e4ebed;padding:6px 0}}
a,b{{color:#08796d}}a{{text-underline-offset:4px}}span{{color:#496672}}small{{font-size:13px}}@media(max-width:600px){{section{{padding:12px}}}}
</style>
<b>固定基座 · 仿真验证　/　{note}</b><h1>工具、关节零偏与杆长标定</h1>
<p>表内为配对中位数，使用 URDF 空间旋量模型。每组对照共用相同的误差、构型和目标。
位置和姿态误差同时降低至少 80% 计为达标。模型明细可切换误差图和查看估计值。</p>
{''.join(cards)}
<p>每组使用 120 条训练测量和 40 条带噪留出测量，另取 48 个无噪声新构型及 6 个逆解目标。
OCS2 在同一 MuJoCo 模型中跟踪 TCP 目标，以停稳时的误差计分。工具为测量坐标系，未模拟负载与柔性。</p>
<p><a href="pairs.json">各建模方式的全部统计</a>　<small>这些数据来自仿真，不代表真机精度。</small></p></html>"""
    (out / 'index.html').write_text(html, encoding='utf-8')
