from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path


def _rows(root: Path, vehicle: str, scenario: str) -> list[dict[str, str]]:
    for path in root.rglob(f"*_{vehicle}_control.csv"):
        with path.open(newline="", encoding="utf-8") as stream:
            rows = [
                row for row in csv.DictReader(stream)
                if row.get("scenario_id") == scenario
                and row.get("phase") == "evaluate"
            ]
        if rows:
            return rows
    raise ValueError(f"No evaluate rows for {vehicle} {scenario}: {root}")


def _series(rows: list[dict[str, str]]) -> dict[str, list[float]]:
    def values(key: str) -> list[float]:
        return [float(row[key]) for row in rows]

    return {
        "time": values("phase_time_s"),
        "force": values("force_magnitude_n"),
        "error": [
            (float(row["velocity_error_body_x_m_s"]) ** 2
             + float(row["velocity_error_body_y_m_s"]) ** 2) ** 0.5
            for row in rows
        ],
    }


def write_plot(
    baseline_root: Path,
    pipeline_root: Path,
    report_path: Path,
    output_path: Path,
    scenario: str | None = None,
) -> tuple[str, str]:
    report = json.loads(report_path.read_text(encoding="utf-8"))
    cases = report["modes"]["MOVING"]["scenarios"]
    selected = (
        next(item for item in cases if item["scenario_id"] == scenario)
        if scenario else min(cases, key=lambda item: item["improvement_percent"])
    )
    scenario = str(selected["scenario_id"])
    vehicle = str(selected["vehicle"])
    data = {
        "scenario": scenario,
        "vehicle": vehicle,
        "improvement": selected["improvement_percent"],
        "baseline": _series(_rows(baseline_root, vehicle, scenario)),
        "pipeline": _series(_rows(pipeline_root, vehicle, scenario)),
    }
    payload = json.dumps(data, separators=(",", ":"))
    html = f"""<!doctype html>
<meta charset="utf-8">
<title>AEGIS response — {scenario}</title>
<style>
body {{ margin: 0; background: #111827; color: #e5e7eb; font: 16px sans-serif; }}
main {{ max-width: 1200px; margin: auto; padding: 20px; }}
canvas {{ width: 100%; height: 320px; background: #0b1020; margin: 10px 0; }}
.key span {{ margin-right: 24px; }}
</style>
<main>
<h2>AEGIS paired response — {scenario} / UAV {vehicle}</h2>
<p>Improvement: {float(selected['improvement_percent']):+.3f}%</p>
<div class="key"><span style="color:#f97316">Force</span>
<span style="color:#ef4444">Baseline error</span>
<span style="color:#22c55e">Pipeline error</span></div>
<canvas id="force" width="1200" height="320"></canvas>
<canvas id="error" width="1200" height="320"></canvas>
</main>
<script>
const d={payload};
function chart(id,title,series,yLabel) {{
  const c=document.getElementById(id), x=c.getContext('2d');
  const all=series.flatMap(s=>s.y);
  const xmax=Math.max(...d.baseline.time,...d.pipeline.time,1);
  const ymax=Math.max(...all,0.01)*1.1, L=70,R=20,T=35,B=45;
  x.strokeStyle='#475569'; x.fillStyle='#e5e7eb'; x.font='14px sans-serif';
  x.fillText(title,L,22); x.fillText('time (s)',c.width/2,c.height-8);
  x.fillText(yLabel,8,T+10); x.beginPath(); x.moveTo(L,T); x.lineTo(L,c.height-B);
  x.lineTo(c.width-R,c.height-B); x.stroke();
  for(let i=0;i<=5;i++) {{
    const yy=T+(c.height-T-B)*i/5, value=ymax*(1-i/5);
    x.fillText(value.toFixed(2),20,yy+5); x.strokeStyle='#1e293b';
    x.beginPath(); x.moveTo(L,yy); x.lineTo(c.width-R,yy); x.stroke();
  }}
  for(const s of series) {{
    x.strokeStyle=s.color; x.lineWidth=2; x.beginPath();
    s.y.forEach((v,i)=>{{
      const px=L+(c.width-L-R)*s.t[i]/xmax;
      const py=T+(c.height-T-B)*(1-v/ymax);
      i?x.lineTo(px,py):x.moveTo(px,py);
    }}); x.stroke();
  }}
}}
chart('force','Applied wind force',[{{t:d.baseline.time,y:d.baseline.force,color:'#f97316'}}],'N');
chart('error','Horizontal velocity-error response',[
  {{t:d.baseline.time,y:d.baseline.error,color:'#ef4444'}},
  {{t:d.pipeline.time,y:d.pipeline.error,color:'#22c55e'}}
],'m/s');
</script>
"""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(html, encoding="utf-8")
    return scenario, vehicle


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--pipeline", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scenario")
    args = parser.parse_args()
    scenario, vehicle = write_plot(
        args.baseline, args.pipeline, args.report, args.output, args.scenario,
    )
    print(f"RESPONSE_PLOT={args.output} scenario={scenario} vehicle={vehicle}")


if __name__ == "__main__":
    main()
