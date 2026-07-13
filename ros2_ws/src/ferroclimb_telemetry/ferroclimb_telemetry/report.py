from __future__ import annotations
import csv, json
from pathlib import Path
FEET=("front_left","middle_left","rear_left","front_right","middle_right","rear_right")
def summarize(rows):
    if not rows:return {"mission_result":"NO_DATA"}
    phases={r["phase"]:float(r["timestamp"]) for r in rows};fault=next((r for r in rows if r.get("fault")),None);recovery=[r for r in rows if r["phase"]=="RECOVER"]
    return {"mission_result":"SUCCESS" if rows[-1]["phase"]=="MISSION_COMPLETE" else "INCOMPLETE","duration":float(rows[-1]["timestamp"])-float(rows[0]["timestamp"]),"minimum_stability_margin":min(float(r["stability_margin"]) for r in rows),"maximum_adhesion_utilization":max(float(r.get(f,0)) for r in rows for f in FEET),"injected_failure":fault.get("fault","") if fault else "","recovery_duration":float(recovery[-1]["timestamp"])-float(recovery[0]["timestamp"]) if len(recovery)>1 else 0.,"emergency_stops":sum(r["safety"]=="EMERGENCY_STOP" for r in rows),"phases_reached":sorted(phases)}
def write_report(rows,out):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    with (out/"telemetry.csv").open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
    report=summarize(rows);(out/"run_report.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8");return report
