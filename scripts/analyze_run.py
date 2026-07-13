#!/usr/bin/env python3
from __future__ import annotations
import argparse, csv, json
from pathlib import Path
import matplotlib.pyplot as plt
FEET=("front_left","middle_left","rear_left","front_right","middle_right","rear_right")
def load(path):
    with path.open(encoding="utf-8") as f:return list(csv.DictReader(f))
def analyze(csv_path,out):
    rows=load(csv_path);out.mkdir(parents=True,exist_ok=True);t=[float(r["timestamp"]) for r in rows]
    fig,axes=plt.subplots(3,1,figsize=(11,9),sharex=True)
    axes[0].plot(t,[float(r["stability_margin"]) for r in rows],label="margin");axes[0].axhline(.025,color="red",ls="--",label="required");axes[0].set_ylabel("margin [m]");axes[0].legend()
    axes[1].step(t,[int(float(r["attached_feet"])) for r in rows],where="post");axes[1].set_ylabel("attached feet");axes[1].set_ylim(0,6.5)
    for foot in FEET:axes[2].plot(t,[float(r[foot]) for r in rows],label=foot)
    axes[2].set_ylabel("adhesion utilization");axes[2].set_xlabel("time [s]");axes[2].legend(ncol=3,fontsize=8);fig.tight_layout();fig.savefig(out/"stability_and_adhesion.png",dpi=150);plt.close(fig)
    if "estimation_error" in rows[0]:
        fig,ax=plt.subplots(figsize=(10,3));ax.plot(t,[float(r["estimation_error"]) for r in rows]);ax.set(xlabel="time [s]",ylabel="pose error [m]",title="State-estimation error");fig.tight_layout();fig.savefig(out/"estimation_error.png",dpi=150);plt.close(fig)
    phases=[]
    for r in rows:
        if not phases or phases[-1][1]!=r["phase"]:phases.append((float(r["timestamp"]),r["phase"]))
    (out/"events.json").write_text(json.dumps({"phase_events":[{"timestamp":t,"phase":p} for t,p in phases],"fault_events":[{"timestamp":float(r["timestamp"]),"fault":r["fault"]} for r in rows if r.get("fault")]},indent=2)+"\n",encoding="utf-8")
def main():
    p=argparse.ArgumentParser();p.add_argument("run",type=Path);p.add_argument("--output",type=Path);a=p.parse_args();csv_path=a.run/"telemetry.csv" if a.run.is_dir() else a.run;analyze(csv_path,a.output or csv_path.parent/"plots")
if __name__=="__main__":main()
