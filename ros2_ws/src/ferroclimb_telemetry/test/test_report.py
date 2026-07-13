from ferroclimb_telemetry.report import FEET, summarize, write_report
def row(t,phase="CLIMB",safety="NOMINAL",margin=.04,fault=""):
    return {"timestamp":t,"phase":phase,"safety":safety,"stability_margin":margin,"attached_feet":6,"fault":fault,**{f:.3 for f in FEET}}
def test_summary_uses_measured_values():
    report=summarize([row(0),row(1,"MISSION_COMPLETE",margin=.025)]);assert report["mission_result"]=="SUCCESS";assert report["minimum_stability_margin"]==.025
def test_write_report(tmp_path):
    report=write_report([row(0),row(1,"MISSION_COMPLETE")],tmp_path);assert (tmp_path/"telemetry.csv").exists();assert (tmp_path/"run_report.json").exists();assert report["duration"]==1
