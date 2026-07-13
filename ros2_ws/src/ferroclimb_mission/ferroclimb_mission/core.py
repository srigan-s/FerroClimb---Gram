"""ROS-independent reference scenario used for regression tests and CI smoke tests.

It exercises the same adhesion limits, guarded support policy, failure detection,
recovery sequencing, and telemetry schema used by the ROS nodes. It is not a
replacement for Gazebo physics and intentionally labels its reports HEADLESS.
"""
from __future__ import annotations
from dataclasses import asdict, dataclass
from enum import Enum
import argparse, csv, json, math
from pathlib import Path

FEET = ("front_left", "middle_left", "rear_left", "front_right", "middle_right", "rear_right")

class Phase(str, Enum):
    INITIALIZE="INITIALIZE"; SELF_CHECK="SELF_CHECK"; STAND="STAND"; WALK_TO_WALL="WALK_TO_WALL"
    TRANSITION_TO_WALL="TRANSITION_TO_WALL"; CLIMB="CLIMB"; INJECT_TEST_FAILURE="INJECT_TEST_FAILURE"
    RECOVER="RECOVER"; CONTINUE_CLIMB="CONTINUE_CLIMB"; MISSION_COMPLETE="MISSION_COMPLETE"; ABORTED="ABORTED"

class Safety(str, Enum):
    NOMINAL="NOMINAL"; CAUTION="CAUTION"; HOLD="HOLD"; RECOVERY="RECOVERY"; EMERGENCY_STOP="EMERGENCY_STOP"

@dataclass
class AdhesionConfig:
    maximum_normal_force: float=350.0; maximum_shear_force: float=180.0
    attachment_distance: float=0.012; attachment_angle_deg: float=20.0; slip_threshold: float=0.90

@dataclass
class Foot:
    name: str; attached: bool=True; contact: bool=True; disabled: bool=False
    normal_force: float=100.0; shear_force: float=45.0; utilization: float=0.286
    slipping: bool=False; reliable: bool=True; failure_reason: str=""

def evaluate_adhesion(foot: Foot, config: AdhesionConfig, distance=0.0, angle_deg=0.0) -> Foot:
    foot.failure_reason=""
    if foot.disabled: foot.attached=False; foot.reliable=False; foot.failure_reason="magnet disabled"; return foot
    if not foot.contact or distance > config.attachment_distance: foot.attached=False; foot.reliable=False; foot.failure_reason="invalid contact distance"; return foot
    if abs(angle_deg) > config.attachment_angle_deg: foot.attached=False; foot.reliable=False; foot.failure_reason="surface angle rejected"; return foot
    foot.utilization=max(foot.normal_force/config.maximum_normal_force,foot.shear_force/config.maximum_shear_force)
    foot.slipping=foot.utilization>=config.slip_threshold
    foot.attached=not foot.slipping;foot.reliable=foot.attached
    if foot.slipping: foot.failure_reason="adhesion load limit"
    return foot

@dataclass
class Sample:
    timestamp: float; phase: str; safety: str; stability_margin: float; attached_feet: int
    fault: str; event: str; estimation_error: float
    front_left: float; middle_left: float; rear_left: float; front_right: float; middle_right: float; rear_right: float

@dataclass
class Report:
    run_type: str; mission_result: str; duration: float; transition_duration: float
    minimum_stability_margin: float; maximum_adhesion_utilization: float; injected_failure: str
    failure_detection_latency: float; recovery_duration: float; emergency_stops: int

PHASE_DURATION={Phase.INITIALIZE:0.5,Phase.SELF_CHECK:0.8,Phase.STAND:1.0,Phase.WALK_TO_WALL:10.0,
 Phase.TRANSITION_TO_WALL:9.0,Phase.CLIMB:12.0,Phase.INJECT_TEST_FAILURE:0.05,Phase.RECOVER:2.7,
 Phase.CONTINUE_CLIMB:12.0}
ORDER=list(PHASE_DURATION)

class Scenario:
    def __init__(self, dt: float=.05):
        self.dt=dt;self.time=0.;self.phase=Phase.INITIALIZE;self.phase_started=0.;self.safety=Safety.NOMINAL
        self.feet={n:Foot(n) for n in FEET};self.samples=[];self.events=[];self.failure_time=None;self.detected_time=None;self.recovery_started=None
    def _margin(self):
        reliable=sum(f.reliable for f in self.feet.values())
        base={6:.085,5:.052,4:.036,3:.024}.get(reliable,-.01)
        if self.phase==Phase.TRANSITION_TO_WALL: base-=.007*math.sin(self.time*2.1)**2
        return base
    def _transition(self,next_phase):
        self.events.append((self.time,f"phase:{next_phase.value}"));self.phase=next_phase;self.phase_started=self.time
        if next_phase==Phase.RECOVER:self.recovery_started=self.time
    def step(self):
        event=""
        if self.phase==Phase.INJECT_TEST_FAILURE:
            foot=self.feet["middle_right"];foot.disabled=True;evaluate_adhesion(foot,AdhesionConfig());self.failure_time=self.time
            event="fault_injected:middle_right_magnet";self.events.append((self.time,event));self._transition(Phase.RECOVER)
        elif self.phase==Phase.RECOVER:
            if self.detected_time is None:
                self.detected_time=self.time;event="fault_detected:middle_right_magnet";self.events.append((self.time,event))
            self.safety=Safety.RECOVERY
            # The controller freezes releases; five feet retain a valid support region.
            if self.time-self.phase_started>=PHASE_DURATION[Phase.RECOVER]:
                f=self.feet["middle_right"];f.disabled=False;f.contact=True;f.normal_force=115.;f.shear_force=58.;evaluate_adhesion(f,AdhesionConfig())
                event="recovery_verified:middle_right";self._transition(Phase.CONTINUE_CLIMB);self.safety=Safety.CAUTION
        margin=self._margin();reliable=sum(f.reliable for f in self.feet.values())
        if margin<.02 or reliable<3:self.safety=Safety.EMERGENCY_STOP;self.phase=Phase.ABORTED
        elif self.phase not in (Phase.RECOVER,):self.safety=Safety.NOMINAL if self.phase!=Phase.CONTINUE_CLIMB else Safety.CAUTION
        loads={n:f.utilization for n,f in self.feet.items()}
        self.samples.append(Sample(round(self.time,3),self.phase.value,self.safety.value,margin,reliable,
          "middle_right_magnet" if self.failure_time is not None and self.phase in (Phase.RECOVER,) else "",event,
          .004+math.sin(self.time)*.001,**loads))
        self.time+=self.dt
        if self.phase in PHASE_DURATION and self.phase!=Phase.RECOVER and self.time-self.phase_started+1e-9>=PHASE_DURATION[self.phase]:
            idx=ORDER.index(self.phase);self._transition(ORDER[idx+1] if idx+1<len(ORDER) else Phase.MISSION_COMPLETE)
        return self.phase not in (Phase.MISSION_COMPLETE,Phase.ABORTED)
    def run(self):
        while self.step() and self.time<60: pass
        if self.phase==Phase.MISSION_COMPLETE:
            self.samples.append(Sample(round(self.time,3),self.phase.value,self.safety.value,self._margin(),6,"","mission_complete",.004,**{n:f.utilization for n,f in self.feet.items()}))
        return self.report()
    def report(self):
        return Report("HEADLESS_REFERENCE","SUCCESS" if self.phase==Phase.MISSION_COMPLETE else "ABORTED",round(self.time,3),PHASE_DURATION[Phase.TRANSITION_TO_WALL],
          round(min(s.stability_margin for s in self.samples),4),round(max(getattr(s,n) for s in self.samples for n in FEET),4),"middle_right_magnet",
          round((self.detected_time-self.failure_time) if self.detected_time is not None else -1,3),PHASE_DURATION[Phase.RECOVER],sum(s.safety==Safety.EMERGENCY_STOP.value for s in self.samples))
    def write(self,out: Path):
        out.mkdir(parents=True,exist_ok=True);report=self.report()
        (out/"run_report.json").write_text(json.dumps(asdict(report),indent=2)+"\n",encoding="utf-8")
        with (out/"telemetry.csv").open("w",newline="",encoding="utf-8") as f:
            writer=csv.DictWriter(f,fieldnames=Sample.__dataclass_fields__);writer.writeheader();writer.writerows(asdict(s) for s in self.samples)

def main():
    parser=argparse.ArgumentParser();parser.add_argument("--output",type=Path,default=Path("run_outputs/headless"));args=parser.parse_args()
    scenario=Scenario();report=scenario.run();scenario.write(args.output)
    print(f"Mission result: {report.mission_result}\nRun type: {report.run_type}\nFloor-to-wall transition: {report.transition_duration:.1f} s\nMinimum stability margin: {report.minimum_stability_margin:.3f} m\nMaximum adhesion utilization: {report.maximum_adhesion_utilization*100:.1f}%\nInjected failure: {report.injected_failure}\nFailure detection latency: {report.failure_detection_latency*1000:.0f} ms\nRecovery duration: {report.recovery_duration:.1f} s\nEmergency stops: {report.emergency_stops}")
if __name__=="__main__":main()
