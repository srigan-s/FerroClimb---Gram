#pragma once
#include <string>

namespace ferroclimb_control {
enum class GaitMode { STAND, TRIPOD, RIPPLE, APPROACH_WALL, TRANSITION, CLIMB, RECOVERY, CONTROLLED_STOP };
enum class TransitionStage { APPROACH_WALL, ALIGN_BODY, PLACE_FRONT_LEFT, VERIFY_FRONT_LEFT,
 PLACE_FRONT_RIGHT, VERIFY_FRONT_RIGHT, SHIFT_CENTER_OF_MASS, PLACE_MIDDLE_FEET, ROTATE_BODY,
 TRANSFER_SUPPORT, VERIFY_VERTICAL_SUPPORT, ENTER_CLIMB_MODE, COMPLETE, FAILED };
struct GuardInput { int reliable_feet{0}; bool stable{false}; bool expected_contact{false}; bool fault{false}; double elapsed{0.0}; };
class TransitionFsm {
 public: TransitionStage stage() const{return stage_;} void reset(); bool update(const GuardInput&in);
 static std::string name(TransitionStage stage);
 private: TransitionStage stage_{TransitionStage::APPROACH_WALL};
};
double quinticBlend(double phase);
}  // namespace ferroclimb_control
