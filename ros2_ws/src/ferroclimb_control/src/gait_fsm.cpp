#include "ferroclimb_control/gait_fsm.hpp"
#include <algorithm>
namespace ferroclimb_control {
void TransitionFsm::reset(){stage_=TransitionStage::APPROACH_WALL;}
bool TransitionFsm::update(const GuardInput&i){
 if(i.fault||i.elapsed>8.0){stage_=TransitionStage::FAILED;return false;}
 if(!i.stable||i.reliable_feet<3)return false;
 const bool verify=stage_==TransitionStage::VERIFY_FRONT_LEFT||stage_==TransitionStage::VERIFY_FRONT_RIGHT||stage_==TransitionStage::VERIFY_VERTICAL_SUPPORT;
 if(verify&&!i.expected_contact)return false;
 if(stage_!=TransitionStage::COMPLETE&&stage_!=TransitionStage::FAILED)stage_=static_cast<TransitionStage>(static_cast<int>(stage_)+1);
 return true;
}
double quinticBlend(double p){p=std::clamp(p,0.0,1.0);return p*p*p*(10.0+p*(-15.0+6.0*p));}
std::string TransitionFsm::name(TransitionStage s){static const char* names[]={"APPROACH_WALL","ALIGN_BODY","PLACE_FRONT_LEFT","VERIFY_FRONT_LEFT","PLACE_FRONT_RIGHT","VERIFY_FRONT_RIGHT","SHIFT_CENTER_OF_MASS","PLACE_MIDDLE_FEET","ROTATE_BODY","TRANSFER_SUPPORT","VERIFY_VERTICAL_SUPPORT","ENTER_CLIMB_MODE","COMPLETE","FAILED"};return names[static_cast<int>(s)];}
}  // namespace ferroclimb_control
