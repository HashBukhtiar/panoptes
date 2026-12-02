#include "kinematics/kinematics.hpp"

namespace kinematics {
std::optional<JointAngles> inverse_kinematics(const CameraOrientation& orientation) {
    // TODO: placeholder 1:1 mapping (yaw/pitch/roll <-> joints 0/1/2), replace with actual
    // kinematics for the joints we use
    return JointAngles{orientation.yaw, orientation.pitch, orientation.roll};
};

std::optional<CameraOrientation> forward_kinematics(const JointAngles& joint_angles) {
    // TODO: placeholder 1:1 mapping (yaw/pitch/roll <-> joints 0/1/2), replace with actual
    // kinematics for the joints we use
    return CameraOrientation{joint_angles[0], joint_angles[1], joint_angles[2]};
};
}  // namespace kinematics
