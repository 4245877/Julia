#pragma once
#include "julia/embodiment/HandInteraction.hpp"

// Also used by the isolated 4A, 4B and 4V measurement probes.
namespace julia::embodiment::detailed
{
    inline constexpr float leftRest[21]={
        7, 4,29,14,   5, 3,32,18,  -29,10,-13,-27,  1, 2,-28,-34,  14,20,-6, 0,0};
    inline constexpr float leftOpen[21]={
        -6, 9,14, 8, -12, 4,16,10,  -44, 9,-24,-40, -17,-1,-41,-49, 14,32,-9,-5,-3};
    HandPose offsetPose(HandPose pose,const float (&degrees)[21]);

    inline constexpr glm::vec3 sphereCenter{-.0021f,.08765f,-.04255f};
    glm::mat4 wristFromCube();
}
