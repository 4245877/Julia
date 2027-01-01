#pragma once
#include "../detailed_4a/poses.hpp"
#include <algorithm>

namespace detailed4a {
// Keep the two acceptance probes restricted to their original single grip.
inline BodyProfile isolatedProfile(const julia::model::ModelAsset& asset,HandGrip grip) {
    auto profile=detailed4ABodyProfile(asset);
    if (grip==HandGrip::Sphere) {
        profile.name+="/left-sphere";
        profile.leftCube.reset();
        std::erase_if(profile.effectors,[](const auto& e) { return e.id==EffectorId::LeftGrip; });
    } else {
        profile.name+="/left-cube";
        profile.leftSphere.reset();
        std::erase_if(profile.effectors,[](const auto& e) { return e.id==EffectorId::LeftSphereGrip; });
    }
    return profile;
}
}
