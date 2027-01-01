#pragma once
#include "../../../libs/embodiment/src/Detailed4A.hpp"

// Experimental 2A wrist basis. Anatomical angles are offsets from each sculpted hand.
// Order in a row: MCP, spread, PIP, DIP. Thumb: palmar, radial, pronation, MCP, IP.
namespace detailed4a {
using namespace julia::embodiment;
enum Shape { Rest, Open, Partial, Oppose };
constexpr const char *names[]={"rest","open","partial","oppose"};
inline HandPose target(const HandLayer &layer, unsigned side, Shape shape, bool training=false) {
    constexpr float offsets[2][4][21]={
        {
            { 3, 3,24,12,   1, 1,27,15,  -26, 3,-7,-23,  5,-2,-23,-26,  13,19,-5, 3,2},
            {-6, 9,14, 8, -12, 3,16,10,  -42, 0,-22,-39, -15,-7,-40,-48, 13,30,-13,-6,-4},
            {20, 4,47,22,  16, 3,51,27,  -12, 5, 6,-17, 13, 0,-12,-19, 20,17,  0, 3,3},
            {23, 0,48,23,  17, 2,49,26,  -17, 5, 1,-19, 12, 0,-15,-20, 33,11, 17,-19,-18}
        },{
            {-5, 0,-4,-1,   -6, 0,-3,-2,  -6, 0,-3,-1,  -5, 0,-4,-1,  -4,11,-6, 4,3},
            {-20,4,-18,-6, -22,-1,-16,-7, -22,-5,-18,-2, -20,-8,-17,-3, 0,19,-10,-1,-1},
            { 9,-1, 7,3,    9, 0, 7,3,   9, 1, 7,3,   9, 1, 7,3,  2,18,1, 4,3},
            { 6,-1, 5,3,    9, 0, 7,3,   9, 1, 7,3,   9, 1, 7,3,  4, 7,18,-4,-5}
        }};
    const auto& bind=layer.anatomy(side).bind;
    // Keep revised left poses out of the earlier surface training set.
    if (side || training) return detailed::offsetPose(bind,offsets[side][shape]);
    if (shape==Rest) return detailed::offsetPose(bind,detailed::leftRest);
    if (shape==Open) return detailed::offsetPose(bind,detailed::leftOpen);
    constexpr float revised[2][21]={
        {20, 4,47,22,  16, 4,51,27,  -15,12, 3,-19, 12, 3,-14,-22, 20,17,  0, 3,3},
        {23, 1,48,23,  17, 3,49,26,  -20,12, 0,-21,  9, 3,-17,-24, 33,11, 17,-19,-18}
    };
    return detailed::offsetPose(bind,revised[shape-Partial]);
}

// Retain the HandLayer chain and CMC order. The thumbs
// are already turned across the palms in bind. Flex towards the volar surface.
inline void apply(const HandLayer &layer, const julia::model::ModelAsset &asset,
                  std::span<glm::mat4> locals, unsigned side, const HandPose &target, bool training=false) {
    auto pose=target;
    const auto &a=layer.anatomy(side);
    pose.thumb.mcpFlexion=a.bind.thumb.mcpFlexion;
    pose.thumb.ipFlexion=a.bind.thumb.ipFlexion;
    layer.applyPose(locals,side,pose);
    // The two curled ulnar fingers define their own PIP planes in 3B.
    // Projecting their extension on the MCP axis alone leaves a sideways hook.
    if(!side && !training) for(unsigned f:{2u,3u}) {
        const auto &j=layer.joints()[3*f+1];
        const auto direction=[&](unsigned k){
            return glm::normalize(glm::vec3(asset.nodes()[layer.joints()[3*f+k].node].globalBindTransform[1]));
        };
        const auto axis=glm::normalize(glm::cross(direction(0),direction(1)));
        const float angle=target.fingers[f].pipFlexion-a.bind.fingers[f].pipFlexion;
        locals[j.node]=j.before*glm::mat4_cast(glm::angleAxis(angle,glm::conjugate(j.frame)*axis))*j.after;
    }
    for(unsigned i:{13u,14u}){
        const auto &j=layer.joints()[side*15+i];
        const auto forward=glm::normalize(glm::vec3(asset.nodes()[j.node].globalBindTransform[1]));
        const auto pad=side? -.25f*a.radial+.65f*a.distal-.8f*a.palmar : -.1f*a.radial+.4f*a.distal-.95f*a.palmar;
        const float angle=i==13 ? target.thumb.mcpFlexion-a.bind.thumb.mcpFlexion
                                : target.thumb.ipFlexion-a.bind.thumb.ipFlexion;
        const auto local=glm::conjugate(j.frame)*glm::normalize(glm::cross(forward,pad));
        locals[j.node]=j.before*glm::mat4_cast(glm::angleAxis(angle,local))*j.after;
    }
}
}
