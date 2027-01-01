#include "Detailed4A.hpp"
#include "julia/embodiment/LegSupport.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace julia::embodiment
{
    using J = JointId;
    using E = EffectorId;
    using V = glm::vec3;
    using M = glm::mat4;

    // Reuse the semantic chain, signs, limits and exact links of Original.
    // All pivots below are independent measurements, in resource metres.
    BodyProfile detailed2ABodyProfile()
    {
        BodyProfile p = raphtaliaBodyProfile();
        p.name = "Detailed_2A/experimental";
        p.rigFingerprint = 3095261024504795267ull; // Measured on two exports after hierarchy and pivot checks.
        p.bodyFromResource = M{1};
        p.supportsHandInteraction = false;
        p.effectors.clear();
        const auto joint = [&](J id) -> JointDefinition & {
            for (auto &j : p.joints)
                if (j.id == id) return j;
            throw std::logic_error("Missing Original joint");
        };
        const auto frame = [&](J id, V mm, V x = {1, 0, 0}, V y = {0, 1, 0}) {
            const M t{glm::vec4(x, 0), glm::vec4(y, 0), glm::vec4(glm::cross(x, y), 0), glm::vec4(mm * .001f, 1)};
            joint(id).frameInBodyBind = t;
            return t;
        };
        frame(J::Pelvis, {0, 852, 0});
        frame(J::Lumbar, {0, 984, 0});
        frame(J::Thorax, {0, 1094.639f, 0});
        frame(J::Chest, {0, 1211.597f, 0});
        frame(J::Neck, {0, 1345.597f, 2});
        frame(J::Head, {0, 1399.597f, 16});
        joint(J::Head).segmentEnd = {"Eye.L", "Head"};
        std::erase_if(p.followers, [](auto &f) { return f.joint == J::LeftKnee || f.joint == J::RightKnee; });
        for (auto &f : p.followers)
            if (f.joint == J::LeftElbow || f.joint == J::RightElbow) f.fraction = {1, .5f, 1};
        for (bool left : {true, false})
        {
            const float s = left ? 1.f : -1.f;
            const J sh = left ? J::LeftShoulder : J::RightShoulder, el = left ? J::LeftElbow : J::RightElbow,
                    wr = left ? J::LeftWrist : J::RightWrist;
            const V a{s * 110.459f, 1297.597f, 0}, b{s * 179.805f, 1096.201f, 0}, c{s * 241.525f, 916.953f, 23.277f};
            frame(left ? J::LeftClavicle : J::RightClavicle, {s * 25, 1309.597f, 19});
            frame(sh, a);
            auto &q = joint(sh).coordinates;
            q[2].axis = glm::normalize(b - a);
            q[0].upper = glm::radians(105.f);
            q[1].lower = glm::radians(-18.f);
            q[1].upper = glm::radians(85.f);
            const V distal = glm::normalize(c - b);
            frame(el, b, glm::normalize(glm::cross(b - a, c - b)), distal);
            joint(el).coordinates.push_back({"forearm_roll",
                                             "rotation around elbow-wrist axis",
                                             {0, 1, 0},
                                             glm::radians(-70.f),
                                             glm::radians(70.f)});
            // +Z is dorsal, +Y along the third metacarpal. Its radial side mirrors.
            const V dorsal = glm::normalize(V{s, 0, 0} - distal * glm::dot(distal, V{s, 0, 0}));
            auto palm = frame(wr, c, glm::cross(distal, dorsal), distal);
            auto &wrist = joint(wr);
            wrist.coordinates[0].positiveDirection = "fingers towards dorsal side";
            wrist.coordinates[1].axis = {0, 0, -s};
            const std::string side = left ? "Left" : "Right";
            p.effectors.push_back({left ? E::LeftWrist : E::RightWrist, side + "Wrist", wrist.node, palm});
            palm[3] += palm[1] * (left ? .04321f : .04347f);
            p.effectors.push_back({left ? E::LeftPalm : E::RightPalm, side + "Palm", wrist.node, palm});
            const auto leg = legJoints(left ? LegSide::Left : LegSide::Right);
            const V hip{s * 100.291f, 852, 0},
                knee = left ? V{108.206f, 473.112f, 39.274f} : V{-108.194f, 472.748f, 35.585f};
            const V ankle{s * 116, left ? 80.567f : 79.814f, -4};
            joint(leg[0]).coordinates[2].axis = glm::normalize(knee - hip);
            frame(leg[0], hip);
            frame(leg[1], knee, glm::normalize(glm::cross(knee - hip, ankle - knee)), glm::normalize(ankle - knee));
            const float yaw = glm::radians(s * 6);
            auto sole = frame(leg[2], ankle, {std::cos(yaw), 0, -std::sin(yaw)});
            sole[3].y = 0;
            p.effectors.push_back({left ? E::LeftSole : E::RightSole, side + "Sole", joint(leg[2]).node, sole});
        }
        return p;
    }

    namespace
    {
        // Both grips approach along the same palm axis. Cube faces have
        // an independent orientation relative to that approach.
        constexpr V cubeCenter{-.001889f,.086319f,-.047461f};

        // Preserve the fit's matrix operation order: 4B rotates the bind
        // frame itself, while 4V constructs a wrist-local grip first.
        M gripAt(M frame,V center)
        {
            const auto position=frame*glm::vec4(center,1);
            frame[0]=-frame[0];
            frame[2]=-frame[2];
            frame=glm::rotate(frame,glm::radians(-12.f),V{1,0,0});
            frame[3]=position;
            return frame;
        }
    }

    M detailed::wristFromCube()
    {
        auto cube=glm::translate(M{1},cubeCenter);
        cube=glm::rotate(cube,glm::radians(-9.679f),V{0,0,1});
        cube=glm::rotate(cube,glm::radians(-23.719f),V{0,1,0});
        return glm::rotate(cube,glm::radians(17.533f),V{1,0,0});
    }

    HandPose detailed::offsetPose(HandPose pose,const float (&degrees)[21])
    {
        // Per finger: MCP, spread, PIP, DIP. Thumb: palmar, radial, pronation, MCP, IP.
        const auto* value=degrees;
        const auto next=[&] { return glm::radians(*value++); };
        for (auto& f:pose.fingers) {
            f.mcpFlexion+=next(); f.mcpSpread+=next(); f.pipFlexion+=next(); f.dipFlexion+=next();
        }
        auto& t=pose.thumb;
        t.palmarAbduction+=next(); t.radialAbduction+=next(); t.pronation+=next();
        t.mcpFlexion+=next(); t.ipFlexion+=next();
        return pose;
    }

    BodyProfile detailed4ABodyProfile(const model::ModelAsset& asset)
    {
        constexpr std::uint64_t skin4A=921055911363628355ull;
        if (bodySkinFingerprint(asset)!=skin4A)
            throw std::invalid_argument("Detailed_4A requires the calibrated Detailed_4A.fbx skin");

        auto profile=detailed2ABodyProfile();
        const BodyRigBinding rig(profile,asset); // Exact rig check before looking up the hand.
        const HandLayer stock(rig);
        const auto& base=stock.anatomy(0);
        auto hand=std::make_shared<LeftHandCalibration>();
        hand->skinFingerprint=skin4A;
        hand->rest=detailed::offsetPose(base.bind,detailed::leftRest);
        hand->open=detailed::offsetPose(base.bind,detailed::leftOpen);
        // Pre-orient the thumb for a clear palmar approach.
        hand->open.thumb={glm::radians(30.f),glm::radians(11.f),glm::radians(8.f),
            base.bind.thumb.mcpFlexion-glm::radians(24.f),base.bind.thumb.ipFlexion-glm::radians(22.f)};
        const auto dir=[&](std::size_t j) {
            return glm::normalize(V{asset.nodes()[stock.joints()[j].node].globalBindTransform[1]});
        };
        hand->pip=base.flexion;
        for (std::size_t k:{2u,3u}) hand->pip[k]=glm::normalize(glm::cross(dir(k*3),dir(k*3+1)));
        const V volar=-.1f*base.radial+.4f*base.distal-.95f*base.palmar;
        hand->thumbMcp=glm::normalize(glm::cross(dir(13),volar));
        hand->thumbIp=glm::normalize(glm::cross(dir(14),volar));
        hand->thumbPad=glm::normalize(glm::cross(hand->thumbIp,dir(14)));

        auto sphere=std::make_shared<LeftSphereCalibration>();
        sphere->limit=detailed::offsetPose(base.bind,{
            15,2,62,38.5f, 6,7,55,33.5f, -26,18.1f,-18,-35.5f, 4,12,-22,-30,
            29.6f,13.1f,18,-17.4f,-19});
        auto cube=std::make_shared<LeftCubeCalibration>();
        cube->closed=detailed::offsetPose(base.bind,{
            12.868f,2.375f,57.466f,35.520f, 2.5f,5.5f,61.6f,31.966f,
            -27.239f,18.194f,-18.465f,-28.961f, 2.212f,10.743f,-22.170f,-30.169f,
            29.261f,12.782f,16.756f,-17.779f,-19.398f});
        const auto grip=gripAt(M{1},cubeCenter);
        cube->localGrip=rigidPose(glm::inverse(detailed::wristFromCube())*grip);

        profile.name="Detailed_4A";
        profile.leftHand=hand;
        profile.leftSphere=sphere;
        profile.leftCube=cube;
        const auto wrist=*std::ranges::find(profile.effectors,E::LeftWrist,&EffectorDefinition::id);
        profile.effectors.push_back({E::LeftSphereGrip,"LeftSphereGrip",wrist.node,
            gripAt(wrist.frameInBodyBind,detailed::sphereCenter)});
        profile.effectors.push_back({E::LeftGrip,"LeftGrip",wrist.node,wrist.frameInBodyBind*grip});
        return profile;
    }
}
