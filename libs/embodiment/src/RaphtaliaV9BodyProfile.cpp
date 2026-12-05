#include "julia/embodiment/BodyProfile.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <cmath>

namespace julia::embodiment
{
    BodyProfile raphtaliaV9BodyProfile()
    {
        BodyProfile profile;
        profile.name = "Raphtalia_v9/body-v1";
        profile.rigFingerprint = 4881541294601946098ull;
        profile.supportsPlantedStance = true;

        // Assimp's Y-up resource has a height of 19.07 units above the shoes.
        // Use avatar metres and align body +X with the line between the hips.
        const glm::vec3 pelvis{.2f, 10.5f, .67f};
        const glm::vec3 leftHip{1.51f, 10.15f, 1.17f}, rightHip{-.655f, 10.16f, .395f};
        const auto across = leftHip - rightHip;
        profile.bodyFromResource =
            glm::scale(glm::mat4{1}, glm::vec3{1.65f / 19.07f}) *
            glm::rotate(glm::mat4{1}, std::atan2(across.z, across.x), glm::vec3{0, 1, 0}) *
            glm::translate(glm::mat4{1}, glm::vec3{-pelvis.x, 0, -pelvis.z});
        const auto frame = [&](glm::vec3 resource) {
            return glm::translate(glm::mat4{1}, glm::vec3{profile.bodyFromResource * glm::vec4{resource, 1}});
        };
        const auto direction = [&](glm::vec3 from, glm::vec3 to) {
            return glm::normalize(glm::mat3{profile.bodyFromResource} * (to - from));
        };
        const auto axes = [](glm::mat4 at, glm::vec3 x, glm::vec3 y) {
            at[0] = glm::vec4{x, 0};
            at[1] = glm::vec4{y, 0};
            at[2] = glm::vec4{glm::cross(x, y), 0};
            return at;
        };
        const auto dof = [](const char* name, glm::vec3 axis, float low, float high, const char* positive) {
            return JointCoordinate{name, positive, axis, glm::radians(low), glm::radians(high)};
        };
        const auto add = [&](JointId id, SegmentId segment, std::string name, NodeLink node,
            glm::mat4 bind, NodeLink end, std::vector<JointCoordinate> coordinates) {
            profile.joints.push_back({id, segment, std::move(name), std::move(node), bind,
                std::move(coordinates), std::move(end)});
        };
        const auto torso = [&](float flex, float bend, float yaw) {
            return std::vector<JointCoordinate>{
                dof("flexion", {1, 0, 0}, -flex, flex, "top towards body +Z"),
                dof("left_bend", {0, 0, -1}, -bend, bend, "top towards body +X"),
                dof("left_turn", {0, 1, 0}, -yaw, yaw, "front towards body +X")};
        };

        // Pivots are the authored joint heads. The control zero preserves the
        // asymmetric bind pose through BodyRigBinding's frame adapters.
        add(JointId::Pelvis, SegmentId::Pelvis, "Pelvis", {"pelvis", "root"}, frame(pelvis),
            {"spine", "pelvis"}, torso(15, 10, 15));
        add(JointId::Lumbar, SegmentId::Lumbar, "Lumbar", {"spine", "pelvis"}, frame({.11f, 12.85f, .97f}),
            {"chest", "spine"}, torso(15, 10, 15));
        add(JointId::Chest, SegmentId::Chest, "Chest", {"chest", "spine"}, frame({.11f, 14.3f, .82f}),
            {"neck", "chest"}, torso(15, 10, 15));
        add(JointId::Neck, SegmentId::Neck, "Neck", {"neck", "chest"}, frame({.13f, 15.74f, .06f}),
            {"head", "neck"}, torso(15, 15, 25));
        add(JointId::Head, SegmentId::Head, "Head", {"head", "neck"}, frame({.325f, 16.34f, .155f}),
            {"Eye.L", "Head"}, torso(20, 15, 35));

        const auto addArm = [&](bool left, glm::vec3 clavicle, glm::vec3 shoulder, glm::vec3 elbow,
            glm::vec3 wrist, glm::vec3 handTip) {
            const std::string label = left ? "Left" : "Right";
            const std::string suffix = left ? ".L" : ".R";
            const float side = left ? 1.0f : -1.0f;
            const NodeLink clavicleNode{"clavicle" + suffix, "chest"};
            const NodeLink shoulderNode{"upper_arm" + suffix, clavicleNode.name};
            const NodeLink elbowNode{"forearm" + suffix, shoulderNode.name};
            const NodeLink wristNode{"hand" + suffix, elbowNode.name};
            const auto upper = direction(shoulder, elbow);
            const auto forearm = direction(elbow, wrist);
            const auto distal = direction(wrist, handTip);
            const auto elbowFrame = axes(frame(elbow), glm::normalize(glm::cross(upper, forearm)), forearm);
            const auto wristFrame = axes(frame(wrist), glm::normalize(glm::cross(distal, glm::vec3{0, 1, 0})), distal);
            add(left ? JointId::LeftClavicle : JointId::RightClavicle,
                left ? SegmentId::LeftClavicle : SegmentId::RightClavicle, label + "Clavicle",
                clavicleNode, frame(clavicle), shoulderNode,
                {dof("elevation", {0, 0, side}, -10, 15, "shoulder moves up from bind")});
            add(left ? JointId::LeftShoulder : JointId::RightShoulder,
                left ? SegmentId::LeftUpperArm : SegmentId::RightUpperArm, label + "Shoulder",
                shoulderNode, frame(shoulder), elbowNode,
                {dof("flexion", {-1, 0, 0}, -20, 65, "positive flexion about body -X"),
                 dof("abduction", {0, 0, side}, -10, 45, "positive abduction about body Z"),
                 dof("axial_roll", upper, -30, 30, "right-hand rotation along upper arm")});
            add(left ? JointId::LeftElbow : JointId::RightElbow,
                left ? SegmentId::LeftForearm : SegmentId::RightForearm, label + "Elbow",
                elbowNode, elbowFrame, wristNode, {dof("flexion", {1, 0, 0}, -5, 100, "increases the authored bend")});
            add(left ? JointId::LeftWrist : JointId::RightWrist,
                left ? SegmentId::LeftHand : SegmentId::RightHand, label + "Wrist",
                wristNode, wristFrame, {},
                {dof("palm_flexion", {1, 0, 0}, -25, 30, "hand towards wrist-frame +Z"),
                 dof("radial_deviation", {0, 0, -side}, -15, 15, "deviation in the hand plane")});
            auto palmFrame = wristFrame;
            palmFrame[3] = frame(glm::mix(wrist, handTip, .55f))[3];
            auto gripFrame = palmFrame;
            gripFrame[3] += gripFrame[2] * .025f;
            profile.effectors.push_back({left ? EffectorId::LeftWrist : EffectorId::RightWrist,
                label + "Wrist", wristNode, wristFrame});
            profile.effectors.push_back({left ? EffectorId::LeftPalm : EffectorId::RightPalm,
                label + "Palm", wristNode, palmFrame});
            profile.effectors.push_back({left ? EffectorId::LeftGrip : EffectorId::RightGrip,
                label + "Grip", wristNode, gripFrame});
        };
        addArm(true, {.29f, 15.25f, .37f}, {1.06f, 14.65f, -.67f},
            {2.92f, 13.92f, -1.57f}, {5.24f, 13.96f, -2.26f}, {6.255f, 14.265f, -2.66f});
        addArm(false, {-.065f, 15.44f, .49f}, {-.85f, 15.47f, .89f},
            {-1.91f, 17.075f, 1.7f}, {-.2f, 17.375f, 2.045f}, {1.065f, 17.545f, 2.375f});

        const auto addLeg = [&](bool left, glm::vec3 hip, glm::vec3 knee, glm::vec3 ankle, glm::vec3 toe) {
            const std::string label = left ? "Left" : "Right";
            const std::string suffix = left ? ".L" : ".R";
            const float side = left ? 1.0f : -1.0f;
            const NodeLink hipNode{"thigh" + suffix, "pelvis"};
            const NodeLink kneeNode{"shin" + suffix, hipNode.name};
            const NodeLink ankleNode{"foot" + suffix, kneeNode.name};
            const auto thigh = direction(hip, knee);
            const auto shank = direction(knee, ankle);
            const auto kneeFrame = axes(frame(knee), glm::normalize(glm::cross(thigh, shank)), shank);
            auto forward = direction(ankle, toe);
            forward.y = 0;
            forward = glm::normalize(forward);
            const glm::vec3 up{0, 1, 0};
            const auto ankleFrame = axes(frame(ankle), glm::cross(up, forward), up);
            add(left ? JointId::LeftHip : JointId::RightHip,
                left ? SegmentId::LeftThigh : SegmentId::RightThigh, label + "Hip", hipNode, frame(hip), kneeNode,
                {dof("flexion", {-1, 0, 0}, -15, 50, "thigh towards body +Z"),
                 dof("abduction", {0, 0, side}, -10, 30, "thigh away from midline"),
                 dof("axial_roll", thigh, -20, 20, "right-hand rotation along thigh")});
            add(left ? JointId::LeftKnee : JointId::RightKnee,
                left ? SegmentId::LeftShank : SegmentId::RightShank, label + "Knee", kneeNode, kneeFrame, ankleNode,
                {dof("flexion", {1, 0, 0}, -5, 80, "increases the authored bend")});
            add(left ? JointId::LeftAnkle : JointId::RightAnkle,
                left ? SegmentId::LeftFoot : SegmentId::RightFoot, label + "Ankle", ankleNode, ankleFrame, {},
                {dof("dorsiflexion", {-1, 0, 0}, -20, 25, "toes rise from bind"),
                 dof("inversion", {0, 0, -side}, -10, 10, "inner sole edge rises")});
            // LegSupport derives the contact patch from the low vertices of each shoe.
            profile.effectors.push_back({left ? EffectorId::LeftSole : EffectorId::RightSole,
                label + "Sole", ankleNode, ankleFrame});
        };
        addLeg(true, leftHip, {1.94f, 6.185f, .585f}, {2.12f, 1.46f, .655f}, {2.095f, .355f, 2.01f});
        addLeg(false, rightHip, {-1.015f, 6.27f, -.31f}, {-2.475f, 1.635f, -1.57f}, {-3.07f, .32f, -.89f});
        return profile;
    }
}
