// CPU acceptance probe for the independent 2A asset. Deliberately outside desktop dispatch.
#include "julia/embodiment/BodyInstance.hpp"
#include "julia/model_import/ModelImporter.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>

using namespace julia;
using namespace julia::embodiment;
namespace fs = std::filesystem;
using J = JointId;
using E = EffectorId;
using V = glm::vec3;
using M = glm::mat4;

void checkReach(const std::shared_ptr<const model::ModelAsset>&, const BodyProfile&, const fs::path&,
                const std::function<void(const BodyInstance&, unsigned)>&);

namespace
{
    void require(bool ok, const std::string &message)
    {
        if (!ok) throw std::runtime_error(message);
    }

    std::uint32_t findNode(const model::ModelAsset &a, const std::string &name)
    {
        for (std::uint32_t i = 0; i < a.nodes().size(); ++i)
            if (a.nodes()[i].name == name) return i;
        throw std::runtime_error("Missing landmark " + name);
    }

    // Reuse the semantic chain, signs, limits and exact links of Original.
    // All pivots below are independent measurements, in resource metres.
    BodyProfile profile2A()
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

    void inspect(const model::ModelAsset &a, const BodyProfile &p)
    {
        std::size_t tris = 0, textured = 0;
        for (const auto &mesh : a.meshes())
        {
            tris += mesh.indices.size() / 3;
            if (mesh.material.diffuseTexture) ++textured;
        }
        std::cout << "fingerprint=" << bodyRigFingerprint(a) << " nodes=" << a.nodes().size()
                  << " palette=" << a.boneCount() << " triangles=" << tris << " textures=" << textured << "/"
                  << a.meshCount() << " clips=" << a.animations().size() << '\n';
        require(tris == 557338 && a.nodes().size() == 73 && a.meshCount() == 21 && textured == 21 &&
                    a.animations().empty() && a.boneCount() == 67,
                "Unexpected geometry, textures or bindings");
        const auto root = findNode(a, "Detailed.2A");
        const auto id = findNode(a, "Skeleton_4_rootJoint");
        require(a.nodes()[id].parent == root, "Unexpected skeleton root");
        std::size_t digits = 0, bones = 0;
        for (const auto &n : a.nodes())
        {
            if (n.name == "Display_Base") throw std::runtime_error("Stand exported");
            if (n.name.starts_with("c_") && !n.name.starts_with("c_tail")) ++digits;
            auto node = n.parent;
            while (node != animation::NoNode && node != id)
                node = a.nodes()[node].parent;
            if (node == id && n.name != "Head" && a.nodes()[n.parent].name != "Head") ++bones;
        }
        require(digits == 30 && bones == 60, "Unexpected armature");
        float pivotError = 0;
        for (const auto &j : p.joints)
        {
            const auto &n = a.nodes()[findNode(a, j.node.name)];
            pivotError = std::max(pivotError, glm::length(V(n.globalBindTransform[3] - j.frameInBodyBind[3])));
            require(a.nodes().at(n.parent).name == j.node.parentName, "Wrong link " + j.name);
        }
        std::cout << "rig=Detailed.2A bones=" << bones + 1 << " finger_bones=" << digits
                  << " pivot_max_mm=" << pivotError * 1000 << '\n';
        require(pivotError < .00002f, "Wrong pivots");
    }

    void step(BodyInstance &body)
    {
        body.step();
        for (const auto &r : body.results())
            require(r.status == BodyCommandStatus::Applied, "Command was not applied: " + r.reason);
    }

    // Re-evaluate the actual CPU palette on the imported triangles. The same
    // node deltas can also be inspected on the editable mesh in Blender.
    void capture(const fs::path &dir, const std::string &name, const BodyInstance &body, bool bodySpace = false)
    {
        const auto &a = body.asset();
        const auto &pose = body.snapshot().pose;
        const auto root = bodySpace ? M{1} : glm::translate(M{1}, body.snapshot().root.position);
        std::ofstream out(dir / (name + ".txt"));
        out << std::setprecision(10);
        for (std::size_t i = 0; i < a.nodes().size(); ++i)
        {
            const auto &n = a.nodes()[i];
            const auto m = root * pose.globals[i] * glm::inverse(n.globalBindTransform);
            out << n.name;
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    out << ' ' << m[c][r];
            out << '\n';
        }
        require(out.good(), "Cannot write " + name);
        std::size_t bad = 0, skipped = 0;
        float low[2]{1, 1}, maxBind = 0;
        for (const auto &mesh : a.meshes())
        {
            std::vector<V> deformed;
            deformed.reserve(mesh.vertices.size());
            for (const auto &v : mesh.vertices)
            {
                glm::vec4 q{0};
                for (int k = 0; k < 4; ++k)
                    if (v.boneIds[k] >= 0)
                        q += v.boneWeights[k] *
                             (pose.palette.at(static_cast<std::size_t>(v.boneIds[k])) * glm::vec4(v.position, 1));
                require(std::abs(q.w - 1) < 1e-5f && std::isfinite(glm::length(q)), "Invalid skin");
                V p = V(root * q) / q.w;
                deformed.push_back(p);
                maxBind = std::max(maxBind, glm::distance(v.position, p));
                if (v.position.y < .07f)
                {
                    const auto side = v.position.x > 0 ? 0 : 1;
                    low[side] = std::min(low[side], p.y);
                }
            }
            for (std::size_t k = 0; k < mesh.indices.size(); k += 3)
            {
                const auto i = mesh.indices[k], j = mesh.indices[k + 1], l = mesh.indices[k + 2];
                const auto area = [](V x, V y, V z) { return glm::length(glm::cross(x - y, z - y)); };
                const auto before =
                    area(mesh.vertices[i].position, mesh.vertices[j].position, mesh.vertices[l].position);
                if (before < 1.e-10f)
                {
                    ++skipped;
                    continue;
                }
                const auto after = area(deformed[i], deformed[j], deformed[l]);
                if (std::abs(after / before - 1) > .5f) ++bad;
            }
        }
        if (name == "bind")
        {
            std::cout << "bind_max_mm=" << 1000 * maxBind << " skipped=" << skipped << '\n';
            require(maxBind < .00002f, "Bind residual");
        }
        std::cout << name << " area50=" << bad << " sole_min_mm=" << low[0] * 1000 << ',' << low[1] * 1000 << '\n';
        require(low[0] > -.0005f && low[1] > -.0005f, "Floor penetration");
    }

    void direct(const fs::path &dir, BodyInstance &body, bool samples)
    {
        const auto &binding = body.control()->binding();
        const auto point = [&](J j) { return V(binding.jointFrame(j, body.snapshot().pose.globals)[3]); };
        const auto test = [&](const char *name, std::initializer_list<SetCoordinate> commands) {
            const auto apply = [&](float fraction, const std::string &label)
            {
                body.enqueue(ResetCoordinates{});
                for (auto c : commands)
                {
                    c.radians = glm::radians(c.radians * fraction);
                    body.enqueue(c);
                }
                step(body);
                capture(dir, label, body);
            };
            if (samples && commands.size())
                for (int percentage : {25, 50, 75})
                    apply(percentage * .01f, name + std::to_string(percentage));
            apply(1, name);
        };
        body.enqueue(SetDirectMode{true});
        test("bind", {});
        test("relaxed", {{J::LeftShoulder, 0, 3},
                         {J::RightShoulder, 0, 3},
                         {J::LeftShoulder, 1, -9},
                         {J::RightShoulder, 1, -9},
                         {J::LeftElbow, 0, 8},
                         {J::RightElbow, 0, 8}});
        test("look", {{J::Neck, 2, 14}, {J::Head, 2, 22}, {J::Head, 0, 10}, {J::Neck, 1, -7}});
        test("torso",
             {{J::Lumbar, 2, -8}, {J::Thorax, 2, -10}, {J::Chest, 2, -9}, {J::Chest, 0, 12}, {J::Lumbar, 1, 8}});
        test("forward", {{J::LeftShoulder, 0, 100},
                         {J::RightShoulder, 0, 100},
                         {J::LeftClavicle, 0, 12},
                         {J::RightClavicle, 0, 12}});
        require(point(J::LeftElbow).y > point(J::LeftShoulder).y && point(J::RightElbow).y > point(J::RightShoulder).y,
                "Forward elevation failed");
        test(
            "lateral",
            {{J::LeftShoulder, 1, 78}, {J::RightShoulder, 1, 78}, {J::LeftClavicle, 0, 14}, {J::RightClavicle, 0, 14}});
        require(point(J::LeftElbow).y > point(J::LeftShoulder).y && point(J::RightElbow).y > point(J::RightShoulder).y,
                "Lateral elevation failed");
        test("elbows", {{J::LeftElbow, 0, 85}, {J::RightElbow, 0, 85}});
        require(point(J::LeftWrist).z > .18f && point(J::RightWrist).z > .18f, "Elbow sign");
        test("extend", {{J::LeftElbow, 0, -5}, {J::RightElbow, 0, -5}});
        test("roll", {{J::LeftElbow, 1, 60}, {J::RightElbow, 1, -60}});
        const auto checkFixed = [&] {
            for (J j : {J::LeftWrist, J::RightWrist})
                require(glm::distance(point(j), V(binding.profile().joints[binding.jointIndex(j)].frameInBodyBind[3])) <
                            1.e-5f,
                        "Unexpected wrist pivot motion");
        };
        const auto checkRoll = [&](J id, float degrees, float flexion = 0.f) {
            for (const auto &f : binding.profile().followers)
            {
                if (f.joint != id) continue;
                const auto &j = binding.profile().joints[binding.jointIndex(id)];
                const auto verify = [&](const std::string &name, float fraction) {
                    const auto i = findNode(body.asset(), name);
                    const auto delta =
                        body.snapshot().pose.globals[i] * glm::inverse(body.asset().nodes()[i].globalBindTransform);
                    const auto start = glm::rotate(M{1}, glm::radians(flexion), j.coordinates.front().axis);
                    const auto axis = glm::mat3(j.frameInBodyBind) * j.coordinates.back().axis;
                    const auto expected = glm::rotate(start, glm::radians(fraction * degrees), axis);
                    for (int k = 0; k < 3; ++k)
                        require(glm::distance(V(delta[k]), V(expected[k])) < 1.e-4f, "Incorrect roll: " + name);
                };
                verify(j.node.name, 1);
                verify(f.node.name, .5f);
                return;
            }
            throw std::runtime_error("Missing twist follower");
        };
        checkFixed();
        checkRoll(J::LeftElbow, 60);
        checkRoll(J::RightElbow, -60);
        test("reverse", {{J::LeftElbow, 1, -60}, {J::RightElbow, 1, 60}});
        checkFixed();
        checkRoll(J::LeftElbow, -60);
        checkRoll(J::RightElbow, 60);
        test("upper", {{J::LeftShoulder, 2, 24}, {J::RightShoulder, 2, -24}});
        checkRoll(J::LeftShoulder, 24);
        checkRoll(J::RightShoulder, -24);
        test("wrist", {{J::LeftWrist, 0, 24}, {J::RightWrist, 0, -22}, {J::LeftWrist, 1, 12}, {J::RightWrist, 1, -12}});
        checkFixed();
        for (bool left : {true, false})
        {
            const auto leg = legJoints(left ? LegSide::Left : LegSide::Right);
            test(left ? "legL" : "legR",
                 {{leg[0], 0, 32}, {leg[0], 2, left ? 14.f : -14.f}, {leg[1], 0, 55}, {leg[2], 0, 14}});
            checkRoll(leg[0], left ? 14.f : -14.f, 32);
            require(point(leg[2]).y > .18f && point(leg[1]).z > .19f, "Knee/hip sign");
        }
        body.enqueue(ResetCoordinates{});
        step(body);
        body.enqueue(SetCoordinate{J::LeftShoulder, 0, glm::radians(106.f)});
        body.step();
        require(body.results().size() == 1 && body.results()[0].status == BodyCommandStatus::Rejected &&
                    body.control()->coordinate(J::LeftShoulder, 0) == 0,
                "Out-of-range command accepted");
        std::cout << "Rejected 106 deg shoulder command\n";
    }

    void stepPose(const fs::path &dir, BodyInstance &body, unsigned swing, float fraction, const char *name)
    {
        const auto &control = *body.control();
        const auto &b = control.binding();
        const auto contacts = calibrateSoleContacts(b);
        const V offset = fraction * V{swing ? .015f : -.015f, -.008f, 0};
        for (unsigned s = 0; s < 2; ++s)
        {
            const auto &c = contacts[s];
            const auto side = s ? LegSide::Right : LegSide::Left;
            const auto ids = legJoints(side);
            auto goal =
                b.effectorFrame(s ? E::RightSole : E::LeftSole, body.snapshot().pose.globals) * c.soleFromContact;
            if (s == swing) goal[3] += fraction * glm::vec4{0, .04f, .1f, 0};
            const auto result = solveLegPose(control, side, c, glm::translate(M{1}, offset), goal);
            std::cout << "foot " << s << " low=" << c.lowVertices
                      << " length_mm=" << 1000 * (c.sampledMax.z - c.sampledMin.z) << " step_IK=" << result.reason
                      << " err_mm=" << 1000 * result.positionError << " angle_deg=" << glm::degrees(result.angularError)
                      << '\n';
            require(result.success && c.sampledMax.z - c.sampledMin.z > .10f, "Step pose or support patch");
            std::size_t k = 0;
            for (J j : ids)
                for (std::size_t d = 0; d < b.profile().joints[b.jointIndex(j)].coordinates.size(); ++d)
                    body.enqueue(SetCoordinate{j, d, result.coordinates.at(k++)});
        }
        body.enqueue(SetRoot{{offset}});
        step(body);
        capture(dir, name, body);
        body.enqueue(ResetCoordinates{});
        body.enqueue(SetRoot{{}});
    }

    void legs(const fs::path &dir, BodyInstance &body, bool samples)
    {
        if (samples)
        {
            stepPose(dir, body, 1, .5f, "stepR50");
            step(body);
            stepPose(dir, body, 1, 1, "stepR");
            step(body);
            stepPose(dir, body, 0, .5f, "step50");
            step(body);
        }
        stepPose(dir, body, 0, 1, "step");
        body.enqueue(EnableSupport{});
        step(body);
        const auto settle = [&] {
            for (int t = 0; t < 2500; ++t)
            {
                step(body);
                const auto &o = body.snapshot().support;
                require(o.result != "PlanRejected" && o.phase != SupportPhase::Lost, o.reason);
                if (o.phase == SupportPhase::Holding && o.result == "Succeeded") return;
            }
            throw std::runtime_error("Support timeout");
        };
        body.enqueue(AlignSupport{});
        settle();
        for (float x : {.012f, -.012f})
        {
            body.enqueue(MoveSupportRoot{{x, -.006f, 0}});
            settle();
            require(std::abs(body.snapshot().root.position.x - x) < 1e-5f, "Root offset");
            capture(dir, x > 0 ? "shiftL" : "shiftR", body);
        }
    }

    void idle(const fs::path &dir, BodyInstance &body, bool samples)
    {
        body.enqueue(StartIdle{});
        float maxMm = 0, maxDeg = 0;
        for (unsigned t = 1; t <= 1200; ++t)
        {
            if (t == 401 || t == 801) body.enqueue(SetIdleStance{t == 401});
            step(body);
            const auto &s = body.snapshot();
            require(s.idle.phase != IdlePhase::Fault && s.support.kind == SupportKind::KinematicSupport,
                    "Idle failure");
            for (const auto &anchor : s.support.anchors)
            {
                maxMm = std::max(maxMm, 1000 * anchor.positionError);
                maxDeg = std::max(maxDeg, glm::degrees(anchor.angularError));
            }
            if (samples && ((t > 400 && t <= 544) || (t > 800 && t <= 944)) && t % 400 % 24 == 0)
                capture(dir, "tick" + std::to_string(t), body);
            if (t == 400 || t == 800 || t == 1200)
            {
                require(s.idle.phase == (t == 800 ? IdlePhase::Ready : IdlePhase::Idle), "Idle transition");
                capture(dir, t == 400 ? "idle" : t == 800 ? "ready" : "resumed", body);
            }
        }
        std::cout << "Idle/Ready/Idle 1200 ticks max_mm=" << maxMm << " max_deg=" << maxDeg << '\n';
        require(maxMm < .5f && maxDeg < .2f, "Support tolerance");
    }

    void reach(const fs::path &dir, BodyInstance &body)
    {
        body.enqueue(SetDirectMode{true});
        step(body);
        for (unsigned s = 0; s < 2; ++s)
        {
            ReachTarget target;
            target.arm = s ? ArmSide::Right : ArmSide::Left;
            target.effector = s ? E::RightWrist : E::LeftWrist;
            target.position = V{s ? -.24f : .24f, 1.12f, .29f};
            body.enqueue(StartReach{target});
            for (int t = 0; t < 1800; ++t)
            {
                step(body);
                if (body.snapshot().reaches[s].state == ReachState::Succeeded) break;
            }
            const auto &o = body.snapshot().reaches[s];
            std::cout << "Reach " << s << " " << reachReasonName(o.reason) << " err_mm=" << o.error * 1000 << '\n';
            require(o.state == ReachState::Succeeded && o.error <= target.tolerance, "Reach failure");
        }
        capture(dir, "reach", body);
    }
} // namespace

int main(int argc, char **argv)
try
{
    const bool samples = argc == 4 && std::string(argv[3]) == "--samples";
    const bool arms = (argc == 4 || argc == 5) && std::string(argv[3]) == "--reach";
    require(argc == 3 || samples || arms, "usage: julia_detailed_2a input.fbx output_dir [--samples|--reach [ticks.txt]]");
    const auto file = fs::canonical(argv[1]);
    const model_import::ModelImportOptions options{};
    std::cout << "file=" << file << " rebuildSmoothNormals=" << options.rebuildSmoothNormals
              << " omitPreparedGloves=" << options.omitPreparedGloves << '\n';
    auto asset = model_import::ModelImporter::loadFromFile(file, options);
    const auto p = profile2A();
    inspect(*asset, p);
    const BodyRigBinding binding(p, *asset);
    std::size_t dofs = 0;
    for (const auto &j : p.joints)
        dofs += j.coordinates.size();
    std::cout << "bound=" << binding.profile().name << " joints=" << p.joints.size() << " dofs=" << dofs
              << " followers=" << p.followers.size() << '\n';
    require(p.joints.size() == 20 && dofs == 46 && p.followers.size() == 6, "Unexpected profile");
    const fs::path dir = argv[2];
    fs::create_directories(dir);
    if (arms)
    {
        if (argc == 4) {
            checkReach(asset, p, dir, {});
            return 0;
        }
        std::ifstream input(argv[4]);
        std::set<std::pair<unsigned, unsigned>> requested;
        unsigned id, tick;
        while (input >> id) {
            require(bool(input >> tick), "Expected id tick");
            requested.emplace(id, tick);
        }
        require(input.eof() && !requested.empty(), "Invalid tick selection");
        // Same order as motion.csv. Keep the world target transform out of body-space views.
        std::ofstream fk(dir / "globals.f32", std::ios::binary);
        checkReach(asset, p, dir, [&](const BodyInstance& body, unsigned step) {
            const auto& g = body.snapshot().pose.globals;
            static_assert(sizeof(M) == 16 * sizeof(float));
            fk.write(reinterpret_cast<const char*>(g.data()), static_cast<std::streamsize>(g.size()*sizeof(M)));
            if (requested.erase({static_cast<unsigned>(body.id()), step}))
                capture(dir, "r" + std::to_string(body.id()) + "_" + std::to_string(step), body, true);
        });
        fk.close();
        require(fk.good() && requested.empty(), "Missing FK records");
        return 0;
    }
    BodyInstance trial{1, asset, &p, false};
    direct(dir, trial, samples);
    legs(dir, trial, samples);
    BodyInstance cycle{2, asset, &p, false};
    idle(dir, cycle, samples);
    BodyInstance wrists{3, asset, &p, false};
    reach(dir, wrists);
    return 0;
}
catch (const std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}
