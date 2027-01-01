// Separate diagnostic target. Reuse the exact profile, step solver and CPU checks,
// leaving both the Release executable and its sources untouched.
#define main detailed2a_main
#include "../detailed_2a/check.cpp"
#undef main
#include <map>

namespace
{
    using Upper = std::vector<SetCoordinate>;
    using Feet = std::array<M, 2>;

    Upper readUpper(const BodyInstance &body)
    {
        const auto &control = *body.control();
        const auto &b = control.binding();
        Upper result;
        for (J j : {J::Chest, J::LeftClavicle, J::RightClavicle, J::LeftShoulder, J::RightShoulder,
                    J::LeftElbow, J::RightElbow, J::LeftWrist, J::RightWrist})
            for (size_t i = 0; i < b.profile().joints[b.jointIndex(j)].coordinates.size(); ++i)
                result.push_back({j, i, control.coordinate(j, i)});
        return result;
    }

    Feet soles(const BodyInstance &body, const std::array<SoleContact, 2> &contacts)
    {
        const auto &b = body.control()->binding();
        Feet feet;
        for (unsigned s = 0; s < 2; ++s)
            feet[s] = glm::translate(M{1}, body.snapshot().root.position) *
                      b.effectorFrame(s ? E::RightSole : E::LeftSole, body.snapshot().pose.globals) *
                      contacts[s].soleFromContact;
        return feet;
    }

    struct Drift
    {
        double mm = 0, deg = 0;
        void measure(const M &a, const M &b)
        {
            const float distance = glm::distance(V(a[3]), V(b[3]));
            const auto angle = glm::length(orientationResidual(glm::quat_cast(glm::mat3(a)),
                                                               glm::quat_cast(glm::mat3(b))));
            require(distance <= SupportPositionTolerance && angle <= SupportAngularTolerance, "Foot drift");
            mm = std::max(mm, 1000. * distance);
            deg = std::max(deg, glm::degrees(double(angle)));
        }
    };

    std::string label(const std::string &series, int i)
    {
        return series + (i < 10 ? "_0" : "_") + std::to_string(i);
    }
}

int main(int argc, char **argv)
try
{
    require(argc == 3, "motion input.fbx new_directory");
    const fs::path dir = argv[2];
    require(fs::create_directories(dir), "Use a new directory");
    const auto asset = model_import::ModelImporter::loadFromFile(fs::canonical(argv[1]), {});
    const auto profile = profile2A();
    inspect(*asset, profile);
    BodyInstance reference{1, asset, &profile, false};
    reference.enqueue(SetDirectMode{true});
    step(reference);
    const auto contacts = calibrateSoleContacts(reference.control()->binding());
    const Feet bind = soles(reference, contacts);
    const auto staticUpper = [&](Upper commands) {
        reference.enqueue(ResetCoordinates{});
        for (auto c : commands) {
            c.radians = glm::radians(c.radians);
            reference.enqueue(c);
        }
        step(reference);
        return readUpper(reference);
    };
    std::map<std::string, Upper> upper;
    upper["bind"] = staticUpper({});
    upper["relaxed"] = staticUpper({{J::LeftShoulder, 0, 3}, {J::RightShoulder, 0, 3},
                                    {J::LeftShoulder, 1, -9}, {J::RightShoulder, 1, -9},
                                    {J::LeftElbow, 0, 8}, {J::RightElbow, 0, 8}});
    upper["wrist"] = staticUpper({{J::LeftWrist, 0, 24}, {J::RightWrist, 0, -22},
                                  {J::LeftWrist, 1, 12}, {J::RightWrist, 1, -12}});
    checkReach(asset, profile, dir, [&](const BodyInstance &body, unsigned t) {
        const auto id = body.id();
        if (id == 29 || id == 66 || (id == 33 && t == 204) || (id == 68 && t == 0) ||
            (id == 74 && t == 210) || (id == 75 && t == 151))
            upper["r" + std::to_string(id) + "_" + std::to_string(t)] = readUpper(body);
    });
    std::ofstream index(dir / "index.csv");
    index << std::setprecision(9)
          << "name,series,frame,holdout,upper,lower,fraction,upper_fraction,fixed,drift_mm,drift_deg,root_x_mm,root_y_mm\n";
    int count = 0;
    const auto sample = [&](std::string series, int i, bool holdout, std::string top, std::string bottom,
                            float f, float arm) {
        const auto name = series == "mix" ? "mix_" + top + "_" + bottom : label(series, i);
        BodyInstance body{100 + BodyId(count++), asset, &profile, false};
        body.enqueue(SetDirectMode{true});
        for (auto c : upper.at(top)) {
            c.radians *= arm;
            body.enqueue(c);
        }
        const bool right = bottom == "legR" || bottom == "stepR";
        if (bottom == "legL" || bottom == "legR") {
            const auto leg = legJoints(right ? LegSide::Right : LegSide::Left);
            body.enqueue(SetCoordinate{leg[0], 0, glm::radians(f * 32)});
            body.enqueue(SetCoordinate{leg[0], 2, glm::radians(f * (right ? -14 : 14))});
            body.enqueue(SetCoordinate{leg[1], 0, glm::radians(f * 55)});
            body.enqueue(SetCoordinate{leg[2], 0, glm::radians(f * 14)});
        }
        step(body);
        if (bottom == "step" || bottom == "stepR")
            stepPose(dir, body, right, f, name.c_str());
        else
            capture(dir, name, body);
        for (auto c : upper.at(top))
            require(body.control()->coordinate(c.joint, c.coordinate) == c.radians * arm, "Arm changed");
        Drift drift;
        const auto feet = soles(body, contacts);
        for (unsigned s = 0; s < 2; ++s)
            if (!f || bottom == "bind" || s != unsigned(right)) drift.measure(bind[s], feet[s]);
        const auto root = body.snapshot().root.position;
        index << name << ',' << series << ',' << i << ',' << holdout << ',' << top << ',' << bottom << ','
              << f << ',' << arm << ',' << ((!f || bottom == "bind") ? "LR" : right ? "L" : "R") << ','
              << drift.mm << ',' << drift.deg << ',' << root.x * 1000 << ',' << root.y * 1000 << '\n';
    };
    for (auto top : {"bind", "relaxed", "wrist", "r29_91", "r33_204", "r66_164", "r68_0", "r74_210", "r75_151"})
        for (std::string bottom : {"bind", "legL", "legR", "step", "stepR"})
            sample("mix", count, false, top, bottom, bottom == "bind" ? 0.f : 1.f, 1);
    // The return samples are interleaved with the outgoing grid. No dynamics or
    // reaching under a moving root is implied by these kinematic composites.
    for (int i = 0; i <= 20; ++i) {
        const float f = i <= 10 ? i / 10.f : (20 - i) / 9.5f;
        for (auto bottom : {"legL", "legR", "step", "stepR"})
            sample(bottom, i, false, "bind", bottom, f, 1);
        sample("relax", i, false, "relaxed", "legR", f, .65f + .35f * f);
        sample("hand", i, true, "wrist", "legL", f, .5f + .5f * f);
        sample("arm29", i, true, "r29_" + std::to_string(45 + 5*i), "step", f, 1);
        sample("arm66", i, true, "r66_" + std::to_string(151 + i), "stepR", f, 1);
    }

    BodyInstance planted{500, asset, &profile, false};
    planted.enqueue(SetDirectMode{true});
    planted.enqueue(EnableSupport{});
    step(planted);
    planted.enqueue(AlignSupport{});
    const auto settled = [&]() {
        step(planted);
        const auto &o = planted.snapshot().support;
        require(o.result != "PlanRejected" && o.phase != SupportPhase::Lost, o.reason);
        return o.phase == SupportPhase::Holding && o.result == "Succeeded";
    };
    for (int t = 0; !settled(); ++t) require(t < 2500, "Alignment timeout");
    const auto &support = planted.snapshot().support;
    const Feet goal{support.anchors[0].desiredWorld, support.anchors[1].desiredWorld};
    Drift peak;
    int frame = 0;
    const auto measure = [&](bool save) {
        Drift drift;
        const auto feet = soles(planted, contacts);
        for (unsigned s = 0; s < 2; ++s) {
            require(support.anchors[s].bound && support.anchors[s].desiredWorld == goal[s], "Anchor changed");
            drift.measure(goal[s], feet[s]);
            peak.measure(goal[s], feet[s]);
        }
        if (!save) return;
        const auto name = label("shift", frame);
        capture(dir, name, planted);
        const auto root = planted.snapshot().root.position;
        index << name << ",shift," << frame << ",0,bind,shift," << root.x / .012f << ",1,LR," << drift.mm
              << ',' << drift.deg << ',' << root.x * 1000 << ',' << root.y * 1000 << '\n';
        ++frame;
    };
    measure(true);
    for (auto goalRoot : {V{.012f, -.006f, 0}, V{-.012f, -.006f, 0}, V{0}}) {
        planted.enqueue(MoveSupportRoot{goalRoot});
        for (int t = 0; ; ++t) {
            require(t < 2500, "Support timeout");
            const bool done = settled();
            const auto n = support.executedStates;
            // executedStates includes the initial sample at index 0 and two terminal holds.
            measure(n > 1 && n <= SupportMotionTicks+1 && (n-1) % 30 == 0);
            if (done) break;
        }
        require(glm::distance(planted.snapshot().root.position, goalRoot) < 1.e-5f, "Wrong root");
    }
    index.close();
    require(index.good() && frame == 37 && count == 213, "Missing samples");
    std::cout << "Total=" << count + frame << " planted_max_mm=" << peak.mm
              << " planted_max_deg=" << peak.deg << '\n';
    return 0;
}
catch (const std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}
