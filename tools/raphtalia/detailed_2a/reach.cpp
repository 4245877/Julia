// Reach round trips on the same imported asset and profile as the CPU skinning probe.
#include "julia/embodiment/BodyInstance.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace julia;
using namespace julia::embodiment;

namespace
{
    using J = JointId;
    using E = EffectorId;
    using V = glm::vec3;
    using M = glm::mat4;
    enum class Trial { Hold, Move, Turn, Return, Shift, Far, Cancel, Retarget, Checked, Plan, Detour, Mixed, ShiftPlan, Deferred, Replan };

    void tick(BodyInstance& body)
    {
        const auto count = body.pendingCommands();
        body.step();
        if (body.results().size() != count) throw std::runtime_error("Missing command result");
        for (const auto& result : body.results())
            if (result.status != BodyCommandStatus::Applied) throw std::runtime_error(result.reason);
    }

    bool probe(BodyInstance& body, bool left, bool palm, bool worldSpace, Trial trial, float degrees,
               std::ostream& out, std::ostream& motion, const std::function<void(const BodyInstance&, unsigned)>& observe)
    {
        const auto side = left ? 0u : 1u;
        const J shoulder = left ? J::LeftShoulder : J::RightShoulder, elbow = left ? J::LeftElbow : J::RightElbow,
                wrist = left ? J::LeftWrist : J::RightWrist;
        ReachTarget t;
        t.arm = left ? ArmSide::Left : ArmSide::Right;
        t.effector = palm ? (left ? E::LeftPalm : E::RightPalm) : (left ? E::LeftWrist : E::RightWrist);
        const bool shift = trial == Trial::Shift || trial == Trial::ShiftPlan;
        t.task = trial == Trial::Hold || shift ? ReachTask::PositionOnly : ReachTask::PositionAndOrientation;
        t.space = worldSpace ? TargetSpace::World : TargetSpace::Body;
        const auto& c = *body.control();
        const auto& b = c.binding();
        const auto frame = [&] { return b.effectorFrame(t.effector, body.snapshot().pose.globals); };
        const auto pivot = [&] { return V(b.jointFrame(elbow, body.snapshot().pose.globals)[3]); };
        const auto angles = [&] {
            return ArmCoordinates{c.coordinate(shoulder,0),c.coordinate(shoulder,1),c.coordinate(shoulder,2),
                                  c.coordinate(elbow,0),c.coordinate(wrist,0),c.coordinate(wrist,1),c.coordinate(elbow,1)};
        };
        const auto set = [&](J j, unsigned k, float angle) { body.enqueue(SetCoordinate{j, k, glm::radians(angle)}); };
        body.enqueue(SetDirectMode{true});
        if (worldSpace) body.enqueue(SetRoot{{{.5f,.15f,-.4f},glm::angleAxis(.73f,glm::normalize(V{.1f,1,.2f}))}});
        set(elbow, 0, 45);
        set(elbow, 1, degrees);
        if (trial == Trial::Hold) set(wrist, 0, 20);
        if (trial == Trial::Detour) set(wrist, 0, 28);
        if (trial == Trial::Return || shift || trial == Trial::Mixed) {
            set(shoulder, 0, 23); set(shoulder, 1, 12); set(shoulder, 2, -8);
            set(wrist, 0, -16); set(wrist, 1, 9);
        }
        if (trial == Trial::Mixed) {
            set(J::Chest, 2, -8);
            set(left ? J::LeftClavicle : J::RightClavicle, 0, 7);
        }
        tick(body);
        const auto root = body.snapshot().root;
        const M toSpace = worldSpace ? glm::translate(M{1}, root.position)*glm::mat4_cast(root.rotation) : M{1};
        const auto target = [&] {
            const M f = toSpace * frame();
            t.position = V(f[3]);
            t.orientation = glm::quat_cast(glm::mat3(f));
        };
        target();
        if (trial == Trial::Move) set(elbow, 0, 30);
        else if (shift) set(elbow, 0, 62);
        else if (trial == Trial::Mixed) {
            set(shoulder, 0, 5); set(shoulder, 1, 4); set(shoulder, 2, 5);
            set(elbow, 0, 70); set(elbow, 1, 0); set(wrist, 0, 4); set(wrist, 1, -3);
        }
        else if (trial == Trial::Return) set(elbow, 1, -degrees);
        else if (trial == Trial::Far) t.position.y += 2;
        else if (trial != Trial::Hold) set(elbow, 1, 0);
        const bool retarget = trial == Trial::Retarget || trial == Trial::Deferred || trial == Trial::Replan;
        const bool checked = trial == Trial::Checked || trial == Trial::Plan || trial == Trial::Detour ||
                             trial == Trial::ShiftPlan || trial == Trial::Deferred || trial == Trial::Replan;
        if (checked && trial != Trial::Detour)
            body.enqueue(SetCollisionScene{std::make_shared<world::CollisionScene>(1, std::vector<world::SceneObject>{}), {}});
        if (trial == Trial::Detour) {
            // Sphere just outside the hand axis at a quarter of the roll sweep.
            // Endpoints AND midpoint are clear. Subdivision must see the collision.
            set(elbow, 1, -degrees/2);
            tick(body);
            const auto hand = bodyColliders(b, body.snapshot().pose.globals, M{1})[side*3+2].capsule;
            const auto axis = glm::normalize(glm::dvec3{V(b.jointFrame(wrist, body.snapshot().pose.globals)[3])-pivot()});
            const auto delta = hand.b-hand.a;
            world::SceneObject obstacle;
            obstacle.id = 10;
            obstacle.shape = world::Sphere{.004};
            obstacle.position = hand.b + .028*glm::normalize(delta-axis*glm::dot(delta,axis));
            const auto scene = std::make_shared<world::CollisionScene>(1, std::vector{obstacle});
            ArmCoordinates a{0,0,0,glm::radians(45.f),glm::radians(28.f),0,-glm::radians(degrees)}, end=a, mid=a;
            end[ForearmRollSlot]=glm::radians(degrees);
            mid[ForearmRollSlot]=0;
            for (const auto& q : {a,mid,end})
                if (checkArmPath(c,side,std::span{&q,1},M{1},*scene,{}).status != PathStatus::Clear)
                    throw std::runtime_error("Expected clear sweep sample");
            const auto sweep = checkArmPath(c,side,std::array{a,end},M{1},*scene,{});
            if (sweep.status != PathStatus::Blocked || sweep.object != obstacle.id || sweep.bodyForm != side*3+3)
                throw std::runtime_error("Missed roll sweep");
            set(elbow, 1, -degrees);
            body.enqueue(SetCollisionScene{scene,{}});
            tick(body);
            const auto before = body.snapshot().coordinates;
            body.enqueue(StartReach{t});
            body.step();
            if (body.results().at(0).status != BodyCommandStatus::Rejected || body.snapshot().coordinates != before ||
                body.snapshot().pathCheck.status != PathStatus::Blocked) throw std::runtime_error("Unsafe direct reach");
        }
        if (checked && trial != Trial::Checked && trial != Trial::Deferred) t.strategy = MovementStrategy::AllowDetour;
        if (trial == Trial::Plan) {
            t.selection = RouteSelection::Ranked;
            t.detour.maxConfigurations = 2;
            t.detour.maxCandidates = 2;
        }
        tick(body);
        const auto original = t;
        if (retarget) target(); // Return to the starting frame while moving.
        const V start = V(frame()[3]), initialElbow = pivot();
        const auto initialRoll = c.coordinate(elbow, 1);
        const auto action = body.enqueue(StartReach{original}).id;
        const auto& o = body.snapshot().reaches[side];
        double speed = 0, acceleration = 0, jerk = 0;
        float drift = 0, elbowTravel = 0, prediction = 0, rollChange = 0;
        ArmValues<double> lastV{}, lastA{};
        bool ok = true, waypoint = false;
        const auto record = [&](unsigned step) {
            motion << body.id() << ',' << step << ',' << glm::degrees(c.coordinate(J::Chest,2)) << ','
                   << glm::degrees(c.coordinate(left ? J::LeftClavicle : J::RightClavicle,0));
            for (const auto q : angles()) motion << ',' << glm::degrees(q);
            motion << '\n';
            if (observe) observe(body, step);
        };
        record(0);
        unsigned steps = 0;
        for (; steps < 1800; ++steps) {
            if (steps == 50 && trial == Trial::Cancel) body.enqueue(CancelReach{t.arm, action});
            if (steps == 50 && retarget) body.enqueue(RetargetReach{action, t});
            tick(body);
            if (steps == 50 && retarget && checked) ok &= o.replanningDeferred;
            record(steps+1);
            if (o.route.segmentCount == 2 && angles() == o.route.waypoint) waypoint = true;
            std::size_t i = 0;
            for (J id : {shoulder, elbow, wrist}) {
                const auto j = b.jointIndex(id);
                const auto& limits = b.profile().joints[j].coordinates;
                for (std::size_t k = 0; k < limits.size(); ++k, ++i) {
                    const double q = c.coordinate(id,k);
                    const double v = (q-body.previousSnapshot().coordinates[j][static_cast<int>(k)])/runtime::BodyStepSeconds;
                    ok &= q >= limits[k].lower && q <= limits[k].upper;
                    speed = std::max(speed, std::abs(v));
                    const double a = (v-lastV.at(i))/runtime::BodyStepSeconds;
                    acceleration = std::max(acceleration, std::abs(a));
                    jerk = std::max(jerk, std::abs(a-lastA[i])/runtime::BodyStepSeconds);
                    lastV[i] = v;
                    lastA[i] = a;
                }
            }
            const V real(frame()[3]);
            drift = std::max(drift, glm::distance(start, real));
            elbowTravel = std::max(elbowTravel, glm::distance(initialElbow, pivot()));
            rollChange = std::max(rollChange, std::abs(initialRoll-c.coordinate(elbow,1)));
            if (trial == Trial::Turn || trial == Trial::Return) {
                const auto previous = body.previousSnapshot().coordinates[b.jointIndex(elbow)].y;
                ok &= (c.coordinate(elbow,1)-previous)*degrees >= 0;
            }
            if (o.state == ReachState::Moving)
                prediction = std::max(prediction, glm::distance(real, o.referenceBody));
            if (o.state != ReachState::Moving && o.state != ReachState::Planning && o.state != ReachState::Settling) break;
        }
        const M actual = toSpace * frame();
        const float error = glm::distance(t.position, V(actual[3]));
        const double angle = glm::length(orientationResidual(t.orientation, glm::quat_cast(glm::mat3(actual))));
        ok &= speed <= t.maxSpeed && acceleration <= t.maxAcceleration && prediction < 1e-5f && o.action == action;
        if (trial == Trial::Far) ok &= o.state == ReachState::Failed && o.reason == ReachReason::GeometricRange && error > t.tolerance;
        else if (trial == Trial::Cancel) ok &= o.state == ReachState::Cancelled && o.reason == ReachReason::UserCancelled;
        else ok &= o.state == ReachState::Succeeded && error <= t.tolerance &&
                   (t.task == ReachTask::PositionOnly || angle <= t.angularTolerance);
        if (trial == Trial::Hold) ok &= drift < 1e-6f && speed == 0;
        if (trial == Trial::Turn || trial == Trial::Return)
            ok &= elbowTravel < .001f && std::abs(c.coordinate(elbow,1)-glm::radians(degrees)) < t.angularTolerance;
        if (retarget) ok &= rollChange > .01f && !o.replanningDeferred;
        if (t.task == ReachTask::PositionOnly) ok &= rollChange == 0;
        if (checked) ok &= o.collisionChecked && body.snapshot().pathCheck.status == PathStatus::Clear;
        if (t.strategy == MovementStrategy::AllowDetour)
            ok &= o.route.segmentCount && o.route.finalCoordinates == angles();
        if (trial == Trial::Detour)
            ok &= waypoint && o.route.segmentCount == 2 && o.route.directCheck.status == PathStatus::Blocked &&
                  o.route.segmentChecks[0].status == PathStatus::Clear && o.route.segmentChecks[1].status == PathStatus::Clear;
        constexpr const char* names[]{"hold","move","turn","return","shift","far","cancel","retarget",
                                      "checked","plan","detour","mixed","shiftPlan","deferred","replan"};
        out << names[static_cast<int>(trial)] << ',' << (left ? "L" : "R") << ',' << (palm ? "palm" : "wrist")
            << ',' << (worldSpace ? "world" : "body") << ',' << degrees << ',' << reachStateName(o.state)
            << ',' << reachReasonName(o.reason) << ',' << steps+1 << ',' << drift*1000 << ',' << error*1000
            << ',' << glm::degrees(angle) << ',' << glm::degrees(initialRoll) << ',' << glm::degrees(c.coordinate(elbow,1))
            << ',' << glm::degrees(c.coordinate(elbow,0)) << ',' << elbowTravel*1000 << ',' << prediction*1000
            << ',' << speed << ',' << acceleration << ',' << o.route.segmentCount << ',' << o.route.selectedConfiguration
            << ',' << o.route.selectedCandidate << ',' << jerk << ',' << body.id() << ',' << ok << '\n';
        return ok;
    }
}

void checkReach(const std::shared_ptr<const model::ModelAsset>& asset, const BodyProfile& profile,
                const std::filesystem::path& dir, const std::function<void(const BodyInstance&, unsigned)>& observe)
{
    std::ofstream out(dir / "reach.csv"), motion(dir / "motion.csv");
    motion << std::setprecision(9) << "id,tick,chest2,clavicle0,shoulder0,shoulder1,shoulder2,flexion,wrist0,wrist1,roll\n";
    out << std::setprecision(8) << "case,side,effector,space,deg,state,reason,ticks,peak_mm,end_mm,end_deg,"
           "roll_start,roll_end,flex_end,elbow_peak_mm,reference_mm,speed,acceleration,segments,configuration,candidate,jerk,id,ok\n";
    unsigned failed = 0, total = 0;
    for (bool left : {true,false}) {
        const auto run = [&](Trial trial, float roll, bool palm = true, bool worldSpace = false) {
            BodyInstance body{++total, asset, &profile, false};
            try {
                if (!probe(body, left, palm, worldSpace, trial, roll, out, motion, observe)) ++failed;
            } catch (const std::exception& e) {
                std::cerr << "Trial " << total << " failed: " << e.what() << '\n';
                ++failed;
            }
        };
        for (float roll : {0.f,60.f,-60.f,25.f,-35.f})
            for (auto trial : {Trial::Hold, Trial::Move, Trial::Turn}) run(trial, roll);
        for (bool palm : {true,false}) for (bool worldSpace : {false,true}) {
            run(Trial::Return, 32, palm, worldSpace);
            run(Trial::Shift, -40, palm, worldSpace);
        }
        for (auto trial : {Trial::Far, Trial::Cancel, Trial::Retarget, Trial::Checked, Trial::Plan, Trial::Detour}) run(trial, 60);
        run(Trial::ShiftPlan, 36);
        run(Trial::Deferred, -55, true, true);
        run(Trial::Replan, 55, false, true);
        for (float roll : {-70.f,70.f}) {
            run(Trial::Turn, roll);
            run(Trial::Mixed, roll*.7f, true, true);
            run(Trial::Mixed, roll*.7f, false);
        }
        BodyInstance unsupported{1, asset, &profile, false};
        unsupported.enqueue(SetDirectMode{true});
        tick(unsupported);
        ReachTarget target;
        target.arm = left ? ArmSide::Left : ArmSide::Right;
        target.effector = left ? E::LeftGrip : E::RightGrip;
        unsupported.enqueue(StartReach{target});
        unsupported.enqueue(SetHandClosure{target.arm, .5f});
        target.effector = left ? E::LeftPalm : E::RightPalm;
        target.strategy = MovementStrategy::AllowDetour;
        unsupported.enqueue(StartReach{target});
        unsupported.step();
        if (unsupported.results().size() != 3 || unsupported.snapshot().reaches[left ? 0 : 1].action) ++failed;
        for (const auto& r : unsupported.results())
            if (r.status != BodyCommandStatus::Rejected) ++failed;
    }
    out.close();
    motion.close();
    std::cout << "Reach cases=" << total << " failed=" << failed << '\n';
    if (!out || !motion || failed) throw std::runtime_error("Reach regression, see reach.csv");
}
