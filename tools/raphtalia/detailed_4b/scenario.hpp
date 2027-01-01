#pragma once
#include "../../../apps/common/ReadySphereDemo.hpp"
#include "../../../libs/embodiment/src/HandSphereContact.hpp"
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <stdexcept>

namespace detailed4b::trial
{
    using namespace julia;
    using namespace julia::embodiment;
    using Model = std::shared_ptr<const model::ModelAsset>;
    using Watch = std::function<void(const BodyInstance&,unsigned)>;
    constexpr auto left = ArmSide::Left;
    constexpr auto rejected = BodyCommandStatus::Rejected;

    inline void expect(bool ok, const std::string& msg)
    {
        if (!ok) throw std::runtime_error(msg);
    }

    template<class Frame> glm::mat4 worldWrist(const BodyInstance& b,const Frame& s)
    {
        return rigidMatrix({s.root.position,s.root.rotation})*
            b.control()->binding().jointFrame(JointId::LeftWrist,s.pose.globals);
    }

    // BodyDisplay uses the current tick's interaction metadata with interpolated
    // matrices. Compare it to the same geometric test on the actual display pose.
    struct DisplayAudit {
        struct Counts {
            unsigned samples=0,attached=0,support=0,reports=0,reportedSupport=0,mismatches=0;
            float gap=1,delta=0;
            void write(std::ostream& out) const {
                out<<','<<samples<<','<<attached<<','<<support<<','<<reports<<','<<reportedSupport<<','
                   <<mismatches<<','<<gap*1000<<','<<delta*1000<<'\n';
            }
        };
        HandLayer hand;
        HandSphereContact contact;
        std::ofstream out,frames;
        std::map<InteractionPhase,Counts> byPhase;
        DisplayAudit(const BodyRigBinding& rig,const std::filesystem::path& dir)
            :hand(rig),contact(rig,hand),out(dir/"display.csv"),frames(dir/"display.bin",std::ios::binary) {
            out<<"row,phase,to_tick,alpha,samples,attached,support,reports,reported_support,mismatch,"
                "min_skin_mm,max_report_delta_mm\n";
        }
        void record(const BodyInstance& b) {
            if (!b.snapshot().object) return;
            for (double alpha:{.25,.5,.75}) {
                const auto d=b.display(alpha);
                expect(d.object.has_value(),"Missing displayed object");
                const auto& o=*d.object;
                frame(frames,d.pose,o.worldPose.position,rigidMatrix({d.root.position,d.root.rotation}));
                const auto phase=d.interaction.phase;
                const auto center=glm::vec3(glm::inverse(worldWrist(b,d))*glm::vec4(o.worldPose.position,1));
                const float sphereRadius=static_cast<float>(std::get<world::Sphere>(o.shape).radius);
                const auto c=contact.measure(d.pose.globals,center,sphereRadius,phase==InteractionPhase::ReleaseOpening);
                const auto& reported=d.interaction.sphereContacts;
                const bool attached=o.state==ObjectState::Attached;
                const bool mismatch=reported && reported->supporting!=c.supporting;
                expect(c.skinGap>.0002f && (!attached || c.supporting),"Display skin clearance or lost support");
                expect(!c.supporting || attached || phase==InteractionPhase::Closing ||
                    phase==InteractionPhase::ReleaseOpening,"Premature display support");
                const auto count=[&](Counts& k) {
                    ++k.samples; k.attached+=attached; k.support+=c.supporting; k.mismatches+=mismatch;
                    k.gap=std::min(k.gap,c.skinGap);
                    if (reported) {
                        ++k.reports; k.reportedSupport+=reported->supporting;
                        k.delta=std::max(k.delta,std::abs(c.skinGap-reported->skinGap));
                    }
                };
                count(byPhase[phase]);
                if (mismatch || (d.hands[0].articulated && !b.previousSnapshot().hands[0].articulated)) {
                    out<<(mismatch?"mismatch":"first_articulated")<<','<<interactionPhaseName(phase)
                        <<','<<d.toTick<<','<<alpha;
                    Counts one;
                    count(one);
                    one.write(out);
                }
            }
        }
        void finish() {
            for (const auto& [phase,k]:byPhase) {
                out<<"phase,"<<interactionPhaseName(phase)<<",,";
                k.write(out);
            }
            expect(out.good() && frames.good(),"Display output failed");
        }
    };

    // Finite differences at 120 Hz in world space. No artificial velocity from
    // inserting or deleting the free sphere.
    struct Motion {
        glm::dvec3 point{},v{},a{};
        double step=0,acceleration=0,jerk=0;
        unsigned n=0;
        void add(glm::dvec3 x) {
            const auto dx=x-point, dv=dx-v;
            if (n>0) step=std::max(step,glm::length(dx));
            if (n>1) acceleration=std::max(acceleration,glm::length(dv));
            if (n>2) jerk=std::max(jerk,glm::length(dv-a));
            point=x; v=dx; a=dv; ++n;
        }
        void write(std::ostream& out) const {
            constexpr auto dt=runtime::BodyStepSeconds;
            out<<','<<step*1000<<','<<acceleration/(dt*dt)<<','<<jerk/(dt*dt*dt);
        }
    };

    struct Cycle {
        Motion wrist,sphere;
        std::uint64_t attach=0,detach=0;
        float foot=0,angle=0,gap=0,slip=0,jump=0,transfer=0,retreat=0;
        double rotation=0,placeAngle=0;
        float prediction=0,placeError=0,minLimit=10;
        glm::vec3 start{},atRelease{};
        RigidPose relative;
        bool ready=false,moved=false,released=false;

        void record(const BodyInstance& b, unsigned cycle, std::ostream& poses) {
            const auto& s=b.snapshot(); const auto& p=b.previousSnapshot();
            const auto& i=s.interaction;
            const auto w=worldWrist(b,s);
            wrist.add(glm::dvec3(w[3]));
            const auto& joints=b.control()->binding().profile().joints;
            for (size_t j=0;j<joints.size();++j) {
                for (size_t k=0;k<joints[j].coordinates.size();++k) {
                    const auto& c=joints[j].coordinates[k];
                    const auto q=s.coordinates[j][static_cast<int>(k)];
                    expect(q>=c.lower && q<=c.upper,"Joint limit: "+joints[j].name);
                    if (joints[j].id==JointId::LeftShoulder || joints[j].id==JointId::LeftElbow ||
                        joints[j].id==JointId::LeftWrist)
                        minLimit=std::min({minLimit,q-c.lower,c.upper-q});
                }
            }
            expect(s.idle.phase!=IdlePhase::Fault && !s.hands[1].enabled && !s.hands[1].relaxed,"Idle or right hand changed");
            for (size_t k=0;k<2;++k) {
                const auto& a=s.support.anchors[k]; const auto& before=p.support.anchors[k];
                expect(a.bound && a.desiredWorld==before.desiredWorld &&
                    a.positionError<=SupportPositionTolerance && a.angularError<=SupportAngularTolerance &&
                    a.minGap>=-SupportSurfaceTolerance && a.maxGap<=SupportSurfaceTolerance,"Foot anchor or support drift");
                if (s.idle.phase==IdlePhase::Ready && p.idle.phase==IdlePhase::Ready)
                    expect(a.actualWorld==before.actualWorld && s.support.phase==SupportPhase::Holding,"Ready foot moved");
                foot=std::max(foot,a.positionError);
                angle=std::max(angle,a.angularError);
                gap=std::max({gap,-a.minGap,a.maxGap});
            }
            if (!s.object) return;
            const auto& o=*s.object;
            sphere.add(o.worldPose.position);
            const auto& active=s.preparationReach.action ? s.preparationReach:s.reaches[0];
            if (active.state==ReachState::Moving || active.state==ReachState::Settling) {
                const auto& g=s.preparationReach.action ? s.preparationGeometry:s.reachGeometry[0];
                prediction=std::max(prediction,glm::distance(active.referenceBody,active.actualBody));
                expect(g.executable && active.collisionChecked && prediction<1e-5f &&
                    active.maxMeasuredSpeed<=active.target.maxSpeed &&
                    active.maxMeasuredAcceleration<=active.target.maxAcceleration,"Uncertified Reach motion");
            }
            const auto event=[&](const char* name, const ReachObservation& r) {
                expect(r.state==ReachState::Succeeded && r.collisionChecked &&
                    r.error<=r.target.tolerance && r.angularError<=r.target.angularTolerance,"Unchecked Reach endpoint");
                const auto x=o.worldPose.position, g=r.target.position;
                const auto q=r.target.orientation;
                poses<<cycle<<','<<s.tick<<','<<name<<','<<x.x<<','<<x.y<<','<<x.z
                    <<','<<g.x<<','<<g.y<<','<<g.z<<','<<q.w<<','<<q.x<<','<<q.y<<','<<q.z
                    <<','<<r.error*1000<<','<<glm::degrees(r.angularError)<<','<<r.route.segmentCount
                    <<','<<r.maxMeasuredSpeed<<','<<r.maxMeasuredAcceleration<<'\n';
            };
            if (i.phase==InteractionPhase::Idle && s.reaches[0].state==ReachState::Succeeded &&
                p.reaches[0].state!=ReachState::Succeeded) event("pregrip",s.reaches[0]);
            if (i.phase==InteractionPhase::ReadyToGrasp) {
                expect(i.geometryCurrent && i.geometryCheck.status==PathStatus::Clear &&
                    s.armOwners[0]==ArmOwner::GraspPreparation && s.hands[0].closure==0 && s.hands[0].blend==1 &&
                    o.state==ObjectState::Free && !o.owner,"ReadyToGrasp authority or geometry");
                event("ready",s.preparationReach);
                ready=true;
            }
            if (p.object && p.object->state!=o.state) {
                jump=std::max(jump,glm::length(o.worldPose.position-p.object->worldPose.position));
                expect(jump<1e-6f && glm::length(orientationResidual(o.worldPose.rotation,
                    p.object->worldPose.rotation))<1e-5,"Object jumped at ownership transition");
                if (o.state==ObjectState::Attached) {
                    expect(ready && !attach && i.result=="Grasped" && i.sphereContacts &&
                        i.sphereContacts->supporting && s.hands[0].closure==1,"Premature attachment");
                    start=o.worldPose.position; attach=s.tick;
                    relative=rigidPose(glm::inverse(w)*rigidMatrix(o.worldPose));
                } else {
                    expect(moved && !detach && i.phase==InteractionPhase::ReleaseOpening &&
                        i.sphereContacts && !i.sphereContacts->supporting,"Detach before transfer or while supported");
                    detach=s.tick; atRelease=glm::vec3(w[3]); transfer=glm::distance(o.worldPose.position,start);
                }
            }
            if (o.state==ObjectState::Attached) {
                expect(o.owner==b.id() && o.arm==left && s.armOwners[0]==ArmOwner::HandInteraction &&
                    i.hold==HoldType::AssistedAttachment && i.contactHand==3 && i.contactObject==o.collider().id,
                    "AssistedAttachment ownership");
                const auto current=rigidPose(glm::inverse(w)*rigidMatrix(o.worldPose));
                slip=std::max(slip,glm::length(current.position-relative.position));
                rotation=std::max(rotation,glm::length(orientationResidual(current.rotation,relative.rotation)));
            } else {
                expect(!o.owner && i.hold==HoldType::None,"Free sphere owned");
                if (p.object && p.object->state==ObjectState::Free)
                    expect(o.worldPose.position==p.object->worldPose.position &&
                        o.worldPose.rotation==p.object->worldPose.rotation,"Free sphere followed the hand");
            }
            if (i.phase==InteractionPhase::Holding && i.result=="Moved") {
                moved=true;
                const auto goal=app::readySpherePose(b,cycle==4 ? 5:3);
                placeError=glm::distance(o.worldPose.position,goal.position);
                placeAngle=glm::length(orientationResidual(o.worldPose.rotation,goal.rotation));
                event("moved",s.preparationReach);
            }
            if (i.phase==InteractionPhase::Succeeded && i.result=="Released") {
                expect(detach && s.armOwners[0]==ArmOwner::None && i.geometryCheck.status==PathStatus::Clear,
                    "Unchecked separation");
                released=true; retreat=glm::distance(glm::vec3(w[3]),atRelease);
                event("retreat",s.preparationReach);
            }
        }

        void write(unsigned cycle,std::ostream& out) const {
            expect(released && slip<2e-6f && rotation<1e-5 && transfer>.05f && retreat>.05f,"Incomplete cycle or attachment drift");
            out<<cycle<<','<<wrist.n<<','<<sphere.n<<','<<attach<<','<<detach<<','<<1000*transfer<<','<<1000*retreat
                <<','<<1000*slip<<','<<glm::degrees(rotation)<<','<<1000*jump<<','<<foot*1000<<','<<glm::degrees(angle)<<','<<gap*1000
                <<','<<1000*prediction<<','<<glm::degrees(minLimit)<<','<<1000*placeError<<','<<glm::degrees(placeAngle);
            wrist.write(out); sphere.write(out); out<<'\n';
        }
    };

    // Command probes for a held-out pose and failures. The nominal three
    // cycles use ReadySphereDemo directly.
    struct Probe {
        BodyInstance body;
        const BodySnapshot& s;
        Watch observe;
        explicit Probe(const Model& asset,const BodyProfile& profile,Watch watch={})
            :body(2,asset,&profile,false),s(body.snapshot()),observe(std::move(watch)) {}
        void advance() {
            body.step();
            if (observe) observe(body,4);
        }
        std::uint64_t send(BodyOperation command,BodyCommandStatus status=BodyCommandStatus::Applied) {
            const auto id=body.enqueue(std::move(command)).id;
            advance();
            const auto& r=body.results().at(0);
            expect(r.id==id && r.status==status,"Unexpected command result: "+r.reason);
            return id;
        }
        template<class Predicate> void until(Predicate done) {
            for (unsigned n=0;n<3000;++n) {
                if (done()) return;
                const auto& i=s.interaction;
                if (i.phase==InteractionPhase::PreparationBlocked || i.phase==InteractionPhase::ReleaseBlocked ||
                    i.phase==InteractionPhase::Failed || s.reaches[0].state==ReachState::Failed)
                    throw std::runtime_error(std::string(interactionPhaseName(i.phase))+" "+i.reason+" "+
                        reachReasonName(s.reaches[0].reason));
                advance();
            }
            throw std::runtime_error(std::string("Timeout in ")+interactionPhaseName(s.interaction.phase));
        }
        void ready() {
            body.setIdleView(IdleView{{0,0,1},true});
            send(StartIdle{});
            until([&]{return s.idle.phase==IdlePhase::Idle;});
            for (unsigned t=0;t<60;++t) advance();
            send(SetIdleStance{true});
            until([&]{return s.idle.phase==IdlePhase::Ready && s.support.phase==SupportPhase::Holding;});
        }
        void create(RigidPose pose) {
            send(CreateInteractionSphere{1,pose,.022f,app::readySphereLocalGrip,SphereGrasp::LeftPalmar});
        }
        ConfirmGrasp prepare(RigidPose pose) {
            create(pose);
            const auto reach=send(StartReach{graspPregripTarget(left,*s.object)});
            until([&]{return s.reaches[0].state==ReachState::Succeeded;});
            const auto action=send(PrepareGrasp{s.object->handle,left,reach,s.epoch});
            until([&]{return s.interaction.phase==InteractionPhase::ReadyToGrasp;});
            expect(s.interaction.geometryCurrent && s.interaction.action==action,"Stale preparation");
            return {s.object->handle,action,s.epoch};
        }
        void resume() {
            send(DeleteInteractionObject{s.object->handle});
            send(SetIdleStance{false});
            until([&]{return s.idle.phase==IdlePhase::Idle;});
            expect(!s.object && !s.hands[0].enabled,"Idle not restored");
        }
        void transfer(RigidPose pick,RigidPose place) {
            send(prepare(pick));
            until([&]{return s.interaction.result=="Grasped";});
            send(MoveHeldObject{s.object->handle,place});
            until([&]{return s.interaction.result=="Moved";});
            send(ReleaseObject{s.object->handle});
            until([&]{return s.interaction.result=="Released";});
            resume();
        }
    };

    inline void negative(const Model& asset,const BodyProfile& profile,std::ostream& out) {
        Probe a(asset,profile);
        const auto& s=a.s;
        const auto reject=[&](const char* label,BodyOperation operation) {
            a.send(std::move(operation),rejected);
            out<<label<<" rejected: "<<a.body.results().front().reason<<'\n';
        };
        a.send(SetDirectMode{true});
        for (const auto side:{left,ArmSide::Right}) {
            reject("SetHandClosure",SetHandClosure{side,.5f});
            ReachTarget t; t.arm=side; t.effector=side==left ? EffectorId::LeftGrip:EffectorId::RightGrip;
            reject("Legacy Grip",StartReach{t});
        }
        const auto pose=app::readySpherePose(a.body,0);
        reject("Legacy sphere",CreateInteractionSphere{1,pose});
        reject("Box",CreateInteractionBox{1,pose});
        expect(!s.object && !s.hands[0].enabled && !s.hands[1].enabled,"Unsupported command mutated state");
        a.create(pose);
        for (const auto side:{left,ArmSide::Right}) reject("Direct grasp",GraspObject{s.object->handle,side});
        a.send(DeleteInteractionObject{s.object->handle});
        a.send(ResetBody{});
        a.send(StartIdle{});
        a.until([&]{return s.idle.phase==IdlePhase::Idle;});
        reject("Idle hands",SetIdleHands{true});
        a.send(SetIdleStance{true});
        a.until([&]{return s.idle.phase==IdlePhase::Ready;});
        const auto freeAt=[&](glm::vec3 x) {
            expect(s.object && s.object->state==ObjectState::Free && !s.object->owner &&
                s.object->worldPose.position==x,"Failure moved/attached sphere");
        };
        auto far=pose; far.position.y+=2;
        a.create(far);
        reject("Out of range",StartReach{graspPregripTarget(left,*s.object)});
        expect(s.pathCheck.status==PathStatus::Unreachable && s.armOwners[0]==ArmOwner::None,"Expected range rejection");
        freeAt(far.position); a.send(DeleteInteractionObject{s.object->handle});
        const auto pick=app::readySpherePose(a.body,0);
        const auto stale=a.prepare(pick);
        reject("Stale action",ConfirmGrasp{stale.object,stale.action-1,stale.epoch});
        reject("Stale epoch",ConfirmGrasp{stale.object,stale.action,stale.epoch-1});
        expect(s.interaction.geometryCurrent && s.interaction.phase==InteractionPhase::ReadyToGrasp,"Stale ID changed authority");
        // Isolated fault injection as in test_ready_sphere: invalidate a previously
        // accepted certificate without issuing an intervening public command.
        auto& control=const_cast<DirectBodyControl&>(*a.body.control());
        const auto old=control.coordinate(JointId::LeftClavicle,0);
        control.setCoordinate(JointId::LeftClavicle,0,old+.001f);
        reject("Stale geometry",stale);
        expect(s.interaction.phase==InteractionPhase::PreparationBlocked && !s.interaction.geometryCurrent &&
            s.hands[0].closure==0,"Stale geometry bypassed confirmation");
        control.setCoordinate(JointId::LeftClavicle,0,old);
        freeAt(pick.position);
        a.send(CancelInteraction{stale.action});
        a.until([&]{freeAt(pick.position); return s.interaction.phase==InteractionPhase::Cancelled;});
        a.resume();
        a.send(SetIdleStance{true});
        a.until([&]{return s.idle.phase==IdlePhase::Ready;});
        const auto close=a.send(a.prepare(pick));
        a.until([&]{freeAt(pick.position); return s.hands[0].closure>.15f;});
        out<<"cancel before attachment at closure="<<s.hands[0].closure;
        a.send(CancelInteraction{close});
        a.until([&]{freeAt(pick.position); return s.interaction.phase==InteractionPhase::Cancelled;});
        expect(s.armOwners[0]==ArmOwner::None && !s.interaction.contactHand,"Cancel retained contact policy");
        a.resume();
        out<<" Free owner=0, arm=None, resumed Idle\n";
    }
}

namespace detailed4b
{
    inline void scenario(const trial::Model& asset,const julia::embodiment::BodyProfile& profile,
        const std::filesystem::path& dir,const trial::Watch& watch)
    {
        using namespace julia;
        std::ofstream out(dir/"cycle.csv"), poses(dir/"poses.csv"), refusals(dir/"refusals.txt");
        out<<"cycle,ticks,object_ticks,attach,detach,transfer_mm,retreat_mm,slip_mm,rotation_deg,transition_mm,"
            "foot_error_mm,foot_deg,foot_gap_mm,fk_error_mm,arm_limit_margin_deg,place_mm,place_deg,"
            "wrist_step_mm,wrist_acc_m_s2,wrist_jerk_m_s3,"
            "sphere_step_mm,sphere_acc_m_s2,sphere_jerk_m_s3\n";
        poses<<"cycle,tick,event,sphere_x,sphere_y,sphere_z,target_x,target_y,target_z,qw,qx,qy,qz,"
            "error_mm,error_deg,segments,rad_s,rad_s2\n"<<std::setprecision(9);
        std::array<trial::Cycle,4> cycles;
        const auto sample=[&](const embodiment::BodyInstance& b,unsigned cycle) {
            if (watch) watch(b,cycle);
            cycles.at(cycle-1).record(b,cycle,poses);
        };
        embodiment::BodyInstance body{1,asset,&profile,false};
        trial::DisplayAudit display(body.control()->binding(),dir);
        app::ReadySphereDemo demo;
        while (body.snapshot().tick<app::ReadySphereDemo::TickLimit) {
            demo.drive(body);
            if (demo.done() || demo.failed()) break;
            body.step();
            sample(body,demo.completed()+1);
            if (!demo.completed()) display.record(body);
        }
        trial::expect(demo.done() && !body.snapshot().hands[0].enabled,"ReadySphereDemo: "+demo.reason());
        display.finish();
        for (unsigned k=0;k<3;++k) cycles[k].write(k+1,out);
        trial::Probe extra(asset,profile,sample);
        extra.ready();
        extra.transfer(app::readySpherePose(extra.body,2),app::readySpherePose(extra.body,5));
        cycles[3].write(4,out);
        trial::negative(asset,profile,refusals);
        trial::expect(out.good() && poses.good() && refusals.good(),"Scenario output failed");
    }
}
