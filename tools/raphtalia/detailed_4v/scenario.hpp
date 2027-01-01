#pragma once
#include "../../../apps/common/ReadyCubeDemo.hpp"
#include "../../../libs/embodiment/src/HandSphereContact.hpp"
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <stdexcept>

namespace detailed4v::trial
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

    // Same reference arm coordinates as the 4B sphere replay. Convert the
    // LeftGrip frame to the calibrated cube pose. No FK pose is applied to b.
    inline RigidPose target(const BodyInstance& b, unsigned sample) {
        const auto& rig=b.control()->binding();
        const auto grip=app::interactionDemoPose(rig,left,sample,b.snapshot().root);
        return rigidPose(rigidMatrix(grip)*glm::inverse(rigidMatrix(rig.profile().leftCube->localGrip)));
    }
    inline double distanceRad(glm::quat a,glm::quat b) { return glm::length(orientationResidual(a,b)); }

    // BodyDisplay exposes end-of-tick metadata alongside interpolated geometry.
    // Keep a row for each displayed pose in display.bin, including free poses.
    struct DisplayAudit {
        HandLayer hand;
        HandSphereContact contact;
        std::ofstream out,frames;
        unsigned samples=0;
        DisplayAudit(const BodyRigBinding& rig,const std::filesystem::path& dir)
            :hand(rig),contact(rig,hand),out(dir/"display.csv"),frames(dir/"display.bin",std::ios::binary) {
            out<<"frame,phase,to_tick,alpha,attached,support,release_support,reported,mismatch,skin_mm,"
                "report_delta_mm,slip_mm,rotation_deg,cycle\n"<<std::setprecision(9);
        }
        void record(const BodyInstance& b,const RigidPose& relative,unsigned cycle) {
            if (!b.snapshot().object) return;
            for (double alpha:{.25,.5,.75}) {
                const auto d=b.display(alpha);
                expect(d.object.has_value(),"Missing displayed cube");
                const auto& o=*d.object;
                frame(frames,d.pose,o.worldPose,rigidMatrix({d.root.position,d.root.rotation}));
                const auto phase=d.interaction.phase;
                const auto box=glm::inverse(worldWrist(b,d))*rigidMatrix(o.worldPose);
                const auto c=contact.measureCube(d.pose.globals,box,false);
                const auto r=contact.measureCube(d.pose.globals,box,true);
                const bool support=phase==InteractionPhase::ReleaseOpening ? r.supporting:c.supporting;
                const auto& reported=d.interaction.cubeContacts;
                const bool attached=o.state==ObjectState::Attached;
                const bool mismatch=reported && reported->supporting!=support;
                const auto actual=rigidPose(box);
                const auto slip=attached ? glm::distance(actual.position,relative.position):0.f;
                const auto angle=attached ? distanceRad(actual.rotation,relative.rotation):0.;
                out<<samples++<<','<<interactionPhaseName(phase)<<','<<d.toTick<<','<<alpha<<','<<attached
                    <<','<<c.supporting<<','<<r.supporting<<','<<(reported ? int(reported->supporting):-1)
                    <<','<<mismatch<<','<<c.skinGap*1000<<',';
                if (reported) out<<1000*std::abs(c.skinGap-reported->skinGap);
                out<<','<<slip*1000<<','<<glm::degrees(angle)<<','<<cycle<<'\n';
                expect(c.skinGap>.0002f && (!attached || support),"Display skin clearance or lost support");
                expect(!support || attached || phase==InteractionPhase::Closing ||
                    phase==InteractionPhase::ReleaseOpening,"Premature display support");
                expect(slip<1e-6f && angle<2e-6,"Display attachment drift");
                if (!attached) expect(o.worldPose.position==b.snapshot().object->worldPose.position &&
                    o.worldPose.rotation==b.snapshot().object->worldPose.rotation,"Free display cube moved");
                for (const auto& a:d.support.anchors)
                    expect(a.bound && a.positionError<=SupportPositionTolerance && a.angularError<=SupportAngularTolerance &&
                        a.minGap>=-SupportSurfaceTolerance && a.maxGap<=SupportSurfaceTolerance,"Display foot support drift");
            }
        }
    };

    // Finite differences at 120 Hz in world space. No artificial velocity from
    // inserting or deleting the free cube.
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
        Motion wrist,cube;
        std::uint64_t attach=0,detach=0;
        float foot=0,angle=0,gap=0,slip=0,jump=0,transfer=0,retreat=0;
        double rotation=0,placeAngle=0,turn=0,jumpAngle=0,stepAngle=0;
        float moveStep=0;
        glm::quat startAngle{1,0,0,0};
        float prediction=0,placeError=0,minLimit=10;
        float arm=0,maxReach=0,targetReach=0;
        glm::vec3 start{},atRelease{};
        RigidPose relative;
        bool ready=false,moved=false,released=false,returned=false;
        double savedIdlePhase=-1;
        float resumeStep=0;

        void record(const BodyInstance& b, unsigned cycle, std::ostream& poses) {
            const auto& s=b.snapshot(); const auto& p=b.previousSnapshot();
            const auto& i=s.interaction;
            const auto w=worldWrist(b,s);
            wrist.add(glm::dvec3(w[3]));
            const auto& rig=b.control()->binding();
            const auto& joints=rig.profile().joints;
            const auto body=rigidMatrix({s.root.position,s.root.rotation});
            const auto point=[&](JointId id) { return glm::vec3((body*rig.jointFrame(id,s.pose.globals))[3]); };
            const auto shoulder=point(JointId::LeftShoulder), elbow=point(JointId::LeftElbow);
            const auto length=glm::distance(shoulder,elbow)+glm::distance(elbow,glm::vec3(w[3]));
            if (arm==0) arm=length;
            maxReach=std::max(maxReach,glm::distance(shoulder,glm::vec3(w[3])));
            expect(std::abs(length-arm)<1e-5f && maxReach<=arm+1e-5f,"Arm length changed");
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
            if (s.armOwners[0]!=ArmOwner::None)
                expect(s.idle.phase==IdlePhase::Ready && s.support.phase==SupportPhase::Holding,
                    "Arm acquired before Ready/Holding");
            if (s.idle.phase==IdlePhase::Ready && p.idle.phase==IdlePhase::Ready) {
                for (const auto joint:{JointId::Head,JointId::Neck,JointId::Thorax,JointId::Chest}) {
                    const auto k=b.control()->binding().jointIndex(joint);
                    expect(s.coordinates[k]==p.coordinates[k],"Gaze changed frozen body geometry");
                }
                expect(s.root.position==p.root.position,"Ready root changed");
            }
            if (s.idle.phase==IdlePhase::Settling && p.idle.phase==IdlePhase::Idle)
                savedIdlePhase=p.idle.phaseSeconds;
            if (s.idle.phase==IdlePhase::Resuming && p.idle.phase==IdlePhase::Ready) {
                expect(released && savedIdlePhase>=0 && std::abs(s.idle.phaseSeconds-savedIdlePhase-runtime::BodyStepSeconds)<1e-11,
                    "Idle clock restarted");
                for (size_t j=0;j<s.coordinates.size();++j)
                    resumeStep=std::max(resumeStep,glm::distance(s.coordinates[j],p.coordinates[j]));
                expect(resumeStep<1e-4f,"Joint jump on return to Idle");
            }
            if (s.idle.phase==IdlePhase::Idle && p.idle.phase==IdlePhase::Resuming && released) returned=true;
            if (!s.object) return;
            const auto& o=*s.object;
            expect(std::get<world::Box>(o.shape).halfExtent==glm::dvec3(InteractionCubeHalfExtent) &&
                !i.gripForce,"Unexpected cube dimensions or force");
            cube.add(o.worldPose.position);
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
                const auto u=o.worldPose.rotation;
                const auto q=r.target.orientation;
                const auto grip=body*rig.effectorFrame(r.target.effector,s.pose.globals);
                const auto desiredWrist=rigidMatrix({g,q})*glm::inverse(grip)*w;
                const float requested=glm::distance(shoulder,glm::vec3(desiredWrist[3]));
                targetReach=std::max(targetReach,requested);
                expect(requested<=arm,"Requested wrist beyond full extension");
                poses<<cycle<<','<<s.tick<<','<<name<<','<<x.x<<','<<x.y<<','<<x.z
                    <<','<<u.w<<','<<u.x<<','<<u.y<<','<<u.z
                    <<','<<g.x<<','<<g.y<<','<<g.z<<','<<q.w<<','<<q.x<<','<<q.y<<','<<q.z
                    <<','<<r.error*1000<<','<<glm::degrees(r.angularError)<<','<<r.route.segmentCount
                    <<','<<r.maxMeasuredSpeed<<','<<r.maxMeasuredAcceleration<<','<<1000*requested<<'\n';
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
                jumpAngle=std::max(jumpAngle,distanceRad(o.worldPose.rotation,p.object->worldPose.rotation));
                expect(jump<1e-6f && jumpAngle<2e-6,"Object jumped at ownership transition");
                if (o.state==ObjectState::Attached) {
                    expect(ready && !attach && i.result=="Grasped" && i.cubeContacts &&
                        i.cubeContacts->supporting && s.hands[0].closure==1 && !s.hands[0].velocity &&
                        i.geometryCheck.status==PathStatus::Clear,"Premature attachment");
                    start=o.worldPose.position; startAngle=o.worldPose.rotation; attach=s.tick;
                    relative=rigidPose(glm::inverse(w)*rigidMatrix(o.worldPose));
                } else {
                    expect(moved && !detach && i.phase==InteractionPhase::ReleaseOpening &&
                        i.cubeContacts && !i.cubeContacts->supporting,"Detach before transfer or while supported");
                    turn=distanceRad(startAngle,o.worldPose.rotation);
                    detach=s.tick; atRelease=glm::vec3(w[3]); transfer=glm::distance(o.worldPose.position,start);
                }
            }
            if (o.state==ObjectState::Attached) {
                expect(o.owner==b.id() && o.arm==left && s.armOwners[0]==ArmOwner::HandInteraction &&
                    i.hold==HoldType::AssistedAttachment && i.contactHand==3 && i.contactObject==o.collider().id,
                    "AssistedAttachment ownership");
                expect(i.cubeContacts && i.cubeContacts->supporting && s.hands[0].grip==HandGrip::Cube,
                    "Holding with no opposed cube support");
                if (p.object && p.object->state==ObjectState::Attached) {
                    moveStep=std::max(moveStep,glm::distance(p.object->worldPose.position,o.worldPose.position));
                    stepAngle=std::max(stepAngle,distanceRad(p.object->worldPose.rotation,o.worldPose.rotation));
                }
                const auto current=rigidPose(glm::inverse(w)*rigidMatrix(o.worldPose));
                slip=std::max(slip,glm::length(current.position-relative.position));
                rotation=std::max(rotation,glm::length(orientationResidual(current.rotation,relative.rotation)));
            } else {
                expect(!o.owner && i.hold==HoldType::None,"Free cube owned");
                if (p.object && p.object->state==ObjectState::Free)
                    expect(o.worldPose.position==p.object->worldPose.position &&
                        o.worldPose.rotation==p.object->worldPose.rotation,"Free cube followed the hand");
            }
            if (i.phase==InteractionPhase::Holding && i.result=="Moved" && !moved) {
                moved=true;
                const auto goal=target(b,cycle==4 ? 5:3);
                placeError=glm::distance(o.worldPose.position,goal.position);
                placeAngle=glm::length(orientationResidual(o.worldPose.rotation,goal.rotation));
                event("moved",s.preparationReach);
            }
            if (i.phase==InteractionPhase::Succeeded && i.result=="Released" && !released) {
                expect(detach && s.armOwners[0]==ArmOwner::None && i.geometryCheck.status==PathStatus::Clear,
                    "Unchecked separation");
                released=true; retreat=glm::distance(glm::vec3(w[3]),atRelease);
                event("retreat",s.preparationReach);
            }
        }

        void write(unsigned cycle,std::ostream& out) const {
            expect(released && returned && slip<1e-6f && rotation<2e-6 && turn>.06 && turn<.6 && transfer>.05f && retreat>.05f,"Incomplete cycle or attachment drift");
            out<<cycle<<','<<wrist.n<<','<<cube.n<<','<<attach<<','<<detach<<','<<1000*transfer<<','<<1000*retreat
                <<','<<1000*slip<<','<<glm::degrees(rotation)<<','<<1000*jump<<','<<foot*1000<<','<<glm::degrees(angle)<<','<<gap*1000
                <<','<<1000*prediction<<','<<glm::degrees(minLimit)<<','<<1000*placeError<<','<<glm::degrees(placeAngle);
            wrist.write(out); cube.write(out);
            out<<','<<glm::degrees(turn)<<','<<glm::degrees(jumpAngle)<<','<<1000*moveStep<<','<<glm::degrees(stepAngle)
                <<','<<1000*arm<<','<<1000*maxReach<<','<<1000*(arm-maxReach)<<','<<1000*targetReach<<','<<resumeStep<<'\n';
        }
    };

    // Drive only the public command protocol from ReadyCubeDemo. Spawn after
    // Ready, as in 4B, for an identical support pose and comparable timing.
    struct Probe {
        BodyInstance body;
        const BodySnapshot& s;
        Watch observe;
        unsigned cycle=1;
        explicit Probe(const Model& asset,const BodyProfile& profile,std::uint64_t id=1)
            :body(id,asset,&profile,false),s(body.snapshot()) {}
        void advance() {
            body.step();
            if (observe) observe(body,cycle);
        }
        std::uint64_t send(BodyOperation command,BodyCommandStatus status=BodyCommandStatus::Applied) {
            const auto queued=body.enqueue(std::move(command));
            expect(queued.status==BodyCommandStatus::Queued,"Queue refused: "+queued.reason);
            const auto id=queued.id;
            advance();
            const auto& r=body.results().at(0);
            expect(body.results().size()==1 && r.id==id && r.status==status,
                "Unexpected command result #"+std::to_string(id)+" at "+std::to_string(s.tick)+": "+r.reason+
                " "+s.pathCheck.detail);
            return id;
        }
        template<class Predicate> void until(Predicate done) {
            for (unsigned n=0;n<3000;++n) {
                if (done()) return;
                const auto& i=s.interaction;
                if (i.phase==InteractionPhase::PreparationBlocked || i.phase==InteractionPhase::ReleaseBlocked ||
                    i.phase==InteractionPhase::Failed || s.reaches[0].state==ReachState::Failed)
                    throw std::runtime_error(std::string(interactionPhaseName(i.phase))+" "+i.reason+" "+
                        reachReasonName(s.reaches[0].reason)+" "+s.pathCheck.detail+" body="+
                        std::to_string(s.pathCheck.bodyForm)+" object="+std::to_string(s.pathCheck.object));
                advance();
            }
            throw std::runtime_error(std::string("Timeout in ")+interactionPhaseName(s.interaction.phase));
        }
        void ready() {
            body.setIdleView(app::readyCubeReplayView);
            if (!s.tick) send(StartIdle{});
            until([&]{return s.idle.phase==IdlePhase::Idle;});
            for (unsigned t=0;t<60;++t) advance();
            send(SetIdleStance{true});
            until([&]{return s.idle.phase==IdlePhase::Ready && s.support.phase==SupportPhase::Holding;});
        }
        void create(RigidPose pose) {
            send(CreateInteractionBox{1,pose});
            expect(s.object && s.object->state==ObjectState::Free && !s.object->owner &&
                s.object->worldPose.position==pose.position && distanceRad(s.object->worldPose.rotation,pose.rotation)<2e-6,
                "Cube was not created at the requested pose");
            const auto& objects=s.collisionScene->objects();
            const auto collider=std::find_if(objects.begin(),objects.end(),[&](const auto& obj) {
                return obj.id==s.object->collider().id;
            });
            expect(collider!=objects.end() && std::get<world::Box>(collider->shape).halfExtent==glm::dvec3(InteractionCubeHalfExtent),
                "Missing free cube collider");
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
            expect(!s.object && !s.hands[0].enabled && s.armOwners[0]==ArmOwner::None,"Idle not restored");
        }
        void transfer(RigidPose pick,RigidPose place) {
            const auto grasp=send(prepare(pick));
            expect(s.interaction.action==grasp && s.interaction.phase==InteractionPhase::Closing,"Confirmation not applied");
            until([&]{return s.interaction.result=="Grasped";});
            for (unsigned n=0;n<48;++n) advance();
            send(MoveHeldObject{s.object->handle,place});
            until([&]{return s.interaction.result=="Moved";});
            for (unsigned n=0;n<72;++n) advance();
            send(ReleaseObject{s.object->handle});
            until([&]{return s.interaction.result=="Released";});
            resume();
        }
    };

}

#include "refusals.hpp"

namespace detailed4v
{
    inline void scenario(const trial::Model& asset,const julia::embodiment::BodyProfile& profile,
        const std::filesystem::path& dir,const trial::Watch& watch)
    {
        using namespace julia;
        std::ofstream out(dir/"cycle.csv"), poses(dir/"poses.csv"), refusals(dir/"refusals.txt");
        out<<"cycle,ticks,object_ticks,attach,detach,transfer_mm,retreat_mm,slip_mm,rotation_deg,transition_mm,"
            "foot_error_mm,foot_deg,foot_gap_mm,fk_error_mm,arm_limit_margin_deg,place_mm,place_deg,"
            "wrist_step_mm,wrist_acc_m_s2,wrist_jerk_m_s3,"
            "cube_step_mm,cube_acc_m_s2,cube_jerk_m_s3,turn_deg,transition_deg,transport_step_mm,transport_step_deg,"
            "arm_mm,max_reach_mm,extension_margin_mm,target_reach_mm,resume_step_rad\n";
        poses<<"cycle,tick,event,cube_x,cube_y,cube_z,cube_qw,cube_qx,cube_qy,cube_qz,target_x,target_y,target_z,qw,qx,qy,qz,"
            "error_mm,error_deg,segments,rad_s,rad_s2,target_reach_mm\n"<<std::setprecision(9);
        trial::Probe run(asset,profile);
        trial::Probe extra(asset,profile,2);
        trial::DisplayAudit display(run.body.control()->binding(),dir);
        for (unsigned n=1;n<=4;++n) {
            auto& probe=n==4 ? extra:run;
            trial::Cycle data;
            probe.cycle=n;
            probe.observe=[&](const embodiment::BodyInstance& b,unsigned cycle) {
                if (watch) watch(b,cycle);
                data.record(b,cycle,poses);
                display.record(b,data.relative,cycle);
            };
            probe.ready();
            const unsigned sample=n==4 ? 2:0;
            probe.transfer(trial::target(probe.body,sample),trial::target(probe.body,sample+3));
            probe.observe={};
            data.write(n,out);
        }
        trial::expect(display.samples && display.out.good() && display.frames.good(),"Display output failed");
        trial::negative(asset,profile,refusals,dir);
        trial::expect(out.good() && poses.good() && refusals.good(),"Scenario output failed");
    }
}
