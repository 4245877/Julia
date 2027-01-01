#include "../apps/common/ReadyCubeDemo.hpp"
#include "../apps/common/ReadySphereDemo.hpp"
#include "julia/model_import/ModelImporter.hpp"
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace
{
    using namespace julia;
    using namespace julia::embodiment;
    constexpr auto left=ArmSide::Left;
    constexpr auto rejected=BodyCommandStatus::Rejected;

    void require(bool ok,const std::string& reason)
    {
        if (!ok) throw std::runtime_error(reason);
    }

    void step(BodyInstance& b)
    {
        b.step();
        const auto& s=b.snapshot();
        const auto& i=s.interaction;
        const auto& previous=b.previousSnapshot().object;
        require(!s.hands[1].enabled && !s.hands[1].relaxed,"Unexpected right hand activation");
        if (!s.object) {
            require(!i.sphereContacts && !i.cubeContacts && !i.contactHand && !i.contactObject &&
                !i.object.id && i.hold==HoldType::None,"Contacts survived deletion");
            return;
        }
        const auto& o=*s.object;
        const bool cube=std::holds_alternative<world::Box>(o.shape);
        require(i.object==o.handle && (cube ? !i.sphereContacts:!i.cubeContacts) &&
            o.gripEffector(left)==(cube ? EffectorId::LeftGrip:EffectorId::LeftSphereGrip),"Wrong contact or effector");
        const bool supporting=cube ? i.cubeContacts && i.cubeContacts->supporting :
            i.sphereContacts && i.sphereContacts->supporting;
        if (o.state==ObjectState::Attached) {
            require(supporting && o.owner==b.id() && o.arm==left && i.hold==HoldType::AssistedAttachment &&
                s.armOwners[0]==ArmOwner::HandInteraction && s.hands[0].articulated &&
                s.hands[0].grip==(cube ? HandGrip::Cube:HandGrip::Sphere),"Unsupported or stale attachment");
        } else {
            require(!o.owner && i.hold==HoldType::None,"Free object has an owner");
            if (previous && previous->state==ObjectState::Free)
                require(o.worldPose.position==previous->worldPose.position &&
                    o.worldPose.rotation==previous->worldPose.rotation,"Free object moved");
            if (previous && previous->state==ObjectState::Attached)
                require(!supporting && i.phase==InteractionPhase::ReleaseOpening &&
                    (cube ? i.cubeContacts.has_value():i.sphereContacts.has_value()),"Early release");
        }
    }

    std::uint64_t send(BodyInstance& b,BodyOperation op,BodyCommandStatus expected=BodyCommandStatus::Applied)
    {
        const auto id=b.enqueue(std::move(op)).id;
        step(b);
        require(b.results().size()==1 && b.results().front().id==id && b.results().front().status==expected,
            "Unexpected command result at tick "+std::to_string(b.snapshot().tick)+
            (b.results().empty() ? "": " "+b.results().front().reason));
        return id;
    }

    void until(BodyInstance& b,auto done)
    {
        for (unsigned n=0;n<3000 && !done();++n) step(b);
        const auto& i=b.snapshot().interaction;
        require(done(),std::string("Timeout in ")+interactionPhaseName(i.phase)+" "+i.reason);
    }

    void checkIdle(const BodySnapshot& s)
    {
        const auto& h=s.hands[0];
        require(s.idle.phase==IdlePhase::Idle && !s.object && s.armOwners[0]==ArmOwner::None &&
            !h.enabled && h.relaxed && !h.articulated && !h.blend && !h.closure && !h.velocity,
            "Idle did not restore the relaxed left hand");
    }

    enum class Trial { Transfer, CancelPlan, NoOpposition };
    void cycle(BodyInstance& b,HandGrip grip,Trial trial=Trial::Transfer)
    {
        const auto& s=b.snapshot();
        const auto& i=s.interaction;
        const auto epoch=s.epoch;
        const bool cube=grip==HandGrip::Cube;
        until(b,[&]{return s.idle.phase==IdlePhase::Idle;});
        for (unsigned n=0;n<60;++n) step(b);
        send(b,SetIdleStance{true});
        until(b,[&]{return s.idle.phase==IdlePhase::Ready && s.support.phase==SupportPhase::Holding;});
        if (cube) send(b,CreateInteractionBox{1,app::readyCubePose(b,s.root)});
        else send(b,CreateInteractionSphere{1,app::readySpherePose(b,0),.022f,app::readySphereLocalGrip,SphereGrasp::LeftPalmar});
        const auto h=s.object.value().handle;
        const auto reach=send(b,StartReach{graspPregripTarget(left,*s.object)});
        until(b,[&]{return s.reaches[0].state==ReachState::Succeeded;});
        const auto prepare=send(b,PrepareGrasp{h,left,reach,epoch});
        until(b,[&]{return i.phase==InteractionPhase::ReadyToGrasp;});
        require(i.geometryCurrent && !s.hands[0].articulated && !s.hands[0].closure,"Stale grasp preparation");
        const auto close=send(b,ConfirmGrasp{h,prepare,epoch});
        if (trial==Trial::Transfer) {
            until(b,[&]{return i.result=="Grasped";});
            const auto start=s.object->worldPose.position;
            send(b,MoveHeldObject{h,cube ? app::readyCubePose(b,s.root,true):app::readySpherePose(b,3)});
            until(b,[&]{return i.result=="Moved";});
            require(s.object->state==ObjectState::Attached && glm::distance(start,s.object->worldPose.position)>.05f,
                "Missing transfer");
            send(b,ReleaseObject{h});
            until(b,[&]{return i.result=="Released";});
        } else {
            if (trial==Trial::NoOpposition) {
                until(b,[&]{return i.phase==InteractionPhase::PreparationBlocked;});
                require(s.hands[0].closure==1 && i.cubeContacts && !i.cubeContacts->supporting &&
                    !i.cubeContacts->pads[4].supported && s.object->state==ObjectState::Free,"Missing opposition gate");
            } else require(i.phase==InteractionPhase::Closing && !s.hands[0].closure && !s.hands[0].articulated,
                "Expected sphere planning");
            send(b,CancelInteraction{close});
            until(b,[&]{
                require(s.object->state==ObjectState::Free && (trial!=Trial::CancelPlan || !s.hands[0].articulated),
                    "Cancelled plan entered the hand");
                return i.phase==InteractionPhase::Cancelled;
            });
        }
        require(s.object->state==ObjectState::Free && s.armOwners[0]==ArmOwner::None &&
            !i.contactHand && !i.contactObject && !i.sphereContacts && !i.cubeContacts,"Stale contact after retreat");
        send(b,DeleteInteractionObject{h});
        send(b,SetIdleStance{false});
        until(b,[&]{return s.idle.phase==IdlePhase::Idle;});
        checkIdle(s);
        require(s.epoch==epoch,"Unexpected reset");
        std::cout<<"body="<<b.id()<<" generation="<<h.generation<<(cube ? " cube ":" sphere ")
            <<(trial==Trial::Transfer ? "transferred":trial==Trial::CancelPlan ? "cancelled":"unsupported")
            <<" Idle tick="<<s.tick<<'\n';
    }

    void replay(BodyInstance& b,auto demo)
    {
        b.setIdleView(app::readyCubeReplayView);
        while (b.snapshot().tick<demo.TickLimit) {
            demo.drive(b);
            if (demo.done() || demo.failed()) break;
            step(b);
        }
        require(demo.done() && demo.completed()==3,"Ready replay failed at "+std::to_string(b.snapshot().tick)+" "+demo.reason());
        checkIdle(b.snapshot());
        std::cout<<"body="<<b.id()<<" ready cycles="<<demo.completed()<<" Idle tick="<<b.snapshot().tick<<'\n';
    }
}

int main(int argc,char** argv)
try {
    require(argc==2,"Expected external Detailed_4A.fbx path");
    if (!std::filesystem::exists(argv[1])) {
        std::cout<<"Skipping, missing external Detailed 4A FBX at "<<argv[1]<<'\n';
        return 77;
    }
    const auto asset=model_import::ModelImporter::loadFromFile(argv[1],{});
    const auto profile=detailed4ABodyProfile(*asset);
    require(profile.leftHand && profile.leftSphere && profile.leftCube && !profile.supportsHandInteraction,"Wrong capabilities");
    BodyInstance b{1,asset,&profile};
    b.setIdleView(app::readyCubeReplayView);
    send(b,StartIdle{});
    send(b,SetIdleHands{true},rejected);
    for (auto grip:{HandGrip::Sphere,HandGrip::Cube,HandGrip::Sphere}) cycle(b,grip);
    cycle(b,HandGrip::Sphere,Trial::CancelPlan);
    cycle(b,HandGrip::Cube);

    // Same 4V negative control. Only the cube's final thumb pose is changed.
    auto negative=profile;
    auto cube=std::make_shared<LeftCubeCalibration>(*profile.leftCube);
    cube->closed.thumb=profile.leftHand->open.thumb;
    negative.leftCube=cube;
    BodyInstance blocked{2,asset,&negative};
    blocked.setIdleView(app::readyCubeReplayView);
    send(blocked,StartIdle{});
    cycle(blocked,HandGrip::Cube,Trial::NoOpposition);
    cycle(blocked,HandGrip::Sphere);

    BodyInstance direct{3,asset,&profile};
    send(direct,SetDirectMode{true});
    const auto pose=app::readySpherePose(direct,0);
    ReachTarget right;
    right.arm=ArmSide::Right;
    right.effector=EffectorId::RightGrip;
    send(direct,StartReach{right},rejected);
    send(direct,CreateInteractionSphere{1,pose,.021f,{},SphereGrasp::LeftPalmar},rejected);
    send(direct,CreateInteractionSphere{1,pose},rejected);
    send(direct,CreateInteractionBox{1,pose,world::Box{{.018,.017,.018}}},rejected);
    send(direct,CreateInteractionSphere{1,pose,.022f,{},SphereGrasp::LeftPalmar});
    for (auto arm:{left,ArmSide::Right}) {
        send(direct,SetHandClosure{arm,.5f},rejected);
        send(direct,GraspObject{direct.snapshot().object->handle,arm},rejected);
    }
    send(direct,DeleteInteractionObject{direct.snapshot().object->handle});

    const auto base=detailed2ABodyProfile();
    BodyInstance uncalibrated{6,asset,&base};
    send(uncalibrated,SetDirectMode{true});
    send(uncalibrated,SetHandClosure{left,.5f},rejected);
    send(uncalibrated,CreateInteractionSphere{1,pose,.022f,{},SphereGrasp::LeftPalmar},rejected);
    send(uncalibrated,CreateInteractionBox{1,pose},rejected);

    BodyInstance sphereDemo{4,asset,&profile},cubeDemo{5,asset,&profile};
    replay(sphereDemo,app::ReadySphereDemo{});
    replay(cubeDemo,app::ReadyCubeDemo{});
    return 0;
} catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
