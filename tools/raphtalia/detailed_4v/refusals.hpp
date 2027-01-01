#pragma once
#include "../../../libs/embodiment/src/ArmLayout.hpp"

namespace detailed4v::trial
{
    inline void freeAt(const Probe& p,const RigidPose& pose) {
        const auto& s=p.s;
        expect(s.object && s.object->state==ObjectState::Free && !s.object->owner &&
            s.interaction.hold==HoldType::None && s.object->worldPose.position==pose.position &&
            distanceRad(s.object->worldPose.rotation,pose.rotation)<2e-6,"Failure moved or attached the free cube");
    }

    inline void cancelFree(Probe& p,const RigidPose& pose) {
        p.send(CancelInteraction{p.s.interaction.action});
        p.until([&] {
            freeAt(p,pose);
            return p.s.interaction.phase==InteractionPhase::Cancelled;
        });
        expect(p.s.armOwners[0]==ArmOwner::None && !p.s.interaction.contactHand &&
            !p.s.interaction.contactObject,"Cancellation retained ownership or a contact permission");
        p.resume();
    }

    // The commanded closure reaches one, but the thumb stays at Open. Use a
    // separate profile copy and the same real FBX, controller and world target.
    inline void noOpposition(const Model& asset,BodyProfile profile,std::ostream& out,const std::filesystem::path& dir) {
        auto data=std::make_shared<LeftCubeCalibration>(*profile.leftCube);
        data->closed.thumb=profile.leftHand->open.thumb;
        profile.leftCube=data;
        Probe p(asset,profile);
        p.ready();
        const auto pick=target(p.body,0);
        const auto& s=p.s;
        p.send(p.prepare(pick));
        p.until([&] {
            freeAt(p,pick);
            return s.interaction.phase==InteractionPhase::PreparationBlocked;
        });
        const auto& i=s.interaction;
        const auto& r=s.preparationReach;
        std::ofstream snapshot(dir/"no_support.bin",std::ios::binary);
        frame(snapshot,s.pose,s.object->worldPose,rigidMatrix({s.root.position,s.root.rotation}));
        expect(s.hands[0].closure==1 && !s.hands[0].velocity && s.hands[0].blend==1 &&
            r.state==ReachState::Succeeded && r.collisionChecked &&
            i.frameError<=r.target.tolerance && i.angularError<=r.target.angularTolerance &&
            i.cubeContacts && !i.cubeContacts->supporting && !i.cubeContacts->pads[4].supported &&
            i.cubeContacts->skinGap>.0002f,"No-opposition fixture missed the attachment gate: "+i.reason);
        out<<"closed without thumb: closure="<<s.hands[0].closure<<" goal_mm="<<i.frameError*1000
            <<" goal_deg="<<glm::degrees(i.angularError)<<" thumb_mm="<<i.cubeContacts->pads[4].gap*1000
            <<" skin_mm="<<i.cubeContacts->skinGap*1000<<" supported=";
        for (const auto& pad:i.cubeContacts->pads) out<<pad.supported;
        out<<" (IMRPT) Free owner=0: "<<i.reason<<'\n';
        p.send(MoveHeldObject{s.object->handle,target(p.body,3)},rejected);
        freeAt(p,pick);
        cancelFree(p,pick);
        out<<"no opposition: move rejected, cancelled and resumed Idle\n";
    }

    // Pick an exposed corner of the calibrated box, 1 mm inside each
    // adjoining face. This isolates the payload from the hand capsule.
    inline glm::vec3 exposedCorner(const BodyProfile& profile) {
        const auto frame=[&](EffectorId id) {
            return std::ranges::find(profile.effectors,id,&EffectorDefinition::id)->frameInBodyBind;
        };
        const auto wristFromCube=glm::inverse(frame(EffectorId::LeftWrist))*frame(EffectorId::LeftGrip)*
            glm::inverse(rigidMatrix(profile.leftCube->localGrip));
        glm::vec3 best{};
        float radial=0;
        for (float x:{-.017f,.017f}) for (float y:{-.017f,.017f}) for (float z:{-.017f,.017f}) {
            const auto v=wristFromCube*glm::vec4{x,y,z,1};
            const float d=glm::length(glm::vec2{v.x,v.z});
            if (d>radial) { radial=d; best={x,y,z}; }
        }
        expect(radial>.048f,"Obstacle placement overlaps the hand envelope");
        return best;
    }

    // test_ready_cube::cubeSweep adapted to the actual held transform. Use a
    // two-point CPU collision query across the current pose, without executing
    // an unphysical single-tick shoulder motion. The endpoints must both clear.
    inline void checkSweep(const BodyInstance& b,glm::vec3 corner,std::ostream& out) {
        const auto& s=b.snapshot();
        const auto& control=*b.control();
        const auto& rig=control.binding();
        const auto& o=*s.object;
        const auto root=rigidMatrix({s.root.position,s.root.rotation});
        const auto point=o.worldPose.position+o.worldPose.rotation*corner;
        const world::SceneObject pin{81,point,{1,0,0,0},{},world::Box{glm::dvec3{.0005}}};
        const world::CollisionScene scene(2,{pin});
        const auto middle=ArmLayout(rig,0).read<float>(control);
        auto from=middle,to=middle;
        from[0]-=.18f; to[0]+=.18f;
        const std::array path{from,to};
        CollisionContext hand;
        hand.handEnvelopes[0]=true;
        hand.fixedLowerForms=lowerBodyColliders(rig,s.pose.globals,root,calibrateSoleContacts(rig));
        auto payload=hand;
        payload.contactHand=3;
        payload.contactObject=o.collider().id;
        payload.carried=CarriedObject{payload.contactObject,o.gripEffector(left),o.effectorFromObject,o.shape};
        const auto check=[&](std::span<const ArmCoordinates> route,const CollisionContext& context) {
            return checkArmPath(control,0,route,root,scene,s.collisionSettings,context);
        };
        expect(check(path,hand).status==PathStatus::Clear,"Bare hand hit the sweep fixture");
        expect(check(std::span{&from,1},payload).status==PathStatus::Clear &&
            check(std::span{&to,1},payload).status==PathStatus::Clear,"Sweep fixture blocked at endpoint");
        const auto hit=check(path,payload);
        expect(hit.status==PathStatus::Blocked && hit.object==pin.id && hit.bodyForm==10 && hit.contact.gap<0,
            "Missing between-samples corner witness");
        out<<"corner sweep: arm and endpoints Clear, payload Blocked body="<<hit.bodyForm
            <<" object="<<hit.object<<" gap_mm="<<hit.contact.gap*1000<<" interval="<<hit.fromTick<<','<<hit.toTick<<'\n';
    }

    // test_ready_cube::blockedTransfer. The scene must be installed before
    // planting the feet. No scene replacement or reset after the failed move.
    inline void blockedTransfer(const Model& asset,const BodyProfile& profile,std::ostream& out) {
        Probe p(asset,profile);
        const auto& s=p.s;
        const auto place=target(p.body,3);
        const auto corner=exposedCorner(profile);
        const auto point=place.position+place.rotation*corner;
        const world::SceneObject obstacle{82,point,{1,0,0,0},{},world::Sphere{.0005}};
        p.send(SetDirectMode{true});
        p.send(SetCollisionScene{std::make_shared<const world::CollisionScene>(1,std::vector{obstacle}),{}});
        p.send(EnableSupport{});
        p.send(AlignSupport{});
        p.until([&] { return s.support.phase==SupportPhase::Holding; });
        p.send(p.prepare(target(p.body,0)));
        p.until([&] { return s.interaction.result=="Grasped"; });
        const auto held=s;
        const auto handle=s.object->handle;
        checkSweep(p.body,corner,out);
        p.send(MoveHeldObject{handle,place});
        p.until([&] {
            expect(s.coordinates==held.coordinates && s.armOwners[0]==ArmOwner::HandInteraction &&
                s.object && s.object->state==ObjectState::Attached && s.object->owner==p.body.id() &&
                s.object->handle==handle && s.object->effectorFromObject==held.object->effectorFromObject &&
                glm::distance(s.object->worldPose.position,held.object->worldPose.position)<1e-6f &&
                distanceRad(s.object->worldPose.rotation,held.object->worldPose.rotation)<1e-6,
                "Blocked move displaced the cube or changed ownership");
            return s.interaction.phase==InteractionPhase::Failed;
        });
        const auto& witness=s.preparationReach.planning.directCheck;
        expect(witness.status==PathStatus::Blocked && witness.bodyForm==10 && witness.object==obstacle.id,
            "Missing payload witness: "+std::to_string(witness.bodyForm)+" "+s.interaction.reason);
        out<<"blocked transfer: target corner mm=("<<corner.x*1000<<','<<corner.y*1000<<','<<corner.z*1000
            <<") body="<<witness.bodyForm<<" object="<<witness.object<<" gap_mm="<<witness.contact.gap*1000
            <<" reason="<<s.interaction.reason<<" ownership and pose preserved\n";
        p.send(DeleteInteractionObject{handle},rejected);
        const auto& start=held.object->worldPose;
        p.send(MoveHeldObject{handle,{glm::mix(start.position,place.position,.22f),
            glm::slerp(start.rotation,place.rotation,.22f)}});
        p.until([&] { return s.interaction.result=="Moved"; });
        expect(s.object->owner==p.body.id() && s.object->handle==handle && s.interaction.cubeContacts &&
            s.interaction.cubeContacts->supporting,"Retry lost the held cube");
        p.send(ReleaseObject{handle});
        p.until([&] { return s.interaction.result=="Released"; });
        expect(!s.object->owner && s.object->state==ObjectState::Free && s.armOwners[0]==ArmOwner::None,
            "Retry left stale ownership");
        p.send(DeleteInteractionObject{handle});
        expect(!s.object && s.support.phase==SupportPhase::Holding,"Failed to recover after blocked move");
        out<<"delete held rejected, retry move, release and delete passed in the same scene\n";
    }

    inline void negative(const Model& asset,const BodyProfile& profile,std::ostream& out,const std::filesystem::path& dir) {
        out<<std::setprecision(9)<<std::unitbuf;
        Probe p(asset,profile);
        const auto& s=p.s;
        const auto reject=[&](const char* label,BodyOperation operation) {
            p.send(std::move(operation),rejected);
            out<<label<<" rejected: "<<p.body.results().front().reason<<'\n';
        };
        p.send(SetDirectMode{true});
        for (const auto side:{left,ArmSide::Right}) reject("SetHandClosure",SetHandClosure{side,.5f});
        ReachTarget right;
        right.arm=ArmSide::Right; right.effector=EffectorId::RightGrip;
        reject("RightGrip",StartReach{right});
        const auto pose=target(p.body,0);
        reject("Legacy sphere",CreateInteractionSphere{1,pose});
        const auto scene=s.collisionScene;
        reject("Wrong size",CreateInteractionBox{1,pose,world::Box{{.018,.017,.018}}});
        expect(!s.object && s.collisionScene==scene && !s.hands[0].enabled && !s.hands[1].enabled,
            "Unsupported command mutated state");
        p.create(pose);
        for (const auto side:{left,ArmSide::Right}) reject("Direct grasp",GraspObject{s.object->handle,side});
        p.send(DeleteInteractionObject{s.object->handle});
        p.send(ResetBody{});
        p.send(StartIdle{});
        p.until([&]{return s.idle.phase==IdlePhase::Idle;});
        reject("Idle hands",SetIdleHands{true});
        p.ready();
        auto far=pose; far.position.y+=2;
        p.create(far);
        reject("Out of range",StartReach{graspPregripTarget(left,*s.object)});
        expect(s.pathCheck.status==PathStatus::Unreachable && s.armOwners[0]==ArmOwner::None,"Expected range rejection");
        freeAt(p,far);
        p.send(DeleteInteractionObject{s.object->handle});
        const auto pick=target(p.body,0);
        const auto stale=p.prepare(pick);
        reject("Stale action",ConfirmGrasp{stale.object,stale.action-1,stale.epoch});
        reject("Stale epoch",ConfirmGrasp{stale.object,stale.action,stale.epoch-1});
        expect(s.interaction.geometryCurrent && s.interaction.phase==InteractionPhase::ReadyToGrasp &&
            s.armOwners[0]==ArmOwner::GraspPreparation,"Stale ID changed authority");
        freeAt(p,pick);
        // Isolated fault injection as in test_ready_sphere: invalidate the
        // geometry certificate without issuing an intervening public command.
        auto& control=const_cast<DirectBodyControl&>(*p.body.control());
        const auto old=control.coordinate(JointId::LeftClavicle,0);
        control.setCoordinate(JointId::LeftClavicle,0,old+.001f);
        reject("Stale geometry",stale);
        expect(s.interaction.phase==InteractionPhase::PreparationBlocked && !s.interaction.geometryCurrent &&
            s.hands[0].closure==0,"Stale geometry bypassed confirmation");
        control.setCoordinate(JointId::LeftClavicle,0,old);
        freeAt(p,pick);
        cancelFree(p,pick);
        p.ready();
        const auto close=p.prepare(pick);
        p.send(close);
        p.until([&]{freeAt(p,pick); return s.hands[0].closure>.15f;});
        out<<"cancel before attachment at closure="<<s.hands[0].closure;
        cancelFree(p,pick);
        out<<" Free owner=0, arm=None, resumed Idle\n";
        p.ready();
        const auto retry=p.prepare(pick);
        expect(retry.object.generation>close.object.generation,"Cancelled cube generation reused");
        reject("Stale generation",ConfirmGrasp{close.object,retry.action,retry.epoch});
        freeAt(p,pick);
        p.send(retry);
        p.until([&]{return s.interaction.result=="Grasped";});
        expect(s.object->owner==p.body.id() && s.object->state==ObjectState::Attached &&
            s.object->handle==retry.object && s.interaction.cubeContacts && s.interaction.cubeContacts->supporting,
            "Recovery did not attach the new generation");
        reject("Release old generation",ReleaseObject{close.object});
        p.send(ReleaseObject{retry.object});
        p.until([&]{return s.interaction.result=="Released";});
        expect(!s.object->owner && s.object->state==ObjectState::Free && s.armOwners[0]==ArmOwner::None,
            "Retry did not separate");
        p.resume();
        out<<"retry grasp and release passed, resumed Idle\n";
        noOpposition(asset,profile,out,dir);
        blockedTransfer(asset,profile,out);
    }
}
