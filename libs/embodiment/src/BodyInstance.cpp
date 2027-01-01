#include "julia/embodiment/BodyInstance.hpp"
#include "ArmLayout.hpp"
#include "BodyIdle.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <bit>
#include <chrono>

namespace julia::embodiment
{
    namespace
    {
        const model::ModelAsset& requireAsset(const std::shared_ptr<const model::ModelAsset>& asset)
        { if (!asset) throw std::invalid_argument("Null body asset"); return *asset; }
        bool finite(glm::vec3 value)
        { return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z); }
        glm::mat4 matrix(const RootPose& pose)
        { return glm::translate(glm::mat4{1}, pose.position) * glm::mat4_cast(pose.rotation); }
        std::vector<world::SceneObject> environmentObjects(const std::shared_ptr<const world::CollisionScene>& scene,
            bool floor,SupportSurface surface,std::optional<world::SceneObject> interactive={})
        {
            std::vector<world::SceneObject> result;
            if (scene) for (const auto& o:scene->objects()) {
                if (o.id==SupportFloorObject) throw std::invalid_argument("Reserved support floor object ID");
                if (floor && std::holds_alternative<world::Plane>(o.shape) &&
                    glm::length(o.rotation*glm::dvec3{0,1,0}-glm::dvec3{0,1,0})<1e-8) {
                    if (std::abs(o.position.y-surface.height)>1e-6)
                        throw std::invalid_argument("Horizontal collision floor disagrees with SupportSurface height");
                    continue; // Canonical SupportSurface plane replaces equivalent aliases, including filters.
                }
                result.push_back(o);
            }
            if (floor && surface.available) result.push_back({SupportFloorObject,{0,surface.height,0},{1,0,0,0},{},world::Plane{}});
            if (interactive) result.push_back(*interactive);
            if (result.size()>64) throw std::invalid_argument("No scene slot for canonical support floor");
            return result;
        }
    }
    BodyInstance::BodyInstance(BodyId id, std::shared_ptr<const model::ModelAsset> asset,
        const BodyProfile* profile, bool eyesEnabled) : id_(id), asset_(std::move(asset)),
        eyes_(requireAsset(asset_)), player_(*asset_), initialEyes_(eyesEnabled),
        previous_(asset_->skeleton()), current_(asset_->skeleton())
    {
        if (!id) throw std::invalid_argument("Body ID must be nonzero");
        if (profile)
        {
            binding_ = std::make_unique<BodyRigBinding>(*profile, *asset_);
            control_ = std::make_unique<DirectBodyControl>(*binding_);
            reach_ = std::make_unique<ArmReach>(*control_);
            reach_->contextValid=[this](std::size_t side) { return contextMatches(side); };
            player_.setBodyControl(control_.get());
            if (profile->supportsPlantedStance)
                support_=std::make_unique<LegSupport>(*control_);
            if (profile->supportsHandInteraction || profile->leftSphere || profile->leftCube) {
                interaction_=std::make_unique<HandInteraction>(id_,*control_,*reach_);
                interaction_->geometryChanged=[this] { rebuildCollision(); };
                interaction_->validateRest=[this](ArmSide arm,CollisionContext context) { return interactionRest(arm,std::move(context)); };
                interaction_->stanceValid=[this] { return !preparationBase_ || interactionStanceValid(); };
                interaction_->freezeReach=[this](ArmSide arm) {
                    if (!support_->enabled() && !preparationBase_) return;
                    if (!interactionStanceValid()) throw std::invalid_argument("Interaction requires its unchanged two-support stance");
                    const auto s=arm==ArmSide::Left ? 0u:1u;
                    reachContexts_[s]=makeValidationContext(s,interaction_->collisionContext());
                };
                player_.setHandLayer(&interaction_->hand);
            }
        }
        eyes_.setEnabled(eyesEnabled);
        player_.setEyeLayer(&eyes_);
        capture(); collapseHistory();
    }
    BodyInstance::~BodyInstance() = default;
    BodyCommandResult BodyInstance::submit(BodyCommand command)
    {
        const auto reject = [&](const char* reason) {
            return BodyCommandResult{command.id, tick_, BodyCommandStatus::Rejected, reason, command.epoch}; };
        if (!command.id) return reject("zero command ID");
        if (command.target != id_) return reject("wrong recipient");
        if (command.epoch != epoch_) return reject("stale instance epoch");
        if (command.tick <= tick_) return reject("late command: completed tick");
        if (!seen_.insert(command.id).second) return reject("duplicate command ID");
        if (command.id >= nextId_)
            nextId_ = command.id == std::numeric_limits<std::uint64_t>::max() ? command.id : command.id + 1;
        const BodyCommandResult result{command.id, command.tick, BodyCommandStatus::Queued, {}, command.epoch};
        commands_.push_back(std::move(command));
        return result;
    }
    BodyCommandResult BodyInstance::enqueue(BodyOperation operation)
    {
        if (nextId_ == std::numeric_limits<std::uint64_t>::max())
            throw std::overflow_error("Local command IDs exhausted");
        return submit({nextId_++, id_, tick_ + 1, epoch_, std::move(operation)});
    }
    void BodyInstance::setIdleView(std::optional<IdleView> view)
    {
        if (view) {
            const float length=glm::length(view->value);
            if (!std::isfinite(length) || (view->directional && length < 1e-5f))
                throw std::invalid_argument("Invalid Idle view");
            if (view->directional) view->value/=length;
        }
        idleView_=view;
    }
    void BodyInstance::setIdleFocus(std::optional<glm::vec3> point)
    {
        if (point && !finite(*point)) throw std::invalid_argument("Invalid Idle eye target");
        idleFocus_=point;
    }
    void BodyInstance::commitIdlePose()
    {
        const auto q=idle_->proposed().coordinates();
        std::copy(q.begin(),q.end(),control_->coordinates_.begin());
        root_=idle_->root();
    }
    void BodyInstance::applyIdleView()
    {
        if (!idle_ || (!idleView_ && !idleFocus_)) return;
        const auto view=idleFocus_ ? IdleView{*idleFocus_,false}:*idleView_;
        const auto resourceFromWorld=glm::inverse(binding_->worldFromResource(matrix(root_)));
        const auto target=glm::vec3{resourceFromWorld*glm::vec4{view.value,view.directional ? 0.0f:1.0f}};
        if (view.directional) eyes_.setTargetDirection(target);
        else eyes_.setTargetPoint(target);
        idleViewApplied_=true;
    }
    const std::vector<ReachObservation>& BodyInstance::reachEvents() const
    { static const std::vector<ReachObservation> empty; return reach_ ? reach_->events() : empty; }
    void BodyInstance::invalidatePath(const char* reason)
    {
        pathCheck_={}; pathCheck_.status=collisionScene_ ? PathStatus::Invalidated:PathStatus::Disabled;
        pathCheck_.sceneVersion=collisionScene_ ? sceneVersion_:0; pathCheck_.detail=reason;
    }
    bool BodyInstance::supportReady() const
    {
        if (!support_ || (idle_ && idle_->observation().phase!=IdlePhase::Ready)) return false;
        const auto& o=support_->observation();
        if (!o.enabled || o.phase!=SupportPhase::Holding || o.kind!=SupportKind::KinematicSupport ||
            o.cancellationPending || o.disablePending || !o.surface.available) return false;
        for (const auto& a:o.anchors) if (!a.bound || a.surface!=o.surface.id || a.version!=o.surface.version ||
            a.positionError>SupportPositionTolerance || a.angularError>SupportAngularTolerance ||
            a.minGap < -SupportSurfaceTolerance || a.maxGap>SupportSurfaceTolerance) return false;
        return true;
    }
    GeometryDependencies BodyInstance::geometryDependencies(std::size_t side,const CollisionContext* prospective) const
    {
        GeometryDependencies d; d.epoch=epoch_; d.scene=collisionScene_ ? collisionScene_->version():0;
        d.calibration=BodyColliderCalibrationVersion;
        std::uint64_t hash=14695981039346656037ull;
        const auto add=[&](std::uint64_t bits) { for (unsigned k=0;k<8;++k) { hash^=(bits>>(k*8))&255; hash*=1099511628211ull; } };
        const auto scalar=[&](float v) { add(std::bit_cast<std::uint32_t>(v)); };
        const auto frame=[&](const glm::mat4& m) { for (int c=0;c<4;++c) for (int r=0;r<4;++r) scalar(m[c][r]); };
        frame(matrix(root_));
        if (control_) {
            add(binding_->profile().rigFingerprint); add(control_->enabled());
            const auto& joints=binding_->profile().joints;
            const auto shoulder=side==0 ? JointId::LeftShoulder:JointId::RightShoulder;
            const auto elbow=side==0 ? JointId::LeftElbow:JointId::RightElbow;
            const auto wrist=side==0 ? JointId::LeftWrist:JointId::RightWrist;
            for (std::size_t j=0;j<joints.size();++j) if (joints[j].id!=shoulder && joints[j].id!=elbow && joints[j].id!=wrist)
                for (int k=0;k<3;++k) scalar(control_->coordinates()[j][k]);
        }
        if (interaction_) {
            const auto collision=prospective ? *prospective:interaction_->collisionContext();
            for (const auto envelope:collision.handEnvelopes) add(envelope);
            add(collision.contactHand); add(collision.contactObject);
            if (collision.openHand) d.contactPolicyVersion=3;
            if (interaction_->object()) add(interaction_->object()->handle.generation);
            if (collision.carried) {
                add(collision.carried->object); add(static_cast<unsigned>(collision.carried->effector));
                frame(collision.carried->effectorFromObject);
                add(collision.carried->shape.index());
                const auto metric=[&](double value) { add(std::bit_cast<std::uint64_t>(value)); };
                if (const auto* sphere=std::get_if<world::Sphere>(&collision.carried->shape)) metric(sphere->radius);
                else {
                    const auto h=std::get<world::Box>(collision.carried->shape).halfExtent;
                    for (int k=0;k<3;++k) metric(h[k]);
                }
            }
            d.interactionRevision=interaction_->geometryRevision();
        }
        if (support_ && support_->enabled()) {
            const auto& o=support_->observation(); d.fixedStance=true; d.supportSurface=o.surface.id; d.supportVersion=o.surface.version;
            scalar(o.surface.height); add(o.surface.available); add(static_cast<unsigned>(o.kind));
            for (const auto& a:o.anchors) { add(a.bound); add(a.surface); add(a.version); frame(a.desiredWorld); frame(a.surfaceFromSole); }
            // Asset-derived contact dimensions also determine shoe proxy radii.
            for (const auto& contact:support_->contacts()) {
                frame(contact.soleFromContact);
                for (const auto point:contact.points) for (int k=0;k<3;++k) scalar(point[k]);
            }
        }
        d.frozenGeometry=hash; return d;
    }
    bool BodyInstance::contextMatches(std::size_t side) const
    {
        const auto& c=reachContexts_[side];
        if (!c) return !(support_ && support_->enabled()); // Standalone interaction keeps its existing phase contract.
        if (c->scene!=collisionScene_ || c->root!=matrix(root_) || c->control.enabled()!=control_->enabled() ||
            c->collision.dependencies!=geometryDependencies(side)) return false;
        return frozenMatches(*c,side);
    }
    bool BodyInstance::frozenMatches(const ReachValidationContext& c,std::size_t side) const
    {
        if (c.root!=matrix(root_) || c.control.enabled()!=control_->enabled()) return false;
        const auto shoulder=side==0 ? JointId::LeftShoulder:JointId::RightShoulder;
        const auto elbow=side==0 ? JointId::LeftElbow:JointId::RightElbow;
        const auto wrist=side==0 ? JointId::LeftWrist:JointId::RightWrist;
        const auto& joints=binding_->profile().joints;
        for (std::size_t j=0;j<joints.size();++j) if (joints[j].id!=shoulder && joints[j].id!=elbow && joints[j].id!=wrist &&
            c.control.coordinates()[j]!=control_->coordinates()[j]) return false;
        if (c.collision.dependencies.fixedStance) {
            if (!supportReady()) return false;
            const auto& surface=support_->observation().surface;
            if (surface.id!=c.collision.dependencies.supportSurface || surface.version!=c.collision.dependencies.supportVersion) return false;
            for (std::size_t k=0;k<2;++k) {
                const auto& a=support_->observation().anchors[k]; const auto& saved=c.anchors[k];
                if (a.surface!=saved.surface || a.version!=saved.version || a.bound!=saved.bound ||
                    a.desiredWorld!=saved.desiredWorld || a.surfaceFromSole!=saved.surfaceFromSole) return false;
            }
        }
        return true;
    }
    std::shared_ptr<const BodyInstance::ReachValidationContext> BodyInstance::validationContext(std::size_t side) const
    {
        if (reachContexts_[side]) return reachContexts_[side];
        return makeValidationContext(side,interaction_ ? interaction_->collisionContext():CollisionContext{});
    }
    std::shared_ptr<const BodyInstance::ReachValidationContext> BodyInstance::makeValidationContext(std::size_t side,CollisionContext collision) const
    {
        const auto start=std::chrono::steady_clock::now();
        auto c=std::make_shared<ReachValidationContext>(*control_);
        c->root=matrix(root_); c->scene=collisionScene_; c->settings=collisionSettings_;
        c->collision=std::move(collision);
        c->collision.dependencies=geometryDependencies(side,&c->collision);
        if (c->collision.dependencies.fixedStance) {
            if (!supportReady()) throw std::invalid_argument("Reach requires aligned, stationary two-support Holding");
            animation::Pose p(asset_->skeleton()); c->control.apply(p.locals);
            animation::computeGlobalTransforms(asset_->skeleton(),p.locals,p.globals);
            c->collision.fixedLowerForms=lowerBodyColliders(*binding_,p.globals,c->root,support_->contacts());
            c->collision.soleContacts={std::pair{14u,SupportFloorObject},std::pair{17u,SupportFloorObject}};
            c->anchors=support_->observation().anchors;
        }
        c->preparationMicroseconds=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
        return c;
    }
    bool BodyInstance::interactionStanceValid() const
    {
        if (!preparationBase_ || !preparationSource_ || !preparationObject_ || !interaction_->object()) return false;
        const auto& i=interaction_->observation();
        const auto s=preparationSource_->reach.target.arm==ArmSide::Left ? 0u:1u;
        const auto& o=*interaction_->object(); const auto& saved=*preparationObject_;
        if (i.epoch!=epoch_ || epoch_!=preparationBase_->collision.dependencies.epoch || environmentScene_!=preparationEnvironment_ ||
            i.arm!=preparationSource_->reach.target.arm || o.handle!=saved.handle || o.handle!=i.object ||
            o.localGrip.position!=saved.localGrip.position || o.localGrip.rotation!=saved.localGrip.rotation ||
            o.shape!=saved.shape || o.sphereGrasp!=saved.sphereGrasp || !frozenMatches(*preparationBase_,s)) return false;
        if (i.preparation)
            return o.state==ObjectState::Free && o.owner==0 && o.worldPose.position==saved.worldPose.position &&
                o.worldPose.rotation==saved.worldPose.rotation;
        return o.state==ObjectState::Attached ? o.owner==id_ && o.arm==i.arm:o.owner==0;
    }
    PathCheck BodyInstance::interactionRest(ArmSide arm,CollisionContext collision) const
    {
        const auto side=arm==ArmSide::Left ? 0u:1u;
        const auto spent=interaction_->observation().phaseCheckQueries;
        if (spent>=2048) {
            PathCheck check; check.status=PathStatus::Incomplete; check.sceneVersion=sceneVersion_;
            check.dependencies=geometryDependencies(side,&collision); check.detail="phase query budget exhausted"; return check;
        }
        const auto c=makeValidationContext(side,std::move(collision));
        const auto q=ArmLayout(*binding_,side).read<float>(*control_);
        // Prospective payload replaces only its free collider. Floor/lower forms survive.
        std::vector<world::SceneObject> objects;
        if (c->scene) for (const auto& o:c->scene->objects()) if (!c->collision.carried || o.id!=c->collision.carried->object) objects.push_back(o);
        const world::CollisionScene scene(sceneVersion_,std::move(objects));
        auto settings=c->settings;
        settings.maxQueries=std::min(settings.maxQueries,2048-spent);
        return checkArmPath(c->control,side,std::span{&q,1},c->root,scene,settings,c->collision);
    }
    void BodyInstance::rebuildCollision()
    {
        // A phase boundary is legal only after the previous certified segment stopped.
        if (reach_ && reach_->anyActive()) throw std::logic_error("Geometry mutation during active certified reach");
        reachContexts_={}; // New phase owns a new immutable scene/shape/contact context.
        const bool floor=support_ && support_->enabled();
        auto objects=environmentObjects(environmentScene_,floor,support_ ? support_->observation().surface:SupportSurface{},
            interaction_ ? interaction_->freeCollider():std::nullopt);
        const bool enabled=floor || environmentScene_ || (interaction_ && interaction_->object());
        supportFloorEnabled_=floor;
        if (!enabled) collisionScene_.reset();
        else if (!floor && environmentScene_ && (!interaction_ || !interaction_->object()) && environmentScene_->version()>sceneVersion_) {
            sceneVersion_=environmentScene_->version(); collisionScene_=environmentScene_;
        } else collisionScene_=std::make_shared<const world::CollisionScene>(++sceneVersion_,std::move(objects));
        pathCheck_={};
        if (!enabled) { reach_->setPathValidator({}); reach_->setPlanningValidator({},{}); return; }
        pathCheck_.status=PathStatus::NotChecked; pathCheck_.sceneVersion=sceneVersion_;
        reach_->setPathValidator([this](std::size_t side,std::span<const ArmCoordinates> path,unsigned delayTicks) {
            if (!contextMatches(side)) return PathStatus::Invalidated;
            const auto c=validationContext(side);
            pathCheck_=checkArmPath(c->control,side,path,c->root,*c->scene,c->settings,c->collision);
            pathCheck_.command=checkingCommand_; pathCheck_.segmentStartTick=tick_-1+delayTicks; return pathCheck_.status;
        },sceneVersion_);
        reach_->setPlanningValidator([this](std::size_t side,std::span<const ArmCoordinates> path) {
            if (!contextMatches(side)) throw std::invalid_argument("Stale Reach geometry context");
            const auto c=validationContext(side);
            return std::make_unique<ArmPathCheckJob>(c->control,side,path,c->root,*c->scene,c->settings,c->collision);
        },[this](PathCheck check) { pathCheck_=std::move(check); });
    }
    void BodyInstance::displayObject(BodyDisplay& display,const BodySnapshot& selected) const
    {
        display.object=selected.object;
        if (display.object && display.object->state==ObjectState::Attached) {
            const auto& o=*display.object;
            const auto e=o.gripEffector(o.arm);
            display.object->worldPose=rigidPose(matrix(display.root)*binding_->effectorFrame(e,display.pose.globals)*o.effectorFromObject);
        }
        if (display.object && display.interaction.action) {
            const auto e=display.object->gripEffector(display.interaction.arm);
            const auto f=matrix(display.root)*binding_->effectorFrame(e,display.pose.globals);
            const auto goal=rigidMatrix(display.object->worldPose)*rigidMatrix(display.object->localGrip);
            display.interaction.frameError=glm::length(glm::vec3{goal[3]-f[3]});
            display.interaction.angularError=static_cast<float>(glm::length(orientationResidual(rigidPose(goal).rotation,rigidPose(f).rotation)));
        }
    }
    void BodyInstance::fillDisplayColliders(BodyDisplay& d) const
    {
        if (!binding_ || !d.direct || !d.collisionScene) return;
        const auto world=matrix(d.root);
        d.colliders=bodyColliders(*binding_,d.pose.globals,world);
        if (d.support.enabled) {
            const auto lower=lowerBodyColliders(*binding_,d.pose.globals,world,support_->contacts());
            d.colliders.insert(d.colliders.end(),lower.begin(),lower.end());
        }
        for (std::size_t s=0;s<2;++s) if (d.hands[s].enabled || d.armOwners[s]==ArmOwner::GraspPreparation) {
            const auto f=world*binding_->jointFrame(s==0 ? JointId::LeftWrist:JointId::RightWrist,d.pose.globals);
            d.colliders[s*3+2].capsule={glm::dvec3{f*glm::vec4{0,.025f,0,1}},glm::dvec3{f*glm::vec4{0,.160f,0,1}},.045};
        }
        if (d.object && d.object->state==ObjectState::Attached) {
            if (const auto* sphere=std::get_if<world::Sphere>(&d.object->shape)) {
                const auto p=glm::dvec3{d.object->worldPose.position};
                d.colliders.push_back({10,d.object->arm==ArmSide::Left ? SegmentId::LeftHand:SegmentId::RightHand,{p,p,sphere->radius}});
            }
        }
    }
    BodyCommandStatus BodyInstance::apply(const BodyOperation& operation, std::uint64_t commandId)
    {
        using S = BodyCommandStatus;
        return std::visit([&](const auto& value) -> S {
            using T = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<T,SetDirectMode> || std::is_same_v<T,ResetCoordinates> ||
                std::is_same_v<T,SetRoot> || std::is_same_v<T,ClipCommand> || std::is_same_v<T,SetSupportSurface> ||
                std::is_same_v<T,EnableSupport> || std::is_same_v<T,AlignSupport> || std::is_same_v<T,MoveSupportRoot> ||
                std::is_same_v<T,CancelSupportMotion> || std::is_same_v<T,DisableSupport>)
                if (idle_) throw std::invalid_argument("Idle owns the pose and both anchors; reset the body to leave Idle mode");
            if constexpr (std::is_same_v<T,CreateInteractionSphere>)
                if (idle_ && !supportReady()) throw std::invalid_argument("Wait for Idle Ready before adding an object");
            if constexpr (std::is_same_v<T,SetCoordinate> || std::is_same_v<T,ResetCoordinates> ||
                std::is_same_v<T,SetDirectMode> || std::is_same_v<T,SetRoot> || std::is_same_v<T,ResetBody> ||
                std::is_same_v<T,StartReach> || std::is_same_v<T,RetargetReach> || std::is_same_v<T,CancelReach> ||
                std::is_same_v<T,SetCollisionScene> || std::is_same_v<T,SetHandClosure>)
                if (interaction_ && interaction_->locked() && !(std::is_same_v<T,ResetBody> && interaction_->observation().preparation))
                    throw std::invalid_argument("Interaction owns geometry; finish/cancel or release first");
            if constexpr (std::is_same_v<T,EnableSupport> || std::is_same_v<T,AlignSupport> || std::is_same_v<T,MoveSupportRoot>)
                if ((reach_ && reach_->anyActive()) || (interaction_ && interaction_->locked()))
                    throw std::invalid_argument("Support conflicts with active Reach/HandInteraction/Attached object");
            if constexpr (std::is_same_v<T,SetSupportSurface> || std::is_same_v<T,DisableSupport> || std::is_same_v<T,CancelSupportMotion> ||
                std::is_same_v<T,CreateInteractionSphere> || std::is_same_v<T,CreateInteractionBox> || std::is_same_v<T,DeleteInteractionObject>)
                if (interaction_ && interaction_->locked()) throw std::invalid_argument("Interaction owns support/scene/object");
            if constexpr (std::is_same_v<T,SetSupportSurface> || std::is_same_v<T,DisableSupport> || std::is_same_v<T,CancelSupportMotion> ||
                std::is_same_v<T,CreateInteractionSphere> || std::is_same_v<T,CreateInteractionBox> || std::is_same_v<T,DeleteInteractionObject>)
                if (support_ && support_->enabled() && reach_ && reach_->anyActive())
                    throw std::invalid_argument("Fixed-stance Reach owns frozen support/scene; wait for arm segment completion");
            if constexpr (std::is_same_v<T,SetCoordinate> || std::is_same_v<T,GraspObject> ||
                std::is_same_v<T,SetHandClosure> || std::is_same_v<T,SetCollisionScene>)
                if (support_ && support_->enabled()) throw std::invalid_argument("KinematicSupport owns geometry; disable support and wait for rest");
            if constexpr (std::is_same_v<T,MoveHeldObject> || std::is_same_v<T,ReleaseObject>)
                if (support_ && support_->enabled() && !interactionStanceValid())
                    throw std::invalid_argument("Held-object operation requires its unchanged two-support stance");
            if constexpr (std::is_same_v<T,StartReach> || std::is_same_v<T,RetargetReach>)
                if (support_ && support_->enabled() && !supportReady())
                    throw std::invalid_argument("Reach requires completed alignment and stationary, valid two-support Holding");
            if constexpr (std::is_same_v<T,StartIdle>)
            {
                const bool handBusy=interaction_ && (interaction_->object() || interaction_->locked());
                if (!support_ || idle_ || support_->enabled() || control_->enabled() ||
                    player_.state()!=PlaybackState::Stopped || environmentScene_ || handBusy || reach_->anyActive())
                    throw std::invalid_argument("Idle startup requires the calibrated Raphtalia bind pose and an empty scene");
                auto mode=std::make_unique<BodyIdle>(*control_,root_);
                support_->plant(mode->proposed(),matrix(root_),matrix(mode->root()));
                idle_=std::move(mode);
                control_->setEnabled(true);
                if (interaction_) interaction_->hand.setRelaxed(true,binding_->profile().supportsHandInteraction);
                commitIdlePose();
                rebuildCollision();
                invalidatePath("Idle stance planted");
                discontinuity_=true; // One-time setup. Idle/Ready changes preserve the pose history.
            }
            else if constexpr (std::is_same_v<T,SetIdleStance>)
            {
                if (!idle_ || idle_->observation().phase==IdlePhase::Fault)
                    throw std::invalid_argument("Active Idle controller required");
                const bool handBusy=interaction_ && (interaction_->object() || interaction_->locked());
                if (!value.ready && (reach_->anyActive() || handBusy))
                    throw std::invalid_argument("Idle resume requires resting arms and an empty scene");
                if (value.lookAt && !finite(*value.lookAt)) throw std::invalid_argument("Invalid Ready look point");
                const auto from=idle_->observation().phase;
                idle_->requestStance(value,*control_,root_);
                if (interaction_ && from==IdlePhase::Ready && idle_->observation().phase==IdlePhase::Resuming) {
                    interaction_->hand.fadeOut(ArmSide::Left);
                    interaction_->hand.fadeOut(ArmSide::Right);
                }
                if (idle_->observation().phase==IdlePhase::Resuming)
                    invalidatePath("Idle motion resumed");
            }
            else if constexpr (std::is_same_v<T,SetIdleHands>)
            {
                if (!interaction_ || !binding_->profile().supportsHandInteraction)
                    throw std::invalid_argument("Idle hands unavailable for this rig");
                const auto phase=idle_ ? idle_->observation().phase:IdlePhase::Disabled;
                if (phase!=IdlePhase::Idle && phase!=IdlePhase::Resuming)
                    throw std::invalid_argument("Idle hands require moving Idle");
                if (reach_->anyActive() || interaction_->locked() || interaction_->object())
                    throw std::invalid_argument("Idle hands require resting arms and an empty scene");
                auto& hand=interaction_->hand;
                if (!hand.ready(ArmSide::Left) || !hand.ready(ArmSide::Right))
                    throw std::invalid_argument("Hand trajectory active; wait for rest");
                for (const auto arm:{ArmSide::Left,ArmSide::Right}) {
                    if (value.open) hand.set(arm,0,true,HandGrip::Sphere);
                    else hand.fadeOut(arm);
                }
            }
            else if constexpr (std::is_same_v<T,SetSupportSurface> || std::is_same_v<T,EnableSupport> || std::is_same_v<T,AlignSupport> ||
                std::is_same_v<T,MoveSupportRoot> || std::is_same_v<T,CancelSupportMotion> || std::is_same_v<T,DisableSupport>)
            {
                if (!support_) throw std::invalid_argument("Calibrated leg support unavailable");
                if constexpr (std::is_same_v<T,SetSupportSurface>) {
                    (void)environmentObjects(environmentScene_,support_->enabled(),value.surface,interaction_ ? interaction_->freeCollider():std::nullopt);
                    support_->setSurface(value.surface);
                    if (support_->enabled()) rebuildCollision();
                }
                else if constexpr (std::is_same_v<T,EnableSupport>) {
                    (void)environmentObjects(environmentScene_,true,support_->observation().surface,interaction_ ? interaction_->freeCollider():std::nullopt);
                    support_->enable(matrix(root_)); rebuildCollision(); invalidatePath("Support enabled; previous arm certificates historical");
                }
                else if constexpr (std::is_same_v<T,AlignSupport>) support_->plan(commandId,epoch_,matrix(root_),std::nullopt);
                else if constexpr (std::is_same_v<T,MoveSupportRoot>) support_->plan(commandId,epoch_,matrix(root_),value.worldPosition);
                else if constexpr (std::is_same_v<T,CancelSupportMotion>) support_->cancel();
                else support_->cancel(true);
                if (supportFloorEnabled_!=support_->enabled()) rebuildCollision();
            }
            else if constexpr (std::is_same_v<T, SetCoordinate>)
            {
                if (!control_) throw std::invalid_argument("No calibrated body control");
                if (reach_->owns(value.joint)) throw std::invalid_argument("Coordinate owned by active reach; cancel and wait for stop");
                const float requested = value.radians + (value.relative ? control_->coordinate(value.joint,value.coordinate) : 0);
                const auto result = control_->setCoordinate(value.joint,value.coordinate,requested,value.policy);
                if (collisionScene_ && result.status!=CommandStatus::Rejected) { discontinuity_=true; invalidatePath("coordinate diagnostic teleport"); }
                return result.status == CommandStatus::Applied ? S::Applied :
                    result.status == CommandStatus::Clamped ? S::Clamped : S::Rejected;
            }
            else if constexpr (std::is_same_v<T, ResetCoordinates>)
            {
                if (!control_) throw std::invalid_argument("No calibrated body control");
                if (support_) support_->interrupt("Coordinates reset: explicit discontinuity");
                reach_->interrupt(ReachReason::CoordinatesReset);
                reachContexts_={};
                if (supportFloorEnabled_) rebuildCollision();
                invalidatePath("coordinates reset");
                control_->reset(); discontinuity_ = true;
            }
            else if constexpr (std::is_same_v<T, SetDirectMode>)
            {
                if (!control_) throw std::invalid_argument("No calibrated body control");
                if (control_->enabled()!=value.enabled || (support_ && support_->enabled())) { reach_->interrupt(ReachReason::ModeChanged); invalidatePath("mode changed"); }
                if (support_) support_->interrupt("Direct mode command: explicit discontinuity");
                reachContexts_={};
                if (supportFloorEnabled_) rebuildCollision();
                control_->setEnabled(value.enabled); discontinuity_ = true;
            }
            else if constexpr (std::is_same_v<T, SetRoot>)
            {
                const auto q = value.pose.rotation;
                if (!finite(value.pose.position) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
                    !std::isfinite(q.z) || !std::isfinite(q.w) || !std::isfinite(glm::length(q)) || glm::length(q) < 1e-8f)
                    throw std::invalid_argument("Invalid root pose");
                if (collisionScene_ && glm::length(value.pose.position)>100) throw std::invalid_argument("Collision mode supports root within 100 world metres");
                if (support_) support_->interrupt("Root teleport: explicit discontinuity");
                if (reach_) reach_->interrupt(ReachReason::RootChanged);
                reachContexts_={};
                if (supportFloorEnabled_) rebuildCollision();
                invalidatePath("root teleported");
                root_ = {value.pose.position, glm::normalize(q)};
                discontinuity_ = true; // SetRoot is a teleport, never a velocity-limited move.
            }
            else if constexpr (std::is_same_v<T, ResetBody>)
            {
                if (support_) support_->interrupt("ResetBody: explicit discontinuity / epoch change");
                idle_.reset(); idleView_.reset(); idleFocus_.reset(); idleViewApplied_=false;
                root_ = {};
                if (reach_) reach_->reset();
                if (interaction_ && interaction_->locked() && interaction_->observation().preparation) interaction_->abandonPreparation();
                reachContexts_={}; certificates_={};
                preparationSource_.reset(); preparationBase_.reset(); preparationObject_.reset(); consumedReach_={};
                if (interaction_) interaction_->resetFree(epoch_+1);
                if (supportFloorEnabled_) rebuildCollision();
                invalidatePath("body reset; scene retained");
                if (control_) { control_->reset(); control_->setEnabled(false); }
                eyes_.reset(); eyes_.setEnabled(initialEyes_);
                if (!asset_->animations().empty()) player_.selectClip(0);
                player_.setLooping(true); player_.stop();
                ++epoch_; seen_.clear(); nextId_ = 1;
                discontinuity_ = true;
            }
            else if constexpr (std::is_same_v<T, StartReach> || std::is_same_v<T, RetargetReach>)
            {
                if (!reach_) throw std::invalid_argument("No calibrated body control");
                const auto side=value.target.arm==ArmSide::Left ? 0u:1u;
                const auto savedContext=reachContexts_[side];
                if (support_ && support_->enabled() && !reach_->anyActive()) {
                    reachContexts_[side].reset(); reachContexts_[side]=validationContext(side);
                }
                checkingCommand_=commandId;
                const auto previousCheckCommand=pathCheck_.command;
                try {
                if constexpr (std::is_same_v<T, StartReach>) reach_->start(commandId,epoch_,value.target,matrix(root_),false,commandId);
                else reach_->start(value.action,epoch_,value.target,matrix(root_),true,commandId);
                } catch (const std::exception& error) {
                    reachContexts_[side]=savedContext;
                    if (collisionScene_ && pathCheck_.command==previousCheckCommand) {
                        pathCheck_={}; pathCheck_.command=commandId; pathCheck_.sceneVersion=sceneVersion_;
                        // Command/IK failures are separate from geometric validation.
                        pathCheck_.status=dynamic_cast<const ReachTargetUnreachable*>(&error) ? PathStatus::Unreachable:PathStatus::Rejected;
                    }
                    pathCheck_.detail=error.what();
                    checkingCommand_=0; throw;
                }
                if (reach_->observations()[side].collisionChecked) certificates_[side]=reachContexts_[side] ? reachContexts_[side]->collision.dependencies:geometryDependencies(side);
                preparationSource_.reset(); preparationBase_.reset(); preparationObject_.reset();
                checkingCommand_=0;
            }
            else if constexpr (std::is_same_v<T, SetCollisionScene>)
            {
                if (!reach_) throw std::invalid_argument("No calibrated body control");
                if (reach_->anyActive()) throw std::invalid_argument("Scene/settings change conflicts with certified active reach; wait for completion");
                validateCollisionSettings(value.settings);
                if (value.scene && (value.scene->version()<=sceneVersion_ || glm::length(root_.position)>100))
                    throw std::invalid_argument("Scene version must increase; root must be within 100 metres");
                if (value.scene) {
                    if (interaction_ && interaction_->object() && value.scene->objects().size()>=64)
                        throw std::invalid_argument("No scene slot for interactive object");
                    for (const auto& object:value.scene->objects()) {
                        if (object.id & (1ull<<63)) throw std::invalid_argument("Scene uses reserved interactive object namespace");
                        if (interaction_ && interaction_->object()) {
                            if (world::clearance(interaction_->object()->collider(),object).gap<=value.settings.margin+value.settings.numericSlack)
                                throw std::invalid_argument("Scene overlaps stationary interactive object");
                        }
                    }
                }
                environmentScene_=value.scene; collisionSettings_=value.settings;
                if (value.scene) sceneVersion_=value.scene->version()-1;
                rebuildCollision();
                discontinuity_=true;
            }
            else if constexpr (std::is_same_v<T,PrepareGrasp>)
            {
                if (!interaction_ || !supportReady() || !control_->enabled() || interaction_->locked() || reach_->anyActive())
                    throw std::invalid_argument("PrepareGrasp requires settled Reach and stationary two-support stance");
                if (value.arm!=ArmSide::Left && value.arm!=ArmSide::Right) throw std::invalid_argument("Invalid preparation arm");
                const auto side=value.arm==ArmSide::Left ? 0u:1u;
                const auto& r=reach_->observations()[side];
                if (!value.reach || value.reachEpoch!=epoch_ || r.action!=value.reach || r.epoch!=epoch_ ||
                    r.target.arm!=value.arm || r.state!=ReachState::Succeeded || r.cancellationPending ||
                    !r.collisionChecked || certificates_[side]!=geometryDependencies(side) ||
                    r.error>r.target.tolerance || (r.target.task==ReachTask::PositionAndOrientation && r.angularError>r.target.angularTolerance) ||
                    consumedReach_[side]==std::pair{value.reach,value.reachEpoch})
                    throw std::invalid_argument("Stale, consumed, unsettled or unchecked source Reach");
                if (!interaction_->object() || interaction_->object()->handle!=value.object ||
                    interaction_->object()->state!=ObjectState::Free || interaction_->object()->owner ||
                    !interaction_->hand.ready(ArmSide::Left) || !interaction_->hand.ready(ArmSide::Right))
                    throw std::invalid_argument("Preparation requires current Free object and idle hands");
                if (value.arm!=ArmSide::Left && std::holds_alternative<world::Box>(interaction_->object()->shape))
                    throw std::invalid_argument("Cube grip is calibrated for the left hand");
                if (value.arm!=ArmSide::Left && interaction_->object()->sphereGrasp==SphereGrasp::LeftPalmar)
                    throw std::invalid_argument("Palmar sphere grip is calibrated for the left hand");
                auto prospective=interaction_->collisionContext(); prospective.handEnvelopes[side]=true;
                prospective.contactHand=0; prospective.contactObject=0;
                auto check=interactionRest(value.arm,prospective);
                if (check.status!=PathStatus::Clear) {
                    pathCheck_=check; pathCheck_.command=commandId;
                    pathCheck_.detail="Prospective preparation envelope: "+pathCheck_.detail;
                    throw std::invalid_argument("Preparation opening envelope rejected: "+std::string(pathStatusName(check.status)));
                }
                auto base=makeValidationContext(side,prospective);
                preparationSource_=PreparationSource{r,current_.reachGeometry[side]}; preparationBase_=std::move(base);
                preparationEnvironment_=environmentScene_; preparationObject_=interaction_->object();
                interaction_->prepare(commandId,epoch_,value,std::move(check));
                consumedReach_[side]={value.reach,value.reachEpoch};
            }
            else if constexpr (std::is_same_v<T,ConfirmGrasp>)
            {
                if (!interaction_ || !interaction_->locked() || !supportReady())
                    throw std::invalid_argument("ConfirmGrasp requires an owned hand in stationary two-support Holding");
                const auto& i=interaction_->observation();
                if (!value.action || value.action!=i.action || value.epoch!=epoch_ || value.epoch!=i.epoch)
                    throw std::invalid_argument("Stale grasp preparation action or epoch");
                if (!i.preparation || i.phase!=InteractionPhase::ReadyToGrasp || !interactionStanceValid())
                    throw std::invalid_argument("ConfirmGrasp requires current ReadyToGrasp ownership and stance");
                const auto side=i.arm==ArmSide::Left ? 0u:1u;
                if (i.geometryCheck.status!=PathStatus::Clear || i.geometryCheck.dependencies!=geometryDependencies(side))
                    throw std::invalid_argument("ConfirmGrasp requires a current ReadyToGrasp geometry check");
                interaction_->confirm(commandId,value);
            }
            else if constexpr (std::is_same_v<T,CreateInteractionSphere> || std::is_same_v<T,CreateInteractionBox> || std::is_same_v<T,DeleteInteractionObject> ||
                std::is_same_v<T,GraspObject> || std::is_same_v<T,MoveHeldObject> || std::is_same_v<T,ReleaseObject> ||
                std::is_same_v<T,CancelInteraction> || std::is_same_v<T,SetHandClosure> || std::is_same_v<T,FinishGraspPreparation>)
            {
                if (!interaction_) throw std::invalid_argument("Hand profile unavailable for this rig");
                if constexpr (std::is_same_v<T,GraspObject> || std::is_same_v<T,SetHandClosure>)
                    if (!binding_->profile().supportsHandInteraction)
                        throw std::invalid_argument("This hand requires a prepared left grasp");
                if constexpr (std::is_same_v<T,CreateInteractionSphere> || std::is_same_v<T,CreateInteractionBox>) {
                    if (collisionScene_ && collisionScene_->objects().size()>=64)
                        throw std::invalid_argument("No scene slot for interactive object");
                    const double gap=collisionSettings_.margin+collisionSettings_.numericSlack;
                    interaction_->create(value,collisionScene_.get(),gap);
                }
                else if constexpr (std::is_same_v<T,DeleteInteractionObject>) interaction_->erase(value.object);
                else if constexpr (std::is_same_v<T,GraspObject>) {
                    interaction_->grasp(commandId,epoch_,value,matrix(root_));
                    preparationSource_.reset(); preparationBase_.reset(); preparationObject_.reset();
                }
                else if constexpr (std::is_same_v<T,MoveHeldObject>) interaction_->move(commandId,epoch_,value,matrix(root_));
                else if constexpr (std::is_same_v<T,ReleaseObject>) interaction_->release(commandId,epoch_,value.object);
                else if constexpr (std::is_same_v<T,CancelInteraction>) interaction_->cancel(value.action);
                else if constexpr (std::is_same_v<T,FinishGraspPreparation>) interaction_->finishPreparation(value.action);
                else {
                    if (!control_->enabled() || reach_->anyActive()) throw std::invalid_argument("Hand diagnostics require idle direct mode");
                    interaction_->hand.set(value.arm,value.closure,value.enabled,HandGrip::Sphere);
                }
            }
            else if constexpr (std::is_same_v<T, CancelReach>)
            {
                if (!reach_) throw std::invalid_argument("No calibrated body control");
                reach_->cancel(value.arm,value.action);
            }
            else if constexpr (std::is_same_v<T, ClipCommand>)
            {
                if (!std::isfinite(value.value)) throw std::invalid_argument("Non-finite clip command");
                switch (value.operation)
                {
                case ClipOperation::Select:
                    if (value.value < 0 || value.value >= static_cast<double>(asset_->animations().size()) ||
                        std::floor(value.value) != value.value) throw std::out_of_range("Invalid clip index");
                    player_.selectClip(static_cast<std::size_t>(value.value)); discontinuity_ = true; break;
                case ClipOperation::Play: player_.play(); discontinuity_ = true; break;
                case ClipOperation::Pause: player_.pause(); break;
                case ClipOperation::Stop: player_.stop(); discontinuity_ = true; break;
                case ClipOperation::Seek: player_.seek(value.value); discontinuity_ = true; break;
                case ClipOperation::Loop: player_.setLooping(value.value != 0); break;
                case ClipOperation::TogglePlay:
                    if (player_.state() == PlaybackState::Playing) player_.pause();
                    else { player_.play(); discontinuity_ = true; } break;
                case ClipOperation::ToggleLoop: player_.setLooping(!player_.looping()); break;
                case ClipOperation::Step:
                    player_.pause(); player_.seek(player_.timeSeconds()+value.value); discontinuity_ = true; break;
                case ClipOperation::Next:
                    if (value.value != 1 && value.value != -1) throw std::invalid_argument("Invalid clip direction");
                    if (!asset_->animations().empty())
                    {
                        const auto count = asset_->animations().size();
                        player_.selectClip((player_.clipIndex() + (value.value > 0 ? 1 : count-1)) % count);
                        player_.play(); discontinuity_ = true;
                    }
                    break;
                default: throw std::invalid_argument("Unknown clip operation");
                }
            }
            else if constexpr (std::is_same_v<T, EyeCommand>)
            {
                if (!finite(value.value)) throw std::invalid_argument("Non-finite eye command");
                auto& behavior = eyes_.behavior();
                switch (value.operation)
                {
                case EyeOperation::Enable: eyes_.setEnabled(value.value.x != 0); discontinuity_ = true; break;
                case EyeOperation::Natural:
                    eyes_.setEnabled(true); eyes_.clearTargetPoint(); behavior.releaseBlink(); behavior.releaseGaze();
                    behavior.setAutoBlink(true); behavior.setAutoGaze(true);
                    if (EyePoseLayer::authoredEyes(player_.clip())) player_.stop();
                    discontinuity_ = true; break;
                case EyeOperation::AutoBlink: behavior.setAutoBlink(!behavior.autoBlink()); break;
                case EyeOperation::AutoGaze: behavior.setAutoGaze(!behavior.autoGaze()); break;
                case EyeOperation::Blink: behavior.triggerBlink(value.value.x != 0,value.value.y != 0); break;
                case EyeOperation::Gaze: eyes_.clearTargetPoint(); behavior.setGazeDegrees(glm::vec2{value.value}); break;
                case EyeOperation::Neutral: eyes_.clearTargetPoint(); behavior.neutral(); break;
                case EyeOperation::Target:
                    if (eyes_.hasTargetPoint()) eyes_.clearTargetPoint(); else eyes_.setTargetPoint(value.value); break;
                case EyeOperation::ClearTarget: eyes_.clearTargetPoint(); break;
                case EyeOperation::ResetSeed: behavior.reset(); discontinuity_ = true; break;
                case EyeOperation::BlinkInterval:
                {
                    auto settings = behavior.settings();
                    settings.blinkMeanSeconds = std::clamp(settings.blinkMeanSeconds+value.value.x,1.0,15.0);
                    behavior.setSettings(settings); break;
                }
                case EyeOperation::ManualBlink: behavior.setBlink(value.value.x,value.value.y); discontinuity_ = true; break;
                default: throw std::invalid_argument("Unknown eye operation");
                }
            }
            return S::Applied;
        }, operation);
    }
    void BodyInstance::step()
    {
        if (tick_ == std::numeric_limits<std::uint64_t>::max()) throw std::overflow_error("Body tick exhausted");
        previous_ = current_; ++tick_; results_.clear(); discontinuity_ = false;
        if (idleViewApplied_ && !idleView_ && !idleFocus_) {
            eyes_.clearTargetPoint();
            idleViewApplied_=false;
        }
        if (reach_) reach_->clearEvents();
        if (interaction_) interaction_->beginTick();
        if (support_) support_->beginTick();
        if (reach_) for (std::size_t s=0;s<2;++s) {
            const auto state=reach_->observations()[s].state;
            if (state!=ReachState::Planning && state!=ReachState::Moving && state!=ReachState::Settling) reachContexts_[s].reset();
        }
        std::sort(commands_.begin(),commands_.end(),[](const auto& a,const auto& b) {
            return a.tick != b.tick ? a.tick < b.tick : a.id < b.id; });
        std::vector<BodyCommand> due;
        const auto end = std::find_if(commands_.begin(),commands_.end(),[&](const auto& c) { return c.tick > tick_; });
        due.assign(commands_.begin(),end); commands_.erase(commands_.begin(),end);
        for (std::size_t i = 0; i < due.size(); ++i)
        {
            const auto& command = due[i];
            try
            {
                const auto status = apply(command.operation,command.id);
                results_.push_back({command.id,tick_,status,status == BodyCommandStatus::Rejected ? "joint limit" : "",command.epoch});
            }
            catch (const std::exception& error)
            { results_.push_back({command.id,tick_,BodyCommandStatus::Rejected,error.what(),command.epoch}); }
            if (command.epoch != epoch_)
            {
                const auto cancel = [&](const auto& c) { results_.push_back({c.id,tick_,BodyCommandStatus::Cancelled,"instance reset",c.epoch}); };
                for (++i; i < due.size(); ++i) cancel(due[i]);
                for (const auto& c : commands_) cancel(c);
                commands_.clear(); break;
            }
        }
        // Commands take effect at the beginning of the interval ending at tick_.
        const auto clipTimeBefore = player_.timeSeconds();
        if (interaction_) interaction_->hand.advance();
        if (reach_) reach_->advance(tick_);
        if (support_) support_->advance(root_.position);
        if (support_ && supportFloorEnabled_!=support_->enabled()) rebuildCollision();
        if (idle_ && idle_->advance(*support_,idleView_)) commitIdlePose();
        applyIdleView();
        player_.update(runtime::BodyStepSeconds);
        if (support_) support_->measure(player_.globalTransforms(),matrix(root_));
        if (reach_) reach_->measure(player_.globalTransforms(),matrix(root_));
        if (interaction_) interaction_->advance(player_.globalTransforms(),matrix(root_));
        if ((!control_ || !control_->enabled()) && player_.timeSeconds() < clipTimeBefore)
            discontinuity_ = true; // Loop seam: no blending across the end/start cut.
        capture();
        if (discontinuity_) collapseHistory();
    }
    void BodyInstance::capture()
    {
        current_.tick = tick_; current_.epoch = epoch_;
        current_.time = static_cast<double>(tick_) * runtime::BodyStepSeconds;
        current_.root = root_; current_.clipTime = player_.timeSeconds(); current_.clipIndex = player_.clipIndex();
        current_.playback = player_.state(); current_.direct = control_ && control_->enabled();
        current_.eyesEnabled = eyes_.enabled(); current_.eyes = eyes_.behavior().output();
        current_.idle=idle_ ? idle_->observation():IdleObservation{};
        current_.collisionScene=collisionScene_; current_.collisionSettings=collisionSettings_; current_.pathCheck=pathCheck_;
        if (reach_) current_.reaches = reach_->observations();
        if (reach_) for (std::size_t s=0;s<2;++s) {
            const auto& o=current_.reaches[s];
            const bool active=o.state==ReachState::Planning || o.state==ReachState::Moving || o.state==ReachState::Settling;
            if (active && o.collisionChecked && reachContexts_[s]) certificates_[s]=reachContexts_[s]->collision.dependencies;
            else if (active && o.collisionChecked && o.route.segmentCount) certificates_[s]=o.route.segmentChecks[0].dependencies;
            auto& g=current_.reachGeometry[s]; g.certificate=certificates_[s]; g.current=geometryDependencies(s);
            g.dependenciesMatch=g.certificate.calibration!=0 && g.certificate==g.current;
            // A replacement proposal clears collisionChecked while the admitted
            // old segment still executes. Its separate certificate stays current.
            g.executable=active && g.dependenciesMatch && (o.collisionChecked || o.state==ReachState::Moving || o.state==ReachState::Settling);
            g.contextBytes=reachContexts_[s] ? sizeof(ReachValidationContext)+reachContexts_[s]->control.coordinates().size()*sizeof(glm::vec3)+
                reachContexts_[s]->collision.fixedLowerForms.capacity()*sizeof(BodyCollider):0;
            g.preparationMicroseconds=reachContexts_[s] ? reachContexts_[s]->preparationMicroseconds:0;
        }
        if (support_) current_.support=support_->observation();
        if (interaction_) {
            current_.hands=interaction_->hand.states(); current_.object=interaction_->object(); current_.interaction=interaction_->observation();
            const auto collision=interaction_->collisionContext(); current_.interaction.contactHand=collision.contactHand; current_.interaction.contactObject=collision.contactObject;
        }
        current_.armOwners={}; current_.preparationReach={}; current_.preparationGeometry={};
        if (reach_) for (std::size_t s=0;s<2;++s) {
            const auto state=reach_->observations()[s].state;
            if (state==ReachState::Planning || state==ReachState::Moving || state==ReachState::Settling) current_.armOwners[s]=ArmOwner::Reach;
        }
        if (interaction_ && interaction_->locked()) current_.armOwners[interaction_->observation().arm==ArmSide::Left ? 0:1]=
            interaction_->observation().preparation ? ArmOwner::GraspPreparation:ArmOwner::HandInteraction;
        if (preparationSource_) {
            const auto s=preparationSource_->reach.target.arm==ArmSide::Left ? 0u:1u;
            current_.preparationReach=current_.reaches[s]; current_.preparationGeometry=current_.reachGeometry[s];
            current_.reaches[s]=preparationSource_->reach; current_.reachGeometry[s]=preparationSource_->geometry;
            auto& g=current_.reachGeometry[s]; g.current=geometryDependencies(s); g.dependenciesMatch=g.certificate==g.current; g.executable=false;
            current_.interaction.geometryCurrent=interactionStanceValid() && current_.interaction.geometryCheck.status==PathStatus::Clear &&
                current_.interaction.geometryCheck.dependencies==geometryDependencies(s);
        }
        if (control_) current_.coordinates.assign(control_->coordinates().begin(),control_->coordinates().end());
        std::fill(current_.animated.begin(),current_.animated.end(),false);
        if (!current_.direct && player_.state() != PlaybackState::Stopped && player_.clip())
        {
            animation::sampleAnimation(asset_->skeleton(),*player_.clip(),player_.timeSeconds(),current_.pose.locals,current_.components);
            for (const auto& channel : player_.clip()->channels)
                current_.animated[channel.nodeIndex] = !channel.translations.empty() || !channel.rotations.empty() || !channel.scales.empty();
        }
        std::copy(player_.localTransforms().begin(),player_.localTransforms().end(),current_.pose.locals.begin());
        std::copy(player_.globalTransforms().begin(),player_.globalTransforms().end(),current_.pose.globals.begin());
        std::copy(player_.palette().begin(),player_.palette().end(),current_.pose.palette.begin());
    }
    void BodyInstance::collapseHistory() { previous_ = current_; }
    glm::mat4 BodyInstance::resourceRoot(const RootPose& root) const
    {
        const auto bodyFromResource = binding_ ? binding_->profile().bodyFromResource : glm::mat4{1};
        return glm::inverse(bodyFromResource) * matrix(root) * bodyFromResource;
    }
    BodyDisplay BodyInstance::display(double alpha) const
    {
        if (!std::isfinite(alpha) || alpha < 0 || alpha > 1) throw std::invalid_argument("Invalid display fraction");
        BodyDisplay result(asset_->skeleton());
        result.reaches=current_.reaches; result.support=current_.support;
        result.reachGeometry=current_.reachGeometry;
        result.armOwners=current_.armOwners; result.preparationReach=current_.preparationReach; result.preparationGeometry=current_.preparationGeometry;
        result.hands=current_.hands; result.interaction=current_.interaction;
        result.collisionScene=current_.collisionScene; result.pathCheck=current_.pathCheck;
        result.fromTick = previous_.tick; result.toTick = current_.tick;
        result.direct = current_.direct;
        result.coordinates = current_.coordinates;
        result.time = previous_.time + (current_.time-previous_.time)*alpha;
        const auto weight = static_cast<float>(alpha);
        result.root = {glm::mix(previous_.root.position,current_.root.position,weight),
            glm::normalize(glm::slerp(previous_.root.rotation,current_.root.rotation,weight))};
        for (std::size_t i = 0; i < result.coordinates.size(); ++i)
            result.coordinates[i] = glm::mix(previous_.coordinates[i],current_.coordinates[i],weight);
        if (alpha == 0 || alpha == 1 || previous_.tick == current_.tick)
        {
            const auto& selected = alpha == 0 ? previous_ : current_;
            result.pose = selected.pose; result.root = selected.root; result.coordinates = selected.coordinates;
            result.support=selected.support;
            result.reachGeometry=selected.reachGeometry;
            result.armOwners=selected.armOwners; result.preparationReach=selected.preparationReach; result.preparationGeometry=selected.preparationGeometry;
            result.hands=selected.hands; result.interaction=selected.interaction; result.reaches=selected.reaches;
            result.collisionScene=selected.collisionScene; result.pathCheck=selected.pathCheck; displayObject(result,selected);
            fillDisplayColliders(result);
            return result;
        }
        animation::setBindPose(asset_->skeleton(),result.pose.locals);
        if (current_.direct)
        {
            control_->applyCoordinates(result.pose.locals,result.coordinates);
        }
        else
            for (std::size_t i = 0; i < current_.animated.size(); ++i)
                if (current_.animated[i])
                {
                    const auto& a = previous_.components[i]; const auto& b = current_.components[i];
                    result.pose.locals[i] = glm::translate(glm::mat4{1},glm::mix(a.translation,b.translation,weight)) *
                        glm::mat4_cast(glm::normalize(glm::slerp(a.rotation,b.rotation,weight))) *
                        glm::scale(glm::mat4{1},glm::mix(a.scale,b.scale,weight));
                }
        if (interaction_ && current_.direct) {
            for (std::size_t k=0;k<2;++k) {
                result.hands[k].closure=glm::mix(previous_.hands[k].closure,current_.hands[k].closure,weight);
                result.hands[k].blend=glm::mix(previous_.hands[k].blend,current_.hands[k].blend,weight);
                const auto& a=previous_.hands[k].articulated;
                const auto& b=current_.hands[k].articulated;
                if (a || b) {
                    const auto open=k==0 ? interaction_->hand.leftOpen():openHandPose();
                    result.hands[k].articulated=mixHandPose(a.value_or(open),b.value_or(open),weight);
                }
            }
            interaction_->hand.apply(result.pose.locals,result.hands);
        }
        const render::EyeBehaviorOutput output{glm::mix(previous_.eyes.gazeDegrees,current_.eyes.gazeDegrees,weight),
            glm::mix(previous_.eyes.blinkLeft,current_.eyes.blinkLeft,weight),
            glm::mix(previous_.eyes.blinkRight,current_.eyes.blinkRight,weight)};
        const auto* base = current_.direct || current_.playback == PlaybackState::Stopped ? nullptr : player_.clip();
        eyes_.applyOutput(result.pose.locals,base,output);
        animation::computeGlobalTransforms(asset_->skeleton(),result.pose.locals,result.pose.globals);
        animation::buildSkinningPalette(asset_->skeleton(),result.pose.globals,result.pose.palette);
        if (support_) result.support=support_->displayObservation(result.support,result.pose.globals,matrix(result.root));
        displayObject(result,current_);
        fillDisplayColliders(result);
        return result;
    }
}
