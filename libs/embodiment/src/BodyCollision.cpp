#include "julia/embodiment/BodyCollision.hpp"
#include "ArmLayout.hpp"
#include "HandSphereContact.hpp"
#include "julia/animation/Pose.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

namespace julia::embodiment
{
    namespace
    {
        const std::array<ColliderCalibration,9> calibration{{
            {1,SegmentId::LeftUpperArm,JointId::LeftShoulder,JointId::LeftElbow,.16f,.90f,.032f},
            {2,SegmentId::LeftForearm,JointId::LeftElbow,JointId::LeftWrist,.10f,.92f,.027f},
            {3,SegmentId::LeftHand,JointId::LeftWrist,JointId::LeftWrist,0,0,.032f,{0,.025f,0},{0,.105f,0}},
            {4,SegmentId::RightUpperArm,JointId::RightShoulder,JointId::RightElbow,.16f,.90f,.032f},
            {5,SegmentId::RightForearm,JointId::RightElbow,JointId::RightWrist,.10f,.92f,.027f},
            {6,SegmentId::RightHand,JointId::RightWrist,JointId::RightWrist,0,0,.032f,{0,.025f,0},{0,.105f,0}},
            {7,SegmentId::Chest,JointId::Pelvis,JointId::Chest,0,1,.070f},
            {8,SegmentId::Neck,JointId::Neck,JointId::Head,0,1,.035f},
            {9,SegmentId::Head,JointId::Head,JointId::Head,0,0,.075f,{0,.035f,0},{0,.120f,0}}
        }};
    }
    const char* pathStatusName(PathStatus s)
    {
        switch(s) {
        case PathStatus::Disabled:return "disabled"; case PathStatus::Clear:return "clear";
        case PathStatus::Blocked:return "blocked path/clearance"; case PathStatus::InitialIntersection:return "initial intersection";
        case PathStatus::Incomplete:return "verification budget/depth exhausted"; case PathStatus::Unreachable:return "IK target unreachable (local result)";
        case PathStatus::Rejected:return "command rejected";
        case PathStatus::NotChecked:return "no proposed path checked"; case PathStatus::Invalidated:return "certificate invalidated by geometry discontinuity";
        } return "unknown";
    }
    std::span<const ColliderCalibration> bodyColliderCalibration() { return calibration; }
    std::vector<BodyCollider> bodyColliders(const BodyRigBinding& b,std::span<const glm::mat4> globals,const glm::mat4& world)
    {
        std::vector<BodyCollider> result; result.reserve(calibration.size());
        for (const auto& c:calibration)
        {
            const auto f=b.jointFrame(c.first,globals),g=b.jointFrame(c.second,globals);
            glm::vec3 a,bp;
            if (c.first==c.second) { a=glm::vec3{f*glm::vec4{c.localA,1}}; bp=glm::vec3{f*glm::vec4{c.localB,1}}; }
            else { a=glm::mix(glm::vec3{f[3]},glm::vec3{g[3]},c.from); bp=glm::mix(glm::vec3{f[3]},glm::vec3{g[3]},c.to); }
            result.push_back({c.id,c.segment,{glm::dvec3{world*glm::vec4{a,1}},glm::dvec3{world*glm::vec4{bp,1}},c.radius}});
        }
        return result;
    }
    bool checksSelfPair(std::uint32_t a,std::uint32_t b)
    {
        if (a>b) std::swap(a,b);
        if (a==b || a>=7) return false; // Torso/neck/head form a joined fixed assembly.
        if ((a==1 && b==2) || (a==2 && b==3) || (a==4 && b==5) || (a==5 && b==6)) return false;
        return true; // Upper/hand, opposite arms, and every arm vs torso/neck/head.
    }
    void validateCollisionSettings(const CollisionSettings& s)
    {
        if (!std::isfinite(s.margin) || s.margin<0 || s.margin>.05 || !std::isfinite(s.numericSlack) || s.numericSlack<.00003 || s.numericSlack>.001 ||
            !s.maxPoses || s.maxPoses>100000 || !s.maxQueries || s.maxQueries>2000000 || s.maxDepth>24)
            throw std::invalid_argument("Invalid collision tolerance/budget");
    }
    struct ArmPathCheckJob::Impl
    {
        struct Interval
        {
            ArmCoordinates a{}, b{};
            double lo = 0, hi = 0;
            unsigned depth = 0;
        };
        struct Pair { std::size_t first, second; bool sceneObject; };
        enum class Phase { Initial, Intervals, Final, Done };
        const BodyRigBinding& binding;
        DirectBodyControl scratch;
        animation::Pose pose;
        world::CollisionScene scene;
        CollisionSettings settings;
        CollisionContext context;
        glm::mat4 world;
        std::vector<ArmCoordinates> path;
        ArmLayout arm;
        std::vector<Pair> pairs;
        std::vector<BodyCollider> forms;
        world::SceneObject payload;
        std::vector<Interval> stack;
        PathCheck out;
        Phase phase = Phase::Initial;
        std::size_t side, nextTick = 1, pair = 0;
        bool evaluating = false, contactNeedsSubdivision = false;
        Interval current;
        ArmCoordinates midpoint{};
        double radius = 0, gap = 0, displacement = 0, traceLastTick = -1e6;

        Impl(const DirectBodyControl& control,std::size_t sideIndex,std::span<const ArmCoordinates> coordinates,
            const glm::mat4& root,const world::CollisionScene& collisionScene,const CollisionSettings& collisionSettings,CollisionContext collisionContext)
            :binding(control.binding()),scratch(binding),pose(binding.asset().skeleton()),
             scene(collisionScene.version(),std::vector<world::SceneObject>(collisionScene.objects().begin(),collisionScene.objects().end())),
             settings(collisionSettings),context(std::move(collisionContext)),world(root),path(coordinates.begin(),coordinates.end()),
             arm(binding,sideIndex),side(sideIndex)
        {
            validateCollisionSettings(settings);
            if (side>1 || path.empty() || !control.enabled()) throw std::invalid_argument("Invalid direct arm path");
            // Same proper rigid metric root and numerical model as synchronous 6A.
            const auto rootDistance=glm::length(glm::vec3{world[3]});
            if (!std::isfinite(rootDistance) || rootDistance>100)
                throw std::invalid_argument("Collision root exceeds supported metric range");
            for (int a=0;a<4;++a) for (int b=0;b<4;++b)
                if (!std::isfinite(world[a][b])) throw std::invalid_argument("Nonfinite collision root");
            const glm::mat3 rotation{world}; const auto gram=glm::transpose(rotation)*rotation;
            for (int a=0;a<3;++a) for (int b=0;b<3;++b)
                if (std::abs(gram[a][b]-(a==b ? 1.f:0.f))>1e-5f) throw std::invalid_argument("Collision root must be rigid");
            if (glm::determinant(rotation)<0 || std::abs(world[0][3])+std::abs(world[1][3])+std::abs(world[2][3])+std::abs(world[3][3]-1)>1e-6f)
                throw std::invalid_argument("Collision root must be proper affine rigid");
            scratch.setEnabled(true);
            const auto& profile=binding.profile();
            for (const auto& j:profile.joints) for (std::size_t k=0;k<j.coordinates.size();++k)
                scratch.setCoordinate(j.id,k,control.coordinate(j.id,k));
            const auto frame=[&](JointId id) { return profile.joints[binding.jointIndex(id)].frameInBodyBind; };
            const auto& handCalibration=calibration[side*3+2];
            const auto ids=armJoints(side);
            const double armLength=glm::length(glm::vec3{frame(ids[1])[3]-frame(ids[0])[3]})+
                glm::length(glm::vec3{frame(ids[2])[3]-frame(ids[1])[3]});
            radius=armLength+std::max(glm::length(handCalibration.localA),glm::length(handCalibration.localB))+.000001;
            const auto findEffector=[&](EffectorId id) {
                return std::find_if(profile.effectors.begin(),profile.effectors.end(),[&](const auto& f) { return f.id==id; });
            };
            if (context.contactHand && context.contactHand!=side*3+3)
                throw std::invalid_argument("Contact permission belongs to a different hand");
            if (context.contactObject && !context.contactHand) throw std::invalid_argument("Contact object requires named hand");
            if (context.openHand) {
                const auto target=std::ranges::find(scene.objects(),context.contactObject,&world::SceneObject::id);
                if (side!=0 || context.carried || target==scene.objects().end() ||
                    !(std::holds_alternative<world::Sphere>(target->shape) ||
                      (profile.leftCube && std::holds_alternative<world::Box>(target->shape) &&
                       std::get<world::Box>(target->shape).halfExtent==glm::dvec3{InteractionCubeHalfExtent})))
                    throw std::invalid_argument("Open hand surface requires a calibrated free object");
                radius=std::max(radius,armLength+context.openHand->radius()+.000001);
            }
            if (context.fixedLowerForms.size()>7) throw std::invalid_argument("Fixed stance supports up to seven lower forms");
            for (const auto& permission:context.soleContacts) if (permission.first &&
                ((permission.first!=14 && permission.first!=17) || permission.second!=SupportFloorObject))
                throw std::invalid_argument("Only a named shoe/canonical support floor pair may be exempt");
            for (std::size_t k=0;k<context.fixedLowerForms.size();++k) {
                const auto& form=context.fixedLowerForms[k]; const auto& c=form.capsule;
                if (!std::isfinite(c.radius) || c.radius<=0 || c.radius>.25 || !std::isfinite(glm::length(c.a)) || !std::isfinite(glm::length(c.b)))
                    throw std::invalid_argument("Invalid frozen lower-body capsule");
                for (std::size_t j=0;j<k;++j) if (context.fixedLowerForms[j].id==form.id) throw std::invalid_argument("Duplicate lower-body form ID");
            }
            if (context.handEnvelopes[side]) radius+=.10; // Bounds the enlarged proxy, not the full skinned mesh.
            // The open skin has its own bound and distance query. Only the
            // legacy proximity allowance below needs a generic Grip frame.
            if (context.contactObject && !context.carried && !context.openHand) {
                const auto e=findEffector(side==0 ? EffectorId::LeftGrip:EffectorId::RightGrip);
                if (e==profile.effectors.end()) throw std::invalid_argument("Contact requires calibrated grip");
                radius=std::max(radius,armLength+glm::length(glm::vec3{e->frameInBodyBind[3]-frame(ids[2])[3]})+.000001);
            }
            if (context.carried)
            {
                const auto& c=*context.carried;
                const auto e=findEffector(c.effector);
                const auto effect=static_cast<unsigned>(c.effector);
                double extent=0;
                if (const auto* sphere=std::get_if<world::Sphere>(&c.shape)) {
                    extent=sphere->radius;
                    payload.shape=*sphere;
                } else {
                    const auto& box=std::get<world::Box>(c.shape);
                    if (glm::any(glm::lessThanEqual(box.halfExtent,glm::dvec3{0})))
                        throw std::invalid_argument("Invalid carried box extent");
                    extent=glm::length(box.halfExtent);
                    payload.shape=box;
                }
                payload.id=c.object;
                const bool onArm=(effect>=side*4 && effect<=side*4+2) || (side==0 && c.effector==EffectorId::LeftSphereGrip);
                if (e==profile.effectors.end() || !onArm || !c.object ||
                    context.contactHand!=side*3+3 || !std::isfinite(extent) || extent<=0 || extent>.05 ||
                    (context.contactObject && context.contactObject!=c.object) ||
                    glm::length(glm::vec3{c.effectorFromObject[3]})>1)
                    throw std::invalid_argument("Invalid carried object");
                if (std::any_of(scene.objects().begin(),scene.objects().end(),[&](const auto& o) { return o.id==c.object; }))
                    throw std::invalid_argument("Carried object also has a scene collider");
                const auto gramAttachment=glm::transpose(glm::mat3{c.effectorFromObject})*glm::mat3{c.effectorFromObject};
                for (int a=0;a<4;++a) for (int b=0;b<4;++b)
                    if (!std::isfinite(c.effectorFromObject[a][b])) throw std::invalid_argument("Nonfinite attachment transform");
                for (int a=0;a<3;++a) for (int b=0;b<3;++b)
                    if (std::abs(gramAttachment[a][b]-(a==b ? 1.f:0.f))>1e-5f) throw std::invalid_argument("Attachment must be rigid");
                if (glm::determinant(glm::mat3{c.effectorFromObject})<0 || std::abs(c.effectorFromObject[0][3])+
                    std::abs(c.effectorFromObject[1][3])+std::abs(c.effectorFromObject[2][3])+std::abs(c.effectorFromObject[3][3]-1)>1e-6f)
                    throw std::invalid_argument("Attachment must be proper affine rigid");
                // Bound every payload point under each joint rotation. For a
                // box the final term reaches the farthest corner from its centre.
                radius=std::max(radius,armLength+glm::length(glm::vec3{e->frameInBodyBind[3]-frame(ids[2])[3]})+
                    glm::length(glm::vec3{c.effectorFromObject[3]})+extent+.000001);
            }
            const auto checksSceneObject=[&](const world::SceneObject& o) {
                return o.id==SupportFloorObject || (o.id & (1ull<<63)) || world::interacts(settings.bodyFilter,o.filter);
            };
            // Preserve exact pair order and filtering, including all fixed-body pairs.
            for (std::size_t i=0;i<calibration.size();++i)
            {
                for (std::size_t j=0;j<scene.objects().size();++j)
                    if (checksSceneObject(scene.objects()[j])) pairs.push_back({i,j,true});
                for (std::size_t j=i+1;j<calibration.size();++j)
                    if (checksSelfPair(calibration[i].id,calibration[j].id)) pairs.push_back({i,j,false});
            }
            for (std::size_t k=0;k<context.fixedLowerForms.size();++k) {
                const auto lower=calibration.size()+k;
                const auto id=context.fixedLowerForms[k].id;
                if (id<11 || id>17) throw std::invalid_argument("Lower body form ID outside reserved 11..17");
                for (std::size_t j=side*3;j<side*3+3;++j) pairs.push_back({j,lower,false});
                for (std::size_t j=0;j<scene.objects().size();++j) {
                    const auto object=scene.objects()[j].id;
                    const bool contact=std::find(context.soleContacts.begin(),context.soleContacts.end(),std::pair{id,object})!=context.soleContacts.end();
                    if (!contact && checksSceneObject(scene.objects()[j])) pairs.push_back({lower,j,true});
                }
            }
            if (context.carried)
            {
                const auto payloadIndex=calibration.size()+context.fixedLowerForms.size();
                for (std::size_t j=0;j<scene.objects().size();++j)
                    if (checksSceneObject(scene.objects()[j])) pairs.push_back({payloadIndex,j,true});
                for (std::size_t j=0;j<payloadIndex;++j)
                    if (j>=calibration.size() || calibration[j].id!=context.contactHand) pairs.push_back({payloadIndex,j,false});
            }
            out.dependencies=context.dependencies;
            out.status=PathStatus::NotChecked; out.detail="verification paused"; out.sceneVersion=scene.version(); out.trace.reserve(128);
            forms.reserve(calibration.size()+context.fixedLowerForms.size()); stack.reserve(settings.maxDepth+1);
            out.scratchBytes=sizeof(Impl)+path.capacity()*sizeof(ArmCoordinates)+pose.locals.capacity()*sizeof(glm::mat4)+
                pose.globals.capacity()*sizeof(glm::mat4)+pose.palette.capacity()*sizeof(glm::mat4)+out.trace.capacity()*sizeof(std::array<glm::vec3,3>)+
                forms.capacity()*sizeof(BodyCollider)+pairs.capacity()*sizeof(Pair)+stack.capacity()*sizeof(Interval)+
                scene.objects().capacity()*sizeof(world::SceneObject)+scratch.coordinates().size()*sizeof(glm::vec3)+context.fixedLowerForms.capacity()*sizeof(BodyCollider);
        }
        void finish(PathStatus status,const char* detail="")
        {
            out.status=status; out.detail=detail; phase=Phase::Done; evaluating=false;
            if (status==PathStatus::Clear) { out.fromTick=0; out.toTick=static_cast<double>(path.size()-1); }
        }
        bool beginPose(const ArmCoordinates& q,double lo,double hi)
        {
            out.fromTick=lo; out.toTick=hi;
            if (out.poses>=settings.maxPoses) { finish(PathStatus::Incomplete,"pose budget exhausted"); return false; }
            ++out.poses;
            arm.apply(scratch,q);
            scratch.apply(pose.locals); animation::computeGlobalTransforms(binding.asset().skeleton(),pose.locals,pose.globals);
            forms=bodyColliders(binding,pose.globals,world);
            forms.insert(forms.end(),context.fixedLowerForms.begin(),context.fixedLowerForms.end());
            for (std::size_t handSide=0;handSide<2;++handSide) if (context.handEnvelopes[handSide])
            {
                const auto f=world*binding.jointFrame(handSide==0 ? JointId::LeftWrist:JointId::RightWrist,pose.globals);
                forms[handSide*3+2].capsule={glm::dvec3{f*glm::vec4{0,.025f,0,1}},glm::dvec3{f*glm::vec4{0,.160f,0,1}},.045};
            }
            if (context.carried)
            {
                const auto& c=*context.carried;
                const auto frame=world*binding.effectorFrame(c.effector,pose.globals)*c.effectorFromObject;
                payload.position=glm::dvec3{frame[3]};
                if (std::holds_alternative<world::Box>(payload.shape))
                    payload.rotation=glm::normalize(glm::quat_cast(glm::dmat3{frame}));
            }
            if (out.trace.size()<128 && lo-traceLastTick>=std::max(1.0,static_cast<double>(path.size())/120.0))
            {
                std::array<glm::vec3,3> trace{};
                for (std::size_t k=0;k<3;++k) { const auto& c=forms[side*3+k].capsule; trace[k]=glm::vec3{(c.a+c.b)*.5}; }
                out.trace.push_back(trace); traceLastTick=lo;
            }
            pair=0; gap=std::numeric_limits<double>::infinity(); contactNeedsSubdivision=false; evaluating=true;
            return true;
        }
        world::Clearance pairClearance(const Pair& p) const
        {
            if (p.first<forms.size()) {
                if (context.openHand && p.sceneObject && forms[p.first].id==context.contactHand &&
                    scene.objects()[p.second].id==context.contactObject) {
                    const auto& target=scene.objects()[p.second];
                    const auto wrist=world*binding.jointFrame(JointId::LeftWrist,pose.globals);
                    if (std::holds_alternative<world::Box>(target.shape)) {
                        const auto cube=rigidMatrix({glm::vec3{target.position},glm::quat{target.rotation}});
                        const auto [a,b]=context.openHand->nearestCube(glm::inverse(cube)*wrist);
                        const auto delta=glm::dmat3{cube}*glm::dvec3{a-b};
                        const double distance=glm::length(delta);
                        const auto point=glm::dvec3{cube*glm::vec4{a,1}};
                        return {distance,point,point-delta,distance>0 ? delta/distance:glm::dvec3{1,0,0}};
                    }
                    const auto& sphere=target;
                    const auto center=glm::vec3{glm::inverse(wrist)*glm::vec4{glm::vec3{sphere.position},1}};
                    const auto nearest=context.openHand->closestPoint(center);
                    const auto point=glm::dvec3{wrist*glm::vec4{nearest,1}};
                    const auto delta=point-sphere.position;
                    const double distance=glm::length(delta), r=std::get<world::Sphere>(sphere.shape).radius;
                    const auto normal=distance>0 ? delta/distance:glm::dvec3{1,0,0};
                    return {distance-r,point,sphere.position+r*normal,normal};
                }
                const auto& a=forms[p.first].capsule;
                return p.sceneObject ? world::clearance(a,scene.objects()[p.second]):world::clearance(a,forms[p.second].capsule);
            }
            if (p.sceneObject) return world::clearance(payload,scene.objects()[p.second]);
            const auto& b=forms[p.second].capsule;
            if (const auto* sphere=std::get_if<world::Sphere>(&payload.shape))
                return world::clearance(world::Capsule{payload.position,payload.position,sphere->radius},b);
            const auto contact=world::clearance(b,payload);
            return {contact.gap,contact.otherPoint,contact.bodyPoint,-contact.normal};
        }
        void completePose()
        {
            evaluating=false;
            if (gap<=settings.margin+settings.numericSlack)
            {
                finish(out.fromTick==0 && out.toTick==0 && gap<=0 ? PathStatus::InitialIntersection:PathStatus::Blocked);
                return;
            }
            if (phase==Phase::Initial) {
                if (path.size()==1) finish(PathStatus::Clear);
                else phase=Phase::Intervals;
                return;
            }
            if (phase==Phase::Final) { finish(PathStatus::Clear); return; }
            // DFS keeps the same floating-point subdivision and encounter order as 6A.
            if (!contactNeedsSubdivision && gap>settings.margin+settings.numericSlack+2*radius*displacement) return;
            if (current.depth>=settings.maxDepth) { finish(PathStatus::Incomplete,"subdivision depth exhausted"); return; }
            const double t=(current.lo+current.hi)*.5;
            stack.push_back({midpoint,current.b,t,current.hi,current.depth+1});
            stack.push_back({current.a,midpoint,current.lo,t,current.depth+1});
        }
        bool advance(unsigned maxPoses,unsigned maxQueries)
        {
            if (phase==Phase::Done || !maxPoses || !maxQueries) return phase==Phase::Done;
            const auto begin=std::chrono::steady_clock::now();
            const unsigned poseBegin=out.poses, queryBegin=out.queries;
            while (phase!=Phase::Done)
            {
                if (!evaluating)
                {
                    if (out.poses-poseBegin>=maxPoses) break;
                    if (phase==Phase::Initial) { if (!beginPose(path.front(),0,0)) break; }
                    else
                    {
                        if (phase==Phase::Intervals)
                        {
                            if (stack.empty())
                            {
                                if (nextTick<path.size())
                                {
                                    stack.push_back({path[nextTick-1],path[nextTick],static_cast<double>(nextTick-1),static_cast<double>(nextTick),0});
                                    ++nextTick;
                                }
                                else phase=Phase::Final;
                            }
                            if (phase==Phase::Intervals)
                            {
                                current=stack.back(); stack.pop_back(); displacement=0;
                                for (std::size_t k=0;k<arm.count;++k)
                                {
                                    midpoint[k]=(current.a[k]+current.b[k])*.5f;
                                    displacement+=std::abs(static_cast<double>(current.a[k])-current.b[k])*.5;
                                }
                                if (!beginPose(midpoint,current.lo,current.hi)) break;
                            }
                        }
                        if (phase==Phase::Final && !beginPose(path.back(),static_cast<double>(path.size()-1),static_cast<double>(path.size()-1))) break;
                    }
                }
                if (pair==pairs.size()) { completePose(); continue; }
                if (out.queries>=settings.maxQueries) { finish(PathStatus::Incomplete,"query budget exhausted"); break; }
                if (out.queries-queryBegin>=maxQueries) break;
                const auto& p=pairs[pair++];
                const auto bodyForm=p.first<forms.size() ? forms[p.first].id:10u;
                // Spatially bounded allowance: the selected object must be within 12 cm
                // of this hand's grip. It cannot mask another form or scene object.
                bool contactAllowedAtSample=false;
                if (!context.openHand && p.sceneObject && bodyForm==context.contactHand && scene.objects()[p.second].id==context.contactObject &&
                    !std::holds_alternative<world::Plane>(scene.objects()[p.second].shape))
                {
                    const auto e=side==0 ? EffectorId::LeftGrip:EffectorId::RightGrip;
                    const auto center=glm::dvec3{(world*binding.effectorFrame(e,pose.globals))[3]};
                    const auto distance=glm::length(center-scene.objects()[p.second].position);
                    const double motion=phase==Phase::Intervals ? radius*displacement+settings.numericSlack:0;
                    if (distance+motion<=.12) { ++out.queries; continue; }
                    contactAllowedAtSample=distance<=.12;
                }
                const auto c=pairClearance(p);
                ++out.queries;
                if (contactAllowedAtSample) {
                    // This sample permits contact. Certify any part of the interval outside the allowance.
                    if (c.gap<=settings.margin+settings.numericSlack+2*radius*displacement) contactNeedsSubdivision=true;
                    continue;
                }
                if (c.gap<gap)
                {
                    gap=c.gap; out.contact=c; out.bodyForm=bodyForm;
                    out.otherBodyForm=p.sceneObject ? 0:forms[p.second].id;
                    out.object=p.sceneObject ? scene.objects()[p.second].id:(bodyForm==10 ? payload.id:0);
                }
            }
            out.microseconds+=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();
            return phase==Phase::Done;
        }
    };
    ArmPathCheckJob::ArmPathCheckJob(const DirectBodyControl& control,std::size_t side,std::span<const ArmCoordinates> path,
        const glm::mat4& world,const world::CollisionScene& scene,const CollisionSettings& settings,CollisionContext context)
        :impl_(std::make_unique<Impl>(control,side,path,world,scene,settings,std::move(context))) {}
    ArmPathCheckJob::~ArmPathCheckJob()=default;
    ArmPathCheckJob::ArmPathCheckJob(ArmPathCheckJob&&) noexcept=default;
    ArmPathCheckJob& ArmPathCheckJob::operator=(ArmPathCheckJob&&) noexcept=default;
    bool ArmPathCheckJob::advance(unsigned maxPoses,unsigned maxQueries) { return impl_->advance(maxPoses,maxQueries); }
    bool ArmPathCheckJob::done() const { return impl_->phase==Impl::Phase::Done; }
    const PathCheck& ArmPathCheckJob::result() const { return impl_->out; }
    PathCheck checkArmPath(const DirectBodyControl& control,std::size_t side,std::span<const ArmCoordinates> path,
        const glm::mat4& world,const world::CollisionScene& scene,const CollisionSettings& settings,CollisionContext context)
    {
        ArmPathCheckJob job(control,side,path,world,scene,settings,std::move(context));
        job.advance(std::numeric_limits<unsigned>::max(),std::numeric_limits<unsigned>::max());
        return job.result();
    }
}
