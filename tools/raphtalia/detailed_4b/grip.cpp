#define main detailed2a_main
#include "../detailed_2a/check.cpp"
#undef main
#include "../../../libs/embodiment/src/HandSphereContact.hpp"
#include "../../../tests/hand_pose_audit.hpp"
#include "left_hand.hpp"
using Asset=std::shared_ptr<const model::ModelAsset>;
using Pose=animation::Pose;
constexpr float radius=.022f;
constexpr V original{.00019f,.10116f,-.04185f};

void update(const model::ModelAsset& a, Pose& p){
    animation::computeGlobalTransforms(a.skeleton(),p.locals,p.globals);
    animation::buildSkinningPalette(a.skeleton(),p.globals,p.palette);
}

float discrepancy(const BodyRigBinding &rig,const HandLayer &hand,const OpenHandSurface &surface,const Pose &p) {
    const auto &a=rig.asset();
    const M local=glm::inverse(rig.jointFrame(J::LeftWrist,p.globals))*rig.profile().bodyFromResource;
    std::set<unsigned> nodes{rig.jointNode(J::LeftWrist)};
    for(const auto &j:hand.joints()) if(!j.side) nodes.insert(j.node);
    float worst=0;
    for(const auto &mesh:a.meshes()) if(mesh.material.toonKind==model::ToonMaterialKind::Skin)
        for(const auto &v:mesh.vertices) {
            int best=0;
            glm::vec4 q{0};
            for(int k=0;k<4;++k) if(v.boneIds[k]>=0) {
                if(v.boneWeights[k]>v.boneWeights[best]) best=k;
                q+=v.boneWeights[k]*(p.palette[v.boneIds[k]]*glm::vec4(v.position,1));
            }
            if(v.boneIds[best]<0 || !nodes.contains(a.bones()[v.boneIds[best]].nodeIndex)) continue;
            V x=local*(q/q.w);
            worst=std::max(worst,glm::length(x-surface.closestPoint(x)));
        }
    return worst*1000;
}
void frame(std::ostream& stream,const Pose& p,V center,M root=M{1}) {
    for(auto &m:p.palette){
        auto world=root*m;
        stream.write(reinterpret_cast<const char*>(&world),64);
    }
    stream.write(reinterpret_cast<const char*>(&center),12);
    require(stream.good(),"Frame write failed");
}
struct Record {
    std::ofstream stream,csv;
    unsigned index=0;
    Record(const fs::path &dir,const std::string &name):stream(dir/(name+".bin"),std::ios::binary),csv(dir/(name+".csv")){
        csv<<"frame,cycle,phase,attached,support,skin_mm,opposition";
        for(auto finger:{"index","middle","ring","little","thumb"}) csv<<','<<finger<<"_mm,"<<finger<<"_facing";
        csv<<",tick,x_mm,y_mm,z_mm,closure,release_support,reported\n"<<std::setprecision(8);
    }
    void add(unsigned cycle,const char* phase,bool attached,SphereContacts c,unsigned tick,V center,
             float closure,bool releaseSupport,int reported=-1){
        csv<<index++<<','<<cycle<<','<<phase<<','<<attached<<','<<c.supporting<<','<<1000*c.skinGap<<','<<c.thumbOpposition;
        for(auto pad:c.pads) csv<<','<<1000*pad.gap<<','<<pad.facing;
        csv<<','<<tick<<','<<center.x*1000<<','<<center.y*1000<<','<<center.z*1000<<','<<closure<<','<<releaseSupport<<','<<reported<<'\n';
        require(csv.good(),"CSV write failed");
    }
};
void controls(const model::ModelAsset &a,const fs::path& out) {
    BodyRigBinding rig(profile2A(),a);
    require(!rig.profile().supportsHandInteraction && !rig.profile().leftSphere &&
            rig.profile().bodyFromResource==M(1) && raphtaliaBodyProfile().bodyFromResource[0][0]==.4f,
            "Wrong profile or units");
    HandLayer hand(rig);
    HandSphereContact contact(rig,hand);
    hand_pose_audit::Skin audit(a,1.f);
    std::ofstream log(out/"control.csv");
    log<<"pose,skin_mm,open_distance_mm,majority,folds\n";
    const auto open=detailed4a::target(hand,0,detailed4a::Open);
    std::ofstream stream(out/"control.bin",std::ios::binary);
    for(int i=0;i<3;++i) {
        Pose p(a.skeleton());
        animation::setBindPose(a.skeleton(),p.locals);
        if(i==2) detailed4a::apply(hand,a,p.locals,0,open);
        else hand.applyPose(p.locals,0,i==0?openHandPose():open);
        update(a,p);
        frame(stream,p,V(rig.jointFrame(J::LeftWrist,p.globals)*glm::vec4(original,1)));
        audit.pose(p.palette);
        auto m=audit.measure()[0];
        const float d=discrepancy(rig,hand,*contact.openSurface(),p);
        const float gap=1000*contact.measure(p.globals,original,radius).skinGap;
        constexpr float gaps[]={-5.416f,5.670f,3.096f}, distances[]={0,20.174f,17.833f};
        require(std::abs(gap-gaps[i])<.01f && std::abs(d-distances[i])<.01f,"Open control differs");
        log<<(i==0?"Original":i==1?"4A_angles":"4A_axes")<<','<<gap<<','<<d<<','<<m.interRegion()<<','<<m.fingerFolds<<'\n';
        std::cout<<i<<" gap "<<gap<<" discrepancy "<<d<<'\n';
    }
    std::string failure;
    try { for(int k=0;k<100 && !contact.advancePlan(original,radius);++k){} }
    catch(const std::runtime_error &e){failure=e.what();}
    std::cout<<failure<<'\n';
    require(failure=="Open finger intersects the sphere clearance","Control changed");
}

struct Setup {
    BodyProfile profile;
    V center;
};
Setup fit(const model::ModelAsset& a) {
    return {detailed4a::isolatedProfile(a,HandGrip::Sphere),detailed::sphereCenter};
}

void print(const SphereContacts& c){
    std::cout<<"skin "<<c.skinGap*1000<<" opposed "<<c.thumbOpposition<<" supports "<<c.supporting;
    for(auto &p:c.pads) std::cout<<"  "<<p.gap*1000<<"/"<<p.facing;
    std::cout<<'\n';
}
void saveAngles(const fs::path &out,const model::ModelAsset &a,const HandLayer &hand,const BodyProfile &setup,const SphereHandStroke &stroke){
    std::ofstream csv(out/"angles.csv");
    csv<<"pose,digit,mcp_or_palmar,spread_or_radial,pip_or_pronation,dip_or_mcp,ip\n";
    std::ofstream bends(out/"bend.csv");
    bends<<"pose,digit,mid_axis_deg,end_axis_deg\n";
    const auto dump=[&](const char *label,const HandPose &q){
        // HandPose values include the authored bind bias. Also report the
        // actual angles between successive deformed bone axes, as in 4A.
        Pose p(a.skeleton());
        animation::setBindPose(a.skeleton(),p.locals);
        hand.applyPose(p.locals,0,q);
        update(a,p);
        const auto axis=[&](unsigned j){return glm::normalize(V(p.globals[hand.joints()[j].node][1]));};
        for(unsigned d=0;d<5;++d){
            bends<<label<<','<<"IMRPT"[d];
            for(unsigned j:{3*d,3*d+1})
                bends<<','<<glm::degrees(std::acos(std::clamp(glm::dot(axis(j),axis(j+1)),-1.f,1.f)));
            bends<<'\n';
        }
        for(int d=0;d<4;++d) {
            const auto &f=q.fingers[d];
            csv<<label<<','<<"IMRP"[d]<<','<<glm::degrees(f.mcpFlexion)<<','<<glm::degrees(f.mcpSpread)
               <<','<<glm::degrees(f.pipFlexion)<<','<<glm::degrees(f.dipFlexion)<<",\n";
        }
        const auto &t=q.thumb;
        csv<<label<<",T,"<<glm::degrees(t.palmarAbduction)<<','<<glm::degrees(t.radialAbduction)<<','
           <<glm::degrees(t.pronation)<<','<<glm::degrees(t.mcpFlexion)<<','<<glm::degrees(t.ipFlexion)<<'\n';
    };
    dump("bind",hand.anatomy(0).bind);
    dump("rest",setup.leftHand->rest);
    dump("open",stroke.open);
    dump("planned",stroke.closed);
    dump("limit",setup.leftSphere->limit);
    require(csv.good() && bends.good(),"Angles write failed");
}

void freeStroke(const model::ModelAsset &a,const Setup &cfg,const fs::path& out){
    BodyRigBinding rig(cfg.profile,a);
    HandLayer hand(rig);
    HandSphereContact contact(rig,hand);
    Pose p(a.skeleton());
    const V c=cfg.center;
    const auto apply=[&](const HandPose &q){
        animation::setBindPose(a.skeleton(),p.locals);
        hand.applyPose(p.locals,0,q);
        update(a,p);
        return contact.measure(p.globals,c,radius);
    };
    // Compare the old 4A post-corrections against the axes now used by rotations().
    BodyRigBinding baseline(profile2A(),a);
    HandLayer reference(baseline);
    Pose old(a.skeleton());
    float axisError=0;
    for(const auto &q:{detailed4a::target(reference,0,detailed4a::Open),hand.leftOpen(),cfg.profile.leftSphere->limit}){
        animation::setBindPose(a.skeleton(),old.locals);
        detailed4a::apply(reference,a,old.locals,0,q);
        update(a,old);
        apply(q);
        for(const auto &j:hand.joints()) if(!j.side) for(int k=0;k<4;++k)
            axisError=std::max(axisError,glm::length(p.globals[j.node][k]-old.globals[j.node][k]));
    }
    require(axisError<1e-5f,"4A axes do not match");
    const auto start=apply(hand.leftOpen());
    const float mismatch=discrepancy(rig,hand,*contact.openSurface(),p);
    require(start.skinGap>.002f && !start.supporting && mismatch<.001f,"Open skin mismatch");
    std::cout<<"4A axis error "<<axisError<<" new discrepancy mm "<<mismatch<<'\n';
    print(start);
    std::optional<SphereHandStroke> stroke;
    for(int i=0;!stroke && i<100;++i) stroke=contact.advancePlan(c,radius);
    require(stroke.has_value(),"No plan");
    require(apply(stroke->closed).supporting,"Closed pose has no opposition");
    saveAngles(out,a,hand,cfg.profile,*stroke);
    print(apply(stroke->closed));
    Record log(out,"free");
    hand.set(ArmSide::Left,0,true,HandGrip::Sphere);
    while(!hand.ready(ArmSide::Left)) hand.advance();
    DirectBodyControl arm(rig);
    arm.setEnabled(true);
    arm.setCoordinate(J::LeftShoulder,0,.65f);
    arm.setCoordinate(J::LeftShoulder,1,.45f);
    arm.setCoordinate(J::LeftElbow,0,.9f);
    arm.apply(p.locals); update(a,p);
    const auto world=V(rig.jointFrame(J::LeftWrist,p.globals)*glm::vec4(c,1));
    float pathError=0;
    Pose expected(a.skeleton());
    for(int pass=0;pass<2;++pass){
        if(!pass) hand.closeAroundSphere(*stroke); else hand.set(ArmSide::Left,0);
        for(unsigned tick=0;tick<=121;++tick){
            if(tick) hand.advance();
            animation::setBindPose(a.skeleton(),p.locals);
            arm.apply(p.locals);
            hand.apply(p.locals);
            update(a,p);
            // Both transitions must agree with the actual planned, staggered stroke.
            const float t=std::min(tick,120u)/120.f;
            arm.apply(expected.locals);
            hand.applyPose(expected.locals,0,stroke->sample(pass ? 1.f-t:t));
            update(a,expected);
            for(const auto &j:hand.joints()) if(!j.side) for(int k=0;k<4;++k)
                pathError=std::max(pathError,glm::length(p.globals[j.node][k]-expected.globals[j.node][k]));
            const auto sample=contact.measure(p.globals,c,radius);
            const auto release=contact.measure(p.globals,c,radius,true);
            frame(log.stream,p,world);
            log.add(0,pass?"ReleaseOpening":"Closing",false,sample,tick,c,hand.states()[0].closure,release.supporting);
            require(sample.skinGap>.0002f,"Clearance failed");
            if(tick==121) require(hand.ready(ArmSide::Left) && (pass ? !release.supporting : sample.supporting),
                "Wrong stroke endpoint");
        }
    }
    require(pathError<1e-5f,"Execution differs from planned FK");
    std::cout<<"Stroke FK max column difference "<<pathError<<'\n';
}

#include "scenario.hpp"
void runBody(const Asset& a,const Setup& cfg,const fs::path& out){
    BodyRigBinding rig(cfg.profile,*a);
    HandLayer hand(rig);
    HandSphereContact contact(rig,hand);
    Record log(out,"frames");
    std::string last;
    std::ofstream rates(out/"rates.csv");
    rates<<"instance,tick,joint,rad_s,rad_s2\n";
    std::array<glm::dvec3,15> previous{};
    double maxSpeed=0, maxAcceleration=0;
    detailed4b::scenario(a,cfg.profile,out,[&](const BodyInstance &body,unsigned cycle){
        const auto& s=body.snapshot();
        const auto& i=s.interaction;
        if(s.tick==1) previous={};
        for(size_t k=0;k<15;++k) {
            const auto &j=hand.joints()[k];
            const auto rotation=[&](const BodySnapshot &f){
                return glm::normalize(glm::quat_cast(glm::mat3(glm::inverse(j.before)*f.pose.locals[j.node]*glm::inverse(j.after))));
            };
            const auto v=orientationResidual(rotation(s),rotation(body.previousSnapshot()))/runtime::BodyStepSeconds;
            const double speed=glm::length(v), acceleration=glm::length(v-previous[k])/runtime::BodyStepSeconds;
            if(speed>maxSpeed || acceleration>maxAcceleration)
                rates<<body.id()<<','<<s.tick<<','<<k<<','<<speed<<','<<acceleration<<'\n';
            maxSpeed=std::max(speed,maxSpeed);
            maxAcceleration=std::max(acceleration,maxAcceleration);
            previous[k]=v;
        }
        const auto root=rigidMatrix({s.root.position,s.root.rotation});
        auto world=s.object?s.object->worldPose.position:V(0);
        frame(log.stream,s.pose,world,root);
        const auto phase=s.object ? interactionPhaseName(i.phase):"Empty";
        const bool attached=s.object && s.object->state==ObjectState::Attached;
        const V center=s.object ? V(glm::inverse(root*rig.jointFrame(J::LeftWrist,s.pose.globals))*glm::vec4(world,1)):V(0);
        const auto actualRadius=s.object ? static_cast<float>(std::get<world::Sphere>(s.object->shape).radius):radius;
        require(actualRadius==radius,"Sphere radius changed");
        const auto c=s.object ? contact.measure(s.pose.globals,center,actualRadius):SphereContacts{};
        const bool releasing=s.object && contact.measure(s.pose.globals,center,actualRadius,true).supporting;
        log.add(cycle,phase,attached,c,static_cast<unsigned>(s.tick),center,s.hands[0].closure,releasing,
            i.sphereContacts ? static_cast<int>(i.sphereContacts->supporting):-1);
        if(s.object) {
            const bool opening=i.phase==InteractionPhase::ReleaseOpening;
            const bool support=opening ? releasing:c.supporting;
            require(c.skinGap>.0002f && (!attached || support),"Contact clearance or lost hold");
            if(i.sphereContacts) {
                const auto &seen=*i.sphereContacts;
                require(seen.supporting==support && std::abs(seen.skinGap-c.skinGap)<1.e-6f,
                    "Observation differs from actual FK");
                for(size_t d=0;d<5;++d)
                    require(std::abs(seen.pads[d].gap-c.pads[d].gap)<1.e-6f &&
                            std::abs(seen.pads[d].facing-c.pads[d].facing)<1.e-4f,"Stale pad data");
            }
            if(attached) require(i.sphereContacts.has_value(),"Missing hold observation");
            if(!attached && i.phase!=InteractionPhase::Closing)
                require(!support,"Unexpected support while free");
        }
        if(last!=phase){
            last=phase;
            std::cout<<s.tick<<" "<<phase<<" "<<i.reason<<" "<<s.pathCheck.detail<<" "<<c.skinGap*1000<<std::endl;
        }
    });
    std::cout<<"Finger speed rad/s "<<maxSpeed<<" acceleration rad/s^2 "<<maxAcceleration<<'\n';
    require(rates.good() && maxSpeed<3.2 && maxAcceleration<13,"Finger motion outside ReadySphere bounds");
}
int main(int argc,char **argv) try {
    require(argc==3,"grip Detailed_4A.fbx output");
    auto a=model_import::ModelImporter::loadFromFile(fs::canonical(argv[1]),{});
    size_t n=0;
    for(auto &m:a->meshes()) n+=m.indices.size()/3;
    require(n==558728 && bodyRigFingerprint(*a)==3095261024504795267ull && a->boneCount()==67,"Expected 4A");
    fs::path out=argv[2];
    require(fs::create_directories(out),"Use a fresh output directory");
    controls(*a,out);
    auto cfg=fit(*a);
    freeStroke(*a,cfg,out);
    runBody(a,cfg,out);
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
