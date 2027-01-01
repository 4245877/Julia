#define main detailed2a_main
#include "../detailed_2a/check.cpp"
#undef main
#include "../../../libs/embodiment/src/HandSphereContact.hpp"
#include "../detailed_4b/left_hand.hpp"
#include "../../../tests/hand_skin_audit.hpp"
using Asset=std::shared_ptr<const model::ModelAsset>;
using Pose=animation::Pose;
void update(const model::ModelAsset& a, Pose& p){
    animation::computeGlobalTransforms(a.skeleton(),p.locals,p.globals);
    animation::buildSkinningPalette(a.skeleton(),p.globals,p.palette);
}

void frame(std::ostream& stream,const Pose& p,const RigidPose& box,M root=M{1}) {
    for(const auto &m:p.palette){
        auto world=root*m;
        stream.write(reinterpret_cast<const char*>(&world),64);
    }
    const auto& q=box.rotation;
    const float values[]={box.position.x,box.position.y,box.position.z,q.x,q.y,q.z,q.w};
    stream.write(reinterpret_cast<const char*>(values),sizeof values);
    require(stream.good(),"Frame write failed");
}
struct Record {
    std::ofstream stream,csv;
    unsigned index=0;
    Record(const fs::path &dir,const std::string &name):stream(dir/(name+".bin"),std::ios::binary),csv(dir/(name+".csv")){
        csv<<"frame,cycle,phase,attached,support,skin_mm,opposition";
        for(auto finger:{"index","middle","ring","little","thumb"}) csv<<','<<finger<<"_mm,"<<finger<<"_facing";
        csv<<",tick,x_mm,y_mm,z_mm,closure,release_support,reported";
        for(auto finger:{"index","middle","ring","little","thumb"}) csv<<','<<finger<<"_normal,"<<finger<<"_inset_mm,"<<finger<<"_active";
        csv<<"\n"<<std::setprecision(8);
    }
    void add(unsigned cycle,const char* phase,bool attached,CubeContacts c,unsigned tick,V center,
             float closure,bool releaseSupport,int reported=-1){
        csv<<index++<<','<<cycle<<','<<phase<<','<<attached<<','<<c.supporting<<','<<1000*c.skinGap<<','<<c.thumbOpposition;
        for(auto pad:c.pads) csv<<','<<1000*pad.gap<<','<<pad.facing;
        csv<<','<<tick<<','<<center.x*1000<<','<<center.y*1000<<','<<center.z*1000<<','<<closure<<','<<releaseSupport<<','<<reported;
        for(const auto& pad:c.pads) csv<<','<<pad.normalFacing<<','<<pad.inset*1000<<','<<pad.supported;
        csv<<'\n';
        require(csv.good(),"CSV write failed");
    }
};
struct Setup {
    BodyProfile profile;
    M wristFromCube;
};

Setup fit(const model::ModelAsset& a) {
    return {detailed4a::isolatedProfile(a,HandGrip::Cube),detailed::wristFromCube()};
}

void print(const CubeContacts& c){
    std::cout<<"skin "<<c.skinGap*1000<<" opposed "<<c.thumbOpposition<<" supports "<<c.supporting;
    for(auto &p:c.pads) std::cout<<"  "<<p.gap*1000<<"/"<<p.facing<<'/'<<p.normalFacing<<'/'<<p.inset*1000;
    std::cout<<'\n';
}
void saveAngles(const fs::path &out,const model::ModelAsset &a,const HandLayer &hand,const BodyProfile &setup,const HandStroke &stroke){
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
    require(csv.good() && bends.good(),"Angles write failed");
}

void freeStroke(const model::ModelAsset &a,const Setup &cfg,const fs::path& out){
    BodyRigBinding rig(cfg.profile,a);
    HandLayer hand(rig);
    HandSphereContact contact(rig,hand);
    Pose p(a.skeleton());
    const auto& data=*cfg.profile.leftCube;
    const auto stroke=HandStroke{data.closed,HandStroke::StopTimes,hand.leftOpen()};
    saveAngles(out,a,hand,cfg.profile,stroke);
    require(!cfg.profile.leftSphere && !cfg.profile.supportsHandInteraction &&
        cfg.profile.bodyFromResource==M{1} && raphtaliaBodyProfile().bodyFromResource[0][0]==.4f,"Profile/units");
    Record log(out,"free");
    hand.set(ArmSide::Left,0,true,HandGrip::Cube);
    while(!hand.ready(ArmSide::Left)) hand.advance();
    DirectBodyControl arm(rig);
    arm.setEnabled(true);
    arm.setCoordinate(J::LeftShoulder,0,.65f);
    arm.setCoordinate(J::LeftShoulder,1,.45f);
    arm.setCoordinate(J::LeftElbow,0,.9f);
    arm.apply(p.locals); update(a,p);
    const auto world=rigidPose(rig.jointFrame(J::LeftWrist,p.globals)*cfg.wristFromCube);
    float pathError=0;
    Pose expected(a.skeleton());
    for(int pass=0;pass<2;++pass){
        if(!pass) hand.closeWithStroke(stroke); else hand.set(ArmSide::Left,0);
        for(unsigned tick=0;tick<=121;++tick){
            if(tick) hand.advance();
            animation::setBindPose(a.skeleton(),p.locals);
            arm.apply(p.locals);
            hand.apply(p.locals);
            update(a,p);
            // Both transitions must agree with the actual planned, staggered stroke.
            const float t=std::min(tick,120u)/120.f;
            arm.apply(expected.locals);
            hand.applyPose(expected.locals,0,stroke.sample(pass ? 1.f-t:t));
            update(a,expected);
            for(const auto &j:hand.joints()) if(!j.side) for(int k=0;k<4;++k)
                pathError=std::max(pathError,glm::length(p.globals[j.node][k]-expected.globals[j.node][k]));
            const auto box=glm::inverse(rig.jointFrame(J::LeftWrist,p.globals))*rigidMatrix(world);
            const auto sample=contact.measureCube(p.globals,box);
            const auto release=contact.measureCube(p.globals,box,true);
            if(!pass && (tick==0 || tick==121)) print(sample);
            frame(log.stream,p,world);
            log.add(0,pass?"ReleaseOpening":"Closing",false,sample,tick,V(box[3]),hand.states()[0].closure,release.supporting);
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
    hand_skin_audit::Surface sat(*a);
    std::ofstream locations(out/"world.csv");
    locations<<"frame,tick,cycle,state,owner,x_m,y_m,z_m,qx,qy,qz,qw\n"<<std::setprecision(9);
    std::string last;
    std::ofstream rates(out/"rates.csv");
    rates<<"instance,tick,joint,rad_s,rad_s2\n";
    std::array<glm::dvec3,15> previous{};
    double maxSpeed=0, maxAcceleration=0;
    detailed4v::scenario(a,cfg.profile,out,[&](const BodyInstance &body,unsigned cycle){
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
        const auto world=s.object?s.object->worldPose:RigidPose{};
        frame(log.stream,s.pose,world,root);
        if(s.object) {
            const auto [p,q]=world;
            locations<<log.index<<','<<s.tick<<','<<cycle<<','<<(s.object->state==ObjectState::Attached?"Attached":"Free")
                <<','<<s.object->owner<<','<<p.x<<','<<p.y<<','<<p.z<<','<<q.x<<','<<q.y<<','<<q.z<<','<<q.w<<'\n';
        }
        const auto phase=s.object ? interactionPhaseName(i.phase):"Empty";
        const bool attached=s.object && s.object->state==ObjectState::Attached;
        const M box=glm::inverse(root*rig.jointFrame(J::LeftWrist,s.pose.globals))*rigidMatrix(world);
        const auto c=s.object ? contact.measureCube(s.pose.globals,box):CubeContacts{};
        const bool releasing=s.object && contact.measureCube(s.pose.globals,box,true).supporting;
        log.add(cycle,phase,attached,c,static_cast<unsigned>(s.tick),s.object ? V(box[3]):V(0),s.hands[0].closure,releasing,
            i.cubeContacts ? static_cast<int>(i.cubeContacts->supporting):-1);
        if(s.object) {
            require(!sat.measure(body,s).intersects,"SAT skin/box intersection");
            const bool opening=i.phase==InteractionPhase::ReleaseOpening;
            const bool support=opening ? releasing:c.supporting;
            require(c.skinGap>.0002f && (!attached || support),"Contact clearance or lost hold");
            if(i.cubeContacts) {
                const auto &seen=*i.cubeContacts;
                require(seen.supporting==support && std::abs(seen.skinGap-c.skinGap)<1.e-6f,
                    "Observation differs from actual FK");
                for(size_t d=0;d<5;++d)
                    require(std::abs(seen.pads[d].gap-c.pads[d].gap)<1.e-6f &&
                            std::abs(seen.pads[d].facing-c.pads[d].facing)<1.e-4f,"Stale pad data");
            }
            if(attached) require(i.cubeContacts.has_value(),"Missing hold observation");
            if(!attached && i.phase!=InteractionPhase::Closing)
                require(!support,"Unexpected support while free");
        }
        if(last!=phase){
            last=phase;
            std::cout<<s.tick<<" "<<phase<<" "<<i.reason<<" "<<s.pathCheck.detail<<" "<<c.skinGap*1000<<std::endl;
        }
    });
    std::cout<<"Finger speed rad/s "<<maxSpeed<<" acceleration rad/s^2 "<<maxAcceleration<<'\n';
    require(locations.good() && rates.good() && maxSpeed<3.2 && maxAcceleration<13,"Finger motion outside ReadySphere bounds");
}
// Synthetic witnesses where the vertex-only test would miss the contact.
void cubeChecks(){
    using Tri=std::array<V,3>;
    const auto test=[](Tri t,float distance) {
        OpenHandSurface surface({t});
        const auto [a,b]=surface.nearestCube(M{1});
        require(std::abs(glm::distance(a,b)-distance)<1.e-7f,"Triangle/cube witness distance");
        require(hand_skin_audit::intersectsBox(t[0],t[1],t[2],V{.018f})==(distance==0),"SAT control");
    };
    for(float h:{.017f,.019f})
        test({V{-.1f,-.1f,h},V{.1f,-.1f,h},V{0,.1f,h}},h>.018f?.001f:0.f);
    test({V{.01f,.03f,0},V{.03f,.01f,0},V{.04f,.04f,.01f}},.002f*std::sqrt(2.f));
    test({V{.057f,0,0},V{0,.057f,0},V{0,0,.057f}},.001f*std::sqrt(3.f));
    std::cout<<"Triangle face, edge, corner and penetration controls passed\n";
}
int main(int argc,char **argv) try {
    require(argc==3,"grip Detailed_4A.fbx output");
    cubeChecks();
    auto a=model_import::ModelImporter::loadFromFile(fs::canonical(argv[1]),{});
    size_t n=0;
    for(auto &m:a->meshes()) n+=m.indices.size()/3;
    require(n==558728 && bodyRigFingerprint(*a)==3095261024504795267ull && a->boneCount()==67,"Expected 4A");
    fs::path out=argv[2];
    require(fs::create_directories(out),"Use a fresh output directory");
    const auto skeleton=findNode(*a,"Skeleton_4_rootJoint");
    unsigned bones=1,digits=0;
    for(const auto& node:a->nodes()){
        if(node.name.starts_with("c_") && !node.name.starts_with("c_tail")) ++digits;
        auto k=node.parent;
        while(k!=animation::NoNode && k!=skeleton) k=a->nodes()[k].parent;
        if(k==skeleton && node.name!="Head" && a->nodes()[node.parent].name!="Head") ++bones;
    }
    require(bones==61 && digits==30,"Unexpected Detailed rig");
    std::cout<<"Detailed 4A: "<<n<<" triangles, "<<bones<<" bones, "<<digits<<" finger bones\n";
    auto cfg=fit(*a);
    freeStroke(*a,cfg,out);
    runBody(a,cfg,out);
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
