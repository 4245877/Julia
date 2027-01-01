// Stage 4A. Only this standalone probe layers finger poses on the experimental rig.
#define main detailed2a_main
#include "../detailed_2a/check.cpp"
#undef main
#include "../../../libs/embodiment/src/HandSphereContact.hpp"
#include "../../../tests/hand_pose_audit.hpp"
#include <map>
#include "poses.hpp"
#include <sstream>
using Commands = std::vector<SetCoordinate>;

using Hands = std::array<std::optional<HandPose>,2>;
using Asset = std::shared_ptr<const model::ModelAsset>;
#include "../detailed_3v/cycles.hpp"
using Pose = animation::Pose;

void update(const model::ModelAsset &a, Pose &p)
{
    animation::computeGlobalTransforms(a.skeleton(),p.locals,p.globals);
    animation::buildSkinningPalette(a.skeleton(),p.globals,p.palette);
}

struct Probe {
    const model::ModelAsset &a;
    const BodyRigBinding &rig;
    const HandLayer hand;
    hand_pose_audit::Skin skin;
    fs::path dir;
    Pose bind;
    std::ofstream cpu, bones;
    std::set<size_t> digits;
    Probe(const Asset &asset, const BodyRigBinding &binding, fs::path path):
        a(*asset), rig(binding), hand(rig), skin(*asset,1.0f), dir(path), bind(a.skeleton()),
        cpu(dir/"cpu.csv"), bones(dir/"bones.csv")
    {
        animation::setBindPose(a.skeleton(),bind.locals);
        update(a,bind);
        require(bind.palette==a.skinningMatrices(),"Bind palette changed");
        for(auto &j:hand.joints()) digits.insert(j.node);
        require(digits.size()==30 && skin.triangleCount()>0,"Missing finger surface");
        std::cout<<"skin v="<<skin.vertexCount()<<" t="<<skin.triangleCount()<<'\n';
        cpu<<"pose,side,majority,strict,folds,minArea,below25\n";
        bones<<"pose,side,id,x,y,z,dx,dy,dz,xx,xy,xz\n"<<std::setprecision(9);
    }

    // All non-digit nodes are preserved, including twist followers, wrist and support frames.
    Pose apply(const Pose &base,const Hands &target,bool calibrated=true,bool training=false) const {
        Pose p(a.skeleton());
        animation::setBindPose(a.skeleton(),p.locals);
        for(size_t i=0;i<a.nodes().size();++i) if(!digits.contains(i)) p.locals[i]=base.locals[i];
        for(unsigned s:{0u,1u}) if(target[s]) {
            if(calibrated) detailed4a::apply(hand,a,p.locals,s,*target[s],training);
            else hand.applyPose(p.locals,s,*target[s]);
        }
        update(a,p);
        for(size_t i=0;i<a.nodes().size();++i)
            if(!digits.contains(i)) require(p.globals[i]==base.globals[i],"Non-hand delta");
        for(auto &j:hand.joints()) if(!target[j.side]) require(p.globals[j.node]==base.globals[j.node],"Cross-hand delta");
        for(auto &e:rig.profile().effectors)
            require(rig.effectorFrame(e.id,p.globals)==rig.effectorFrame(e.id,base.globals),"Effector changed");
        return p;
    }

    void record(std::string name,const Pose &p,const M &root=M{1},const std::vector<M> *exact=nullptr) {
        std::ofstream out(dir/(name+".txt"));
        out<<std::setprecision(10);
        for(size_t i=0;i<a.nodes().size();++i) {
            auto &n=a.nodes()[i];
            const auto m=exact?exact->at(i):root*p.globals[i]*glm::inverse(n.globalBindTransform);
            out<<n.name;
            for(int r=0;r<4;++r) for(int c=0;c<4;++c) out<<' '<<m[c][r];
            out<<'\n';
        }
        skin.pose(p.palette);
        auto metrics=skin.measure();
        std::ofstream data(dir/(name+".f32"),std::ios::binary);
        for(auto v:skin.posed()) {
            V q=root*glm::vec4(v,1);
            require(std::isfinite(glm::length(q)),"Bad vertex");
            data.write(reinterpret_cast<const char*>(&q.x),12);
        }
        for(unsigned s:{0u,1u}) {
            const auto &m=metrics[s];
            char side="LR"[s];
            cpu<<name<<','<<side<<','<<m.interRegion()<<','<<m.interRegionStrict()<<','<<m.fingerFolds<<','<<m.minAreaRatio<<','<<m.compressed<<'\n';
            M wrist=rig.jointFrame(s?J::RightWrist:J::LeftWrist,p.globals);
            auto inv=glm::inverse(wrist);
            for(unsigned k=0;k<15;++k) {
                auto mat=inv*p.globals[hand.joints()[15*s+k].node];
                bones<<name<<','<<side<<','<<k;
                for(V v:{V(mat[3])*1000.f,glm::normalize(V(mat[1])),glm::normalize(V(mat[0]))})
                    bones<<','<<(s?-v.x:v.x)<<','<<v.y<<','<<-v.z;
                bones<<'\n';
            }
            if(name=="bind"){
                auto &b=hand.anatomy(s).bind;
                for(auto &v:b.fingers)
                    std::cout<<side<<" "<<glm::degrees(v.mcpFlexion)<<" "<<glm::degrees(v.mcpSpread)<<" "<<glm::degrees(v.pipFlexion)<<" "<<glm::degrees(v.dipFlexion)<<'\n';
                std::cout<<side<<" thumb "<<glm::degrees(b.thumb.mcpFlexion)<<" "<<glm::degrees(b.thumb.ipFlexion)<<'\n';
            }
        }
        require(out && data && bones && cpu,"Write error");
    }
    void baseline(bool training){
        HandSphereContact construction(rig,hand);
        require(bool(construction.openSurface()),"No open surface");
        record("bind",apply(bind,{}));
        record("oldRest",apply(bind,{relaxedHandPose(),relaxedHandPose()},false));
        record("oldOpen",apply(bind,{openHandPose(),openHandPose()},false));
        record("oldOpp",apply(bind,{oppositionHandPose(),oppositionHandPose()},false));
        using namespace detailed4a;
        for(auto k:{Rest,Open,Partial,Oppose})
            record(names[k],apply(bind,{target(hand,0,k,training),target(hand,1,k,training)},true,training));
    }

};

#include "motion.hpp"
int main(int argc,char **argv) try {
    require(argc>=3,"hands asset.fbx new-directory");
    auto asset=model_import::ModelImporter::loadFromFile(fs::canonical(argv[1]),{});
    auto profile=profile2A();
    if(asset->meshes().size()==21 && [&]{
        size_t n=0;
        for(auto &m:asset->meshes()) n+=m.indices.size()/3;
        return n==558728;
    }()){
        require(bodyRigFingerprint(*asset)==profile.rigFingerprint && asset->boneCount()==67 &&
                asset->nodes().size()==73 && asset->animations().empty(),"Unexpected 4A rig");
        for(auto &m:asset->meshes()) require(bool(m.material.diffuseTexture),"Untextured mesh");
        std::cout<<"4A triangles=558728 fingerprint="<<bodyRigFingerprint(*asset)<<'\n';
    } else inspect(*asset,profile);
    require(profile.bodyFromResource==M{1} && !profile.supportsHandInteraction,"Experimental profile required");
    BodyRigBinding binding(profile,*asset);
    require(fs::create_directories(argv[2]),"Need new output directory");
    Probe probe(asset,binding,argv[2]);
    const bool training=argc==4 && std::string(argv[3])=="--training";
    probe.baseline(training);
    if(argc==4 && !training) {
        isolated(probe);
        sweep(probe);
        controls(probe.dir/"controls",asset,profile);
        bodyChecks(probe,asset,profile);
        nearCloth(probe,argv[3]);
    }
    return 0;
} catch(const std::exception &e){std::cerr<<e.what()<<'\n'; return 1;}

