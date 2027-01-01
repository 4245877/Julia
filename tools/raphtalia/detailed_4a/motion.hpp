// Standalone verification. All commands here move the body only.
// Sample a fresh FK after each HandLayer pass, with the original body as the reference.
using namespace detailed4a;

Hands shape(const Probe &probe,Shape k)
{
    return {target(probe.hand,0,k),target(probe.hand,1,k)};
}

Hands transition(const Probe &p, Shape from, Shape to, int tick)
{
    const float f=static_cast<float>(ramp(tick,0,120));
    Hands result;
    for(unsigned s:{0u,1u})
        result[s]=mixHandPose(target(p.hand,s,from),target(p.hand,s,to),f);
    return result;
}

void isolated(Probe &p)
{
    const float amount=glm::radians(4.f);
    for(unsigned s:{0u,1u}) {
        for(int k=0;k<21;++k) {
            auto one=p.hand.anatomy(s).bind;
            auto &t=one.thumb;
            if(k>=16) {
                float *q[]={&t.palmarAbduction,&t.radialAbduction,&t.pronation,&t.mcpFlexion,&t.ipFlexion};
                *q[k-16]+=amount;
            } else {
                auto &f=one.fingers[k/4];
                float *q[]={&f.mcpFlexion,&f.mcpSpread,&f.pipFlexion,&f.dipFlexion};
                *q[k%4]+=amount;
            }
            Hands pair;
            pair[s]=one;
            const auto sample=p.apply(p.bind,pair);
            const unsigned joint=k<16 ? 3*(k/4)+(k%4>1?k%4-1:0) : (k<19?12:k-6);
            for(unsigned i=0;i<15;++i) {
                auto n=p.hand.joints()[15*s+i].node;
                auto delta=glm::mat3(sample.locals[n]*glm::inverse(p.bind.locals[n]));
                const float turn=glm::degrees(glm::angle(glm::normalize(glm::quat_cast(delta))));
                require(std::abs(turn-(i==joint?4.f:0.f))<.005f,"Isolated local axis");
            }
            p.record("joint"+std::string(1,"LR"[s])+std::to_string(k),sample);
            auto relaxed=shape(p,Rest);
            auto &h=*relaxed[s];
            auto &d=h.fingers[std::min(k/4,3)];
            float *finger[]={&d.mcpFlexion,&d.mcpSpread,&d.pipFlexion,&d.dipFlexion};
            float *thumb[]={&h.thumb.palmarAbduction,&h.thumb.radialAbduction,&h.thumb.pronation,
                            &h.thumb.mcpFlexion,&h.thumb.ipFlexion};
            *(k<16?finger[k%4]:thumb[k-16])+=amount;
            p.record("free"+std::string(1,"LR"[s])+std::to_string(k),p.apply(p.bind,relaxed));
        }
    }
}

void sweep(Probe &p)
{
    struct Stroke { Shape from,to; const char *name; };
    const Stroke stages[]={{Rest,Open,"ro"},{Open,Partial,"op"},{Partial,Rest,"pr"},
                           {Open,Oppose,"ot"},{Oppose,Open,"to"}};
    std::ofstream stream(p.dir/"sweep.bin",std::ios::binary);
    static_assert(sizeof(V)==12);
    float peak=0;
    for(auto stage:stages){
        std::vector<std::vector<M>> first;
        for(int pass=0;pass<2;++pass){
            std::vector<V> previous;
            for(int t=0;t<=120;++t){
                auto pair=transition(p,stage.from,stage.to,t);
                auto current=p.apply(p.bind,pair);
                if(!t || t==120) {
                    auto ref=p.apply(p.bind,shape(p,t?stage.to:stage.from));
                    for(auto &j:p.hand.joints()) for(int c=0;c<4;++c)
                        require(glm::length(ref.globals[j.node][c]-current.globals[j.node][c])<1.e-5f,"Endpoint drift");
                }
                if(pass){
                    require(first[t]==current.palette,"Repeat mismatch");
                    continue;
                }
                first.push_back(current.palette);
                p.skin.pose(current.palette);
                const auto x=p.skin.posed();
                for(size_t i=0;i<previous.size();++i) peak=std::max(peak,glm::distance(previous[i],x[i]));
                previous.assign(x.begin(),x.end());
                stream.write(reinterpret_cast<const char*>(x.data()),x.size_bytes());
                if(t%12==0) p.record(stage.name+std::to_string(t),current);
            }
        }
    }
    stream.close();
    for(int t=0;t<=120;t+=6) {
        Hands pair;
        for(unsigned s:{0u,1u})
            pair[s]=mixHandPose(p.hand.anatomy(s).bind,target(p.hand,s,Rest),static_cast<float>(ramp(t,0,120)));
        p.record("entry"+std::to_string(t),p.apply(p.bind,pair));
    }
    require(stream.good() && p.apply(p.bind,{}).palette==p.a.skinningMatrices(),"Bind after strokes");
    std::cout<<"2 x 605 poses, max point step mm "<<peak*1000<<" exact repeats, return OK\n";
}

void bodyChecks(Probe &p,const Asset &asset,const BodyProfile &profile)
{
    const auto check=[&](const BodyInstance &b,const Hands &pair,std::string name){
        const auto &base=b.snapshot().pose;
        auto pose=p.apply(base,pair);
        if(!name.empty()) {
            M root=glm::translate(M{1},b.snapshot().root.position);
            p.record(name+"_off",base,root);
            p.record(name+"_on",pose,root);
        }
    };
    BodyInstance idleBody{4,asset,&profile,false};
    idleBody.enqueue(StartIdle{});
    for(int t=1;t<=1200;++t){
        if(t==401 || t==801) idleBody.enqueue(SetIdleStance{t==401});
        step(idleBody);
        auto &s=idleBody.snapshot();
        require(s.idle.phase!=IdlePhase::Fault && s.support.kind==SupportKind::KinematicSupport,"Idle support");
        for(auto &a:s.support.anchors)
            require(a.positionError<.0005f && glm::degrees(a.angularError)<.2f,"Support tolerance");
        Hands pair=transition(p,Rest,Open,t<=800?t-400:920-t);
        check(idleBody,pair,t==400||t==460||t==800||t==860||t==1200?"idle"+std::to_string(t):"");
    }
    // Reserved: simultaneous mirrored wrist paths, independent asynchronous digits.
    BodyInstance b{5,asset,&profile,false};
    b.enqueue(SetDirectMode{true});
    for(int t=0;t<=480;++t){
        float u=static_cast<float>(ramp(std::min(t,480-t),0,240));
        for(unsigned s:{0u,1u}){
            const float sign=s?-1.f:1.f;
            b.enqueue(SetCoordinate{s?J::RightElbow:J::LeftElbow,0,glm::radians(49.f)});
            b.enqueue(SetCoordinate{s?J::RightElbow:J::LeftElbow,1,glm::radians(sign*(u*140-70))});
            b.enqueue(SetCoordinate{s?J::RightWrist:J::LeftWrist,0,glm::radians(2.5f+sign*(u*55-27.5f))});
            b.enqueue(SetCoordinate{s?J::RightWrist:J::LeftWrist,1,glm::radians(sign*(15-30*u))});
        }
        step(b);
        int phase=std::min(t,480-t);
        auto l=transition(p,Open,Oppose,phase-36),r=transition(p,Partial,Rest,phase-75);
        check(b,{l[0],r[1]},t%60==0?"axes"+std::to_string(t):"");
    }
    std::set<std::pair<unsigned,unsigned>> take={{4,43},{16,107},{29,233},{37,139},
        {42,43},{54,111},{66,164},{67,251},{75,151}};
    fs::create_directory(p.dir/"reach");
    checkReach(asset,profile,p.dir/"reach",[&](const BodyInstance &body,unsigned t){
        const unsigned id=static_cast<unsigned>(body.id());
        if(take.erase({id,t})){
            Hands pair=shape(p,static_cast<Shape>(id%4));
            check(body,pair,"reach"+std::to_string(id)+"-"+std::to_string(t));
        }
    });
    require(take.empty(),"Reach snapshots missing");
}

// Stored 3V world deltas already include placement and leg IK. Compose the
// bind-space hand FK with the moving wrist. All other deltas stay bit exact.
void nearCloth(Probe &p,const fs::path &cyclesDir)
{
    std::ifstream nodes(cyclesDir/"nodes.txt");
    for(auto &n:p.a.nodes()){
        std::string name;
        require(bool(nodes>>name) && name==n.name,"3V node order");
    }
    auto trial=[&](std::string name,std::vector<M> world,bool all){
        for(int k=-1;k<(all?4:1);++k) {
            auto base=p.apply(p.bind,k<0?Hands{}:shape(p,static_cast<Shape>(k)));
            auto d=world;
            if(k>=0) for(auto &j:p.hand.joints()){
                auto wrist=p.rig.jointNode(j.side?J::RightWrist:J::LeftWrist);
                d[j.node]=world[wrist]*base.globals[j.node]*glm::inverse(p.a.nodes()[j.node].globalBindTransform);
            }
            for(size_t i=0;i<d.size();++i) base.globals[i]=d[i]*p.a.nodes()[i].globalBindTransform;
            animation::buildSkinningPalette(p.a.skeleton(),base.globals,base.palette);
            p.record(name+"_"+(k<0?"off":names[k]),base,M{1},&d);
        }
    };
    std::vector<M> d(p.a.nodes().size());
    for(auto series:{"relaxR","wristR"}){
        std::ifstream frames(cyclesDir/(std::string(series)+".f32"),std::ios::binary);
        bool relax=series[0]=='r';
        for(int t:relax?std::vector<int>{0,313,314,1654,1992}:std::vector<int>{0,360,738,739,740,1229,1992}){
            auto size=d.size()*sizeof(M);
            frames.seekg(size*t);
            require(bool(frames.read(reinterpret_cast<char*>(d.data()),size)),"Missing cycle tick");
            trial(series+std::to_string(t),d,(relax?t==314:t==360||t==739));
        }
    }
    std::ifstream pose(cyclesDir.parent_path()/"samples/relaxed.txt");
    for(size_t i=0;i<d.size();++i){
        std::string name;
        pose>>name;
        require(name==p.a.nodes()[i].name,"Relaxed order");
        for(int r=0;r<4;++r) for(int c=0;c<4;++c) pose>>d[i][c][r];
    }
    require(bool(pose),"Missing Relaxed");
    trial("static",d,true);
}

void controls(const fs::path &dest,const Asset &a,const BodyProfile &profile){
    require(fs::create_directory(dest),"New sample folder required");
    BodyInstance trial{1,a,&profile,false};
    direct(dest,trial,true);
    legs(dest,trial,true);
    BodyInstance cycle{2,a,&profile,false};
    idle(dest,cycle,true);
    BodyInstance wrists{3,a,&profile,false};
    reach(dest,wrists);
}
