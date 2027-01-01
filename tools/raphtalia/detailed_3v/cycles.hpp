// Keep one BodyInstance alive from t=0 through both placements (out and back).
// All inputs are direct commands. There is no live Reach or support planner in this loop.
using Feet = std::array<M,2>;
using Replay = std::map<int,std::vector<Commands>>;
constexpr double hz = 1./runtime::BodyStepSeconds;

double ramp(int tick, int start, int end)
{
    const double x=std::clamp(double(tick-start)/(end-start),0.,1.);
    return x*x*x*(10+x*(-15+6*x));
}

struct Trajectory {
    static constexpr int end=1968, last=end+24;
    int t, u;
    unsigned swing;
    V root;
    float height, distance;
    Trajectory(int tick, unsigned foot, double length)
        : t(tick),u(std::max(0,std::min(t,end-t))),swing(foot)
    {
        const double sign=swing?1.:-1.;
        const double shift=ramp(u,0,180), transfer=ramp(u,720,960);
        root=V{sign*(.015*shift-.027*transfer),-.008*shift,.012*transfer};
        height=float(.040*(ramp(u,180,360)-ramp(u,480,672)));
        distance=float(length*ramp(u,360,480));
    }
    const char *phase() const {
        if(!t) return "start";
        if(t<=180) return "shift";
        if(t<=360) return "lift";
        if(t<=480) return "forward";
        if(t<=672) return "lower";
        if(t<=720) return "plant";
        if(t<=960) return "transfer";
        if(t<=1008) return "pause";
        if(t<=1248) return "unload";
        if(t<=1296) return "plant2";
        if(t<=1488) return "relift";
        if(t<=1608) return "back";
        if(t<=1788) return "land";
        if(t<=1968) return "center";
        return "rest";
    }
};

// Exact imported palette on the low shoe mesh, in addition to the four
// calibrated contact points. No re-estimation of the floor on later frames.
struct SoleMesh {
    struct Point { glm::vec4 p; int id[4]; float w[4]; };
    std::vector<Point> low[2];
    explicit SoleMesh(const model::ModelAsset &asset) {
        for(const auto &m:asset.meshes()) for(const auto &v:m.vertices) if(v.position.y<.070f) {
            Point a{};
            a.p=glm::vec4(v.position,1);
            for(int k=0;k<4;++k) {
                a.id[k]=v.boneIds[k];
                a.w[k]=v.boneWeights[k];
            }
            low[v.position.x>0 ? 0:1].push_back(a);
        }
        std::cout<<"low vertices "<<low[0].size()<<' '<<low[1].size()<<'\n';
    }
    float minimum(const BodyInstance &body, unsigned s) const {
        const auto &pal=body.snapshot().pose.palette;
        float y=1;
        for(const auto &v:low[s]){
            glm::vec4 q{0};
            for(int k=0;k<4;++k) if(v.id[k]>=0) q+=v.w[k]*(pal[v.id[k]]*v.p);
            require(std::isfinite(q.y) && std::abs(q.w-1)<1.e-5f,"Shoe skin");
            y=std::min(y,q.y/q.w);
        }
        return y+body.snapshot().root.position.y;
    }
};

struct Differences {
    std::vector<double> prev,vel,start;
    glm::dvec3 root{0},speed{0};
    void measure(const BodyInstance &body,int t,std::ostream &out) {
        const auto &ctl=*body.control();
        const auto pos=glm::dvec3(body.snapshot().root.position), v=(pos-root)*hz;
        double rv=glm::length(v), ra=glm::length(v-speed)*hz;
        root=pos; speed=v;
        double peakV[2]{}, peakA[2]{}, margin=1e6, qError=0;
        size_t i=0;
        for(const auto &j:ctl.binding().profile().joints) {
            const bool leg=j.id==J::LeftHip || j.id==J::LeftKnee || j.id==J::LeftAnkle ||
                           j.id==J::RightHip || j.id==J::RightKnee || j.id==J::RightAnkle;
            for(size_t k=0;k<j.coordinates.size();++k,++i) {
                const double q=ctl.coordinate(j.id,k);
                const auto &d=j.coordinates[k];
                require(q>=d.lower && q<=d.upper,"Joint limit "+j.name);
                if(!t) { start.push_back(q); prev.push_back(q); vel.push_back(0); }
                const double dq=(q-prev.at(i))*hz;
                peakV[leg]=std::max(peakV[leg],std::abs(dq));
                peakA[leg]=std::max(peakA[leg],std::abs(dq-vel[i])*hz);
                margin=std::min({margin,q-d.lower,d.upper-q});
                qError=std::max(qError,std::abs(q-start[i]));
                prev[i]=q; vel[i]=dq;
            }
        }
        require(i==46,"DOFs");
        out<<','<<rv<<','<<ra<<','<<peakV[1]<<','<<peakA[1]<<','<<peakV[0]<<','<<peakA[0]
           <<','<<glm::degrees(margin)<<','<<glm::degrees(qError);
    }
};

Commands upperPose(const BodyInstance &b) {
    Commands upper;
    const auto &c=*b.control();
    for(J j:{J::Chest,J::LeftClavicle,J::RightClavicle,J::LeftShoulder,J::RightShoulder,
             J::LeftElbow,J::RightElbow,J::LeftWrist,J::RightWrist}) {
        const auto &rig=c.binding();
        for(size_t k=0;k<rig.profile().joints[rig.jointIndex(j)].coordinates.size();++k)
            upper.push_back({j,k,c.coordinate(j,k)});
    }
    return upper;
}

int setUpper(BodyInstance &body,const Trajectory &path,const std::string &action,const Replay &motion) {
    if(action=="arm") {
        const int id=path.swing ? 66 : 29;
        const auto &poses=motion.at(id);
        const int tick=std::clamp(path.u-(path.swing ? 508:389),0,int(poses.size())-1);
        for(auto c:poses.at(tick)) body.enqueue(c);
        return tick;
    }
    if(action=="wrist"){
        // Reach the static right wrist test first, then turn as in the torso sample.
        const float hand=float(ramp(path.u,0,360)), turn=float(ramp(path.u,480,960));
        body.enqueue(SetCoordinate{J::RightWrist,0,glm::radians(-22.f*hand)});
        body.enqueue(SetCoordinate{J::RightWrist,1,glm::radians(-12.f*hand)});
        body.enqueue(SetCoordinate{J::Lumbar,2,glm::radians(-8.f*turn)});
        body.enqueue(SetCoordinate{J::Thorax,2,glm::radians(-10.f*turn)});
        body.enqueue(SetCoordinate{J::Chest,2,glm::radians(-9.f*turn)});
    }
    if(action=="relax"){
        for(J j:{J::LeftShoulder,J::RightShoulder}) {
            body.enqueue(SetCoordinate{j,0,glm::radians(3.f)});
            body.enqueue(SetCoordinate{j,1,glm::radians(-9.f)});
        }
        for(J j:{J::LeftElbow,J::RightElbow}) body.enqueue(SetCoordinate{j,0,glm::radians(8.f)});
    }
    return -1;
}

void runCycle(const Asset &asset,const BodyProfile &profile,const fs::path &dir,
              std::string action,unsigned swing,const Replay &motion,const SoleMesh &mesh,
              const std::array<SoleContact,2> &contacts,const Feet &anchors,std::ostream &table)
{
    BodyInstance body{100,asset,&profile,false};
    body.enqueue(SetDirectMode{true});
    step(body);
    const auto &control=*body.control();
    const auto &rig=control.binding();
    const std::string name=action+(swing ? "R":"L");
    std::ofstream fk(dir/(name+".f32"),std::ios::binary);
    std::vector<M> start;
    Differences diff;
    M landed{1};
    std::cout<<name<<std::endl;
    for(int t=0;t<=Trajectory::last;++t) {
        Trajectory path(t,swing,action=="short" ? .080:.100);
        Feet goal=anchors;
        goal[swing][3]+=glm::vec4(0,path.height,path.distance,0);
        const M root=glm::translate(M{1},path.root);
        const int recorded=setUpper(body,path,action,motion);
        for(unsigned s=0;s<2;++s) {
            const auto side=s ? LegSide::Right:LegSide::Left;
            // control is the previous successful step. The torso does not parent either hip.
            const auto ik=solveLegPose(control,side,contacts[s],root,goal[s]);
            if(!ik.success) {
                std::cerr<<name<<" tick="<<t<<" "<<path.phase()<<" side="<<s<<" error mm="
                         <<ik.positionError*1000<<" deg="<<glm::degrees(ik.angularError)<<'\n';
                throw std::runtime_error(ik.reason);
            }
            size_t k=0;
            for(J j:legJoints(side))
                for(size_t i=0;i<profile.joints[rig.jointIndex(j)].coordinates.size();++i)
                    body.enqueue(SetCoordinate{j,i,ik.coordinates.at(k++)});
        }
        body.enqueue(SetRoot{{path.root}});
        const auto pending=body.pendingCommands();
        step(body);
        require(body.results().size()==pending && body.snapshot().root.position==path.root,"Missed input");
        table<<name<<','<<t<<','<<path.phase()<<','<<recorded<<','<<path.root.x*1000<<','<<path.root.y*1000
             <<','<<path.root.z*1000<<','<<path.distance*1000<<','<<path.height*1000;
        diff.measure(body,t,table);
        const auto &g=body.snapshot().pose.globals;
        for(unsigned s : {1u-swing,swing}) {
            auto a=glm::translate(M{1},body.snapshot().root.position)*
                   rig.effectorFrame(s ? E::RightSole:E::LeftSole,g)*contacts[s].soleFromContact;
            const auto err=glm::distance(V(a[3]),V(goal[s][3]));
            const auto angle=glm::length(orientationResidual(glm::quat_cast(glm::mat3(goal[s])),
                                                            glm::quat_cast(glm::mat3(a))));
            float lo=1,hi=-1;
            for(auto point:contacts[s].points) {
                const auto y=(a*glm::vec4(point,1)).y;
                lo=std::min(lo,y); hi=std::max(hi,y);
            }
            const auto bottom=mesh.minimum(body,s);
            require(err<=SupportPositionTolerance && angle<=SupportAngularTolerance,"Target tolerance");
            for(float y:{lo,hi,bottom})
                require(y>=-SupportSurfaceTolerance && std::abs(y-goal[s][3].y)<=SupportSurfaceTolerance,"Floor tolerance");
            table<<','<<1000*err<<','<<glm::degrees(angle)<<','<<1000*lo<<','<<1000*hi<<','<<1000*bottom
                 <<','<<1000*a[3].x<<','<<1000*a[3].y<<','<<1000*a[3].z;
            if(s==swing) {
                if(t==672) landed=a;
                if(t>=672 && t<=1296)
                    table<<','<<1000*glm::distance(V(landed[3]),V(a[3]))<<','
                         <<glm::degrees(glm::length(orientationResidual(glm::quat_cast(glm::mat3(landed)),
                                                                          glm::quat_cast(glm::mat3(a)))));
                else table<<",,";
            }
        }
        if(!t) start=g;
        double drift=0;
        for(size_t i=0;i<g.size();++i){
            auto delta=root*g[i]*glm::inverse(asset->nodes()[i].globalBindTransform);
            static_assert(sizeof(M)==64);
            fk.write(reinterpret_cast<const char*>(&delta),sizeof(M));
            drift=std::max(drift,1000.*glm::distance(V((root*g[i])[3]),V(start[i][3])));
        }
        table<<','<<drift<<'\n';
        if(t==0 || t==480 || t==672 || t==960 || t==1788 || t==Trajectory::last)
            capture(dir,name+"_"+std::to_string(t),body);
    }
    fk.close();
    require(fk.good(),"Incomplete FK");
}

void cycles(const Asset &asset,const BodyProfile &profile,const fs::path &dir,std::string mode) {
    require(mode=="cycles" || mode=="holdout","Invalid mode");
    BodyInstance reference{10,asset,&profile,false};
    reference.enqueue(SetDirectMode{true});
    reference.enqueue(EnableSupport{});
    step(reference);
    const auto contacts=calibrateSoleContacts(reference.control()->binding());
    const auto &goals=reference.snapshot().support.anchors;
    const Feet anchors{goals[0].desiredWorld,goals[1].desiredWorld};
    SoleMesh mesh(*asset);
    std::ofstream table(dir/"ticks.csv"), meta(dir/"nodes.txt");
    for(const auto &n:asset->nodes()) meta<<n.name<<'\n';
    table<<std::setprecision(10)<<"series,t,phase,replay,rx_mm,ry_mm,rz_mm,forward_mm,lift_mm,"
        "root_v,root_a,leg_v,leg_a,upper_v,upper_a,margin_deg,return_q_deg";
    for(std::string prefix:{"fixed","moving"})
        for(auto metric:{"mm","deg","min","max","skin","x","y","z"}) table<<','<<prefix<<'_'<<metric;
    table<<",landed_d_mm,landed_d_deg,return_nodes_mm\n";
    Replay replay;
    auto run=[&](std::string action,unsigned s) {
        runCycle(asset,profile,dir,action,s,replay,mesh,contacts,anchors,table);
    };
    if(mode=="cycles"){
        for(unsigned s:{0u,1u}) run("calm",s);
        checkReach(asset,profile,dir,[&](const BodyInstance &b,unsigned t){
            if(b.id()==29 || b.id()==66) {
                auto &frames=replay[int(b.id())];
                require(t==frames.size(),"Reach frame");
                frames.push_back(upperPose(b));
            }
        });
        for(unsigned s:{0u,1u}) run("arm",s);
        run("wrist",1);
        run("relax",1);
    } else {
        for(unsigned s:{0u,1u}) run("short",s);
    }
    table.close();
    require(table.good(),"Incomplete tick log");
}
