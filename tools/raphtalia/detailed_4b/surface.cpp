// Independent replay of Detailed 4A world-space palettes. No HandSphereContact
// region labels, pad selections or controller status enter these measurements.
#include "julia/model_import/ModelImporter.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <thread>

using namespace julia;
namespace fs = std::filesystem;
using V = glm::vec3;
using D = glm::dvec3;
using M = glm::mat4;
using Palette = std::array<M,67>;
struct Frame {
    Palette matrices;
    V center;
    bool hasSphere() const {return center!=V(0);} // grip.cpp uses zero only in Empty.
};
static_assert(sizeof(Frame)==4300);
constexpr int Wrist=18, FirstThumb=19, LastFinger=33;

// Exact Euclidean distance from a point to a triangle, including all edges.
double sq(D v) { return glm::dot(v,v); }
D closest(D x,D a,D b,D c) {
    auto e= b-a, f=c-a, v=x-a;
    auto n=glm::cross(e,f);
    double area=sq(n);
    double u=glm::dot(glm::cross(v,f),n), w=glm::dot(glm::cross(e,v),n);
    if(area>0 && u>=0 && w>=0 && u+w<=area) {
        return a+(u*e+w*f)/area;
    }
    auto edge=[](D p,D d){return p-d*(sq(d)>0?std::clamp(glm::dot(p,d)/sq(d),0.,1.):0.);};
    return x-std::min({edge(v,e),edge(v,f),edge(x-b,c-b)},[](D l,D r){return sq(l)<sq(r);});
}

// A pad label on a broad triangle can extend back to the joint. Clip it to
// the longitudinal half-space before measuring the 2/5 mm distal sections.
double sectionGap(D ball,D joint,D axis,double offset,const std::array<D,3> &face) {
    std::array<D,4> points;
    int n=0;
    auto u=face.back();
    for(auto v:face){
        double p=glm::dot(u-joint,axis)-offset,q=glm::dot(v-joint,axis)-offset;
        if((p>=0)!=(q>=0)) points[n++]=u+(v-u)*(p/(p-q));
        if(q>=0) points[n++]=v;
        u=v;
    }
    double best=1.e9;
    for(int j=2;j<n;++j) best=std::min(best,glm::length(ball-closest(ball,points[0],points[j-1],points[j]))*1000.-22.);
    return best;
}

// Separating axes, including in-plane normals for coplanar triangles.
bool intersects(D a,D b,D c,D p,D q,D r) {
    auto sep=[&](D axis){
        auto d=[&](D x){return glm::dot(axis,x-a);};
        double db=d(b),dc=d(c),dp=d(p),dq=d(q),dr=d(r);
        return std::max({0.,db,dc})<std::min({dp,dq,dr}) ||
               std::min({0.,db,dc})>std::max({dp,dq,dr});
    };
    D n=glm::cross(b-a,c-a), m=glm::cross(q-p,r-p);
    if(sq(n)==0 || sq(m)==0 || sep(n) || sep(m)) return false;
    for(auto u:{b-a,c-b,a-c}) for(auto v:{q-p,r-q,p-r})
        if(sep(glm::cross(u,v))) return false;
    if(sq(glm::cross(n,m))<=sq(n)*sq(m)*1.e-18)
        for(auto u:{b-a,c-b,a-c,q-p,r-q,p-r}) if(sep(glm::cross(n,u))) return false;
    return true;
}

struct Box {
    V lo{1e30f},hi{-1e30f};
    void extend(V p){lo=glm::min(lo,p); hi=glm::max(hi,p);}
    bool overlaps(const Box &b) const {
        return lo.x<=b.hi.x && b.lo.x<=hi.x && lo.y<=b.hi.y && b.lo.y<=hi.y && lo.z<=b.hi.z && b.lo.z<=hi.z;
    }
    double dist2(V p) const {return sq(D(p)-D(glm::clamp(p,lo,hi)));}
};
enum Mask { Hand=1, Digit=2, Thumb=4 };
struct Vertex {
    V bind{};
    glm::ivec4 ids{};
    glm::vec4 weights{};
    unsigned welded=0,mask=0;
    int strongest() const {
        int j=0;
        for(int k=1;k<4;++k) if(weights[k]>weights[j]) j=k;
        return ids[j];
    }
    V skin(const Palette &pose) const {
        M m(0.f);
        for(int k=0;k<4;++k) if(weights[k]>0) m+=pose[ids[k]]*weights[k];
        return V(m*glm::vec4(bind,1.f));
    }
};
struct Face {
    unsigned a,b,c,id,mask;
    V center;
};
struct Node {
    unsigned begin,end,left=0,right=0,mask=0;
    bool leaf() const {return !left;}
};
struct Geometry {
    std::vector<Vertex> vertices;
    std::vector<Face> faces;
    std::vector<Node> tree;
    std::vector<unsigned> changed,refit;
    unsigned skin,kimono,skirt;
    unsigned split(unsigned start,unsigned end){
        unsigned i=unsigned(tree.size());
        tree.push_back({start,end});
        Box box;
        for(unsigned k=start;k<end;++k) {box.extend(faces[k].center);tree[i].mask|=faces[k].mask;}
        if(end-start>3){
            V d=box.hi-box.lo;
            int axis=d.x>d.y?0:1;
            if(d.z>d[axis]) axis=2;
            unsigned mid=(start+end)/2;
            auto byAxis=[axis](const Face &a,const Face &b){return a.center[axis]<b.center[axis];};
            std::nth_element(faces.begin()+start,faces.begin()+mid,faces.begin()+end,byAxis);
            tree[i].left=split(start,mid);
            tree[i].right=split(mid,end);
        }
        if(tree[i].mask&Digit) refit.push_back(i);
        return i;
    }
    explicit Geometry(const model::ModelAsset &a) {
        // Weld only for adjacency, with the 1 micrometre key from hand_pose_audit.
        std::map<std::array<int,3>,unsigned> shared;
        auto load=[&](int index,unsigned count){
            auto &mesh=a.meshes().at(index);
            if(mesh.indices.size()!=count*3) throw std::runtime_error("Unexpected 4A material");
            unsigned first=unsigned(vertices.size()), begin=unsigned(faces.size());
            for(auto &x:mesh.vertices){
                V p=x.position;
                auto key=std::array{int(std::lround(p.x*1.e6)),int(std::lround(p.y*1.e6)),int(std::lround(p.z*1.e6))};
                Vertex v{p,x.boneIds,x.boneWeights,shared.try_emplace(key,unsigned(shared.size())).first->second};
                float total=0;
                for(int k=0;k<4;++k) if(v.weights[k]>0){
                    total+=v.weights[k];
                    int id=v.ids[k];
                    if(id<0||id>=67) throw std::runtime_error("Invalid skin indices");
                    if(id>=Wrist && id<=LastFinger) v.mask|=Hand;
                    if(id>=FirstThumb && id<=LastFinger) v.mask|=Digit;
                    if(id>=FirstThumb && id<FirstThumb+3) v.mask|=Thumb;
                }
                if(!(total>0)) throw std::runtime_error("Missing skin weights");
                v.weights/=total;
                if(v.mask&Digit) changed.push_back(unsigned(vertices.size()));
                vertices.push_back(v);
            }
            for(unsigned j=0;j<count;++j) {
                auto x=first+mesh.indices[j*3],y=first+mesh.indices[j*3+1],z=first+mesh.indices[j*3+2];
                faces.push_back({x,y,z,j,vertices[x].mask|vertices[y].mask|vertices[z].mask,
                                 (vertices[x].bind+vertices[y].bind+vertices[z].bind)/3.f});
            }
            return split(begin,unsigned(faces.size()));
        };
        skin=load(20,12334);
        kimono=load(19,104514);
        skirt=load(18,163758);
    }
};
using Pairs=std::vector<std::pair<unsigned,unsigned>>;
struct Contacts {
    Pairs selfL, digitL, hand02, hand03, p02, p03, p23;
};
struct Pad {
    double gap=1.e9,along=0,inside=0,facing=0,normalToBall=0,normalToPad=0;
    unsigned face=0;
    double gap2=1.e9,gap5=1.e9;
};
struct Metrics {
    Contacts active,control;
    double skinGap=0, kimonoGap=0, skirtGap=0;
    double stretch=0, thumbStretch=0, minArea=1, thumbArea=1, step=0, step2=0;
    unsigned area50=0, thumb50=0, worstThumb=0;
    std::array<Pad,5> pads;
};

// Refit the same hierarchy for each FK sample. A second pass keeps the entire
// body fixed and replaces only the 15 left digits with their wrist-relative Bind.
// This includes the small number of finger weights on the sleeve.
struct Replay {
    const Geometry &g;
    std::vector<V> x;
    std::vector<Box> box;
    explicit Replay(const Geometry &geom):g(geom),x(g.vertices.size()),box(g.tree.size()){}
    void refit(unsigned i){
        const auto &n=g.tree[i];
        if(!n.leaf()) {
            box[i]={glm::min(box[n.left].lo,box[n.right].lo),glm::max(box[n.left].hi,box[n.right].hi)};
            return;
        }
        Box b;
        for(unsigned j=n.begin;j<n.end;++j){
            const auto &f=g.faces[j];
            b.extend(x[f.a]); b.extend(x[f.b]); b.extend(x[f.c]);
        }
        box[i]=b;
    }
    double nearest(unsigned i,V p,double best=1.e30) const {
        if(box[i].dist2(p)>=best) return best;
        auto &n=g.tree[i];
        if(!n.leaf()){
            auto a=n.left,b=n.right;
            if(box[a].dist2(p)>box[b].dist2(p)) std::swap(a,b);
            return nearest(b,p,nearest(a,p,best));
        }
        for(unsigned j=n.begin;j<n.end;++j) {
            auto &f=g.faces[j];
            best=std::min(best,sq(D(p)-closest(p,x[f.a],x[f.b],x[f.c])));
        }
        return best;
    }
    bool hit(const Face &a,const Face &b) const {
        for(auto u:{a.a,a.b,a.c}) for(auto v:{b.a,b.b,b.c})
            if(g.vertices[u].welded==g.vertices[v].welded) return false;
        Box s,t;
        s.extend(x[a.a]);s.extend(x[a.b]);s.extend(x[a.c]);
        t.extend(x[b.a]);t.extend(x[b.b]);t.extend(x[b.c]);
        return s.overlaps(t) && intersects(x[a.a],x[a.b],x[a.c],x[b.a],x[b.b],x[b.c]);
    }
    enum Group { Self, SkinKimono, SkinSkirt, KimonoSkirt };
    void pairs(unsigned i,unsigned j,Group kind,Contacts &c) const {
        auto &a=g.tree[i],&b=g.tree[j];
        if(kind==Self && !((a.mask|b.mask)&Hand)) return;
        if(!box[i].overlaps(box[j])) return;
        if(i==j && !a.leaf()){
            pairs(a.left,a.left,kind,c);pairs(a.left,a.right,kind,c);pairs(a.right,a.right,kind,c);
        } else if(!a.leaf() && (b.leaf() || a.end-a.begin>=b.end-b.begin)) {
            pairs(a.left,j,kind,c); pairs(a.right,j,kind,c);
        } else if(!b.leaf()){
            pairs(i,b.left,kind,c);pairs(i,b.right,kind,c);
        } else {
            for(unsigned u=a.begin;u<a.end;++u) for(unsigned v=i==j?u+1:b.begin;v<b.end;++v) {
                auto &s=g.faces[u],&t=g.faces[v];
                if(!hit(s,t)) continue;
                std::pair p{s.id,t.id};
                if(kind==Self){
                    if((s.mask|t.mask)&Hand) c.selfL.push_back(p);
                    if((s.mask|t.mask)&Digit) c.digitL.push_back(p);
                } else if(kind==SkinKimono){
                    if(s.mask&Hand) c.hand02.push_back(p);
                    c.p02.push_back(p);
                } else if(kind==SkinSkirt){
                    if(s.mask&Hand) c.hand03.push_back(p);
                    c.p03.push_back(p);
                } else c.p23.push_back(p);
            }
        }
    }
    void contacts(Contacts &c) const {
        pairs(g.skin,g.skin,Self,c);
        pairs(g.skin,g.kimono,SkinKimono,c);
        pairs(g.skin,g.skirt,SkinSkirt,c);
        pairs(g.kimono,g.skirt,KimonoSkirt,c);
    }
    void deformations(Metrics &m,const Frame *f,size_t tick) const {
        auto &skin=g.tree[g.skin];
        for(unsigned i=skin.begin;i<skin.end;++i){
            auto [a,b,c,id,mask,center]=g.faces[i];
            if(!(mask&Hand)) continue;
            auto bind=[&](unsigned k){return D(g.vertices[k].bind);};
            double before=sq(glm::cross(bind(b)-bind(a),bind(c)-bind(a)));
            if(before>0){
                double area=std::sqrt(sq(glm::cross(D(x[b])-D(x[a]),D(x[c])-D(x[a])))/before);
                m.minArea=std::min(m.minArea,area);
                m.area50+=std::abs(area-1.)>.5;
                if(mask&Thumb){
                    m.thumbArea=std::min(m.thumbArea,area);
                    m.thumb50+=std::abs(area-1.)>.5;
                }
            }
            for(auto [u,v]:{std::pair{a,b},std::pair{b,c},std::pair{c,a}}){
                double length=sq(bind(u)-bind(v));
                if(length>0){
                    double stretch=std::sqrt(sq(D(x[u])-D(x[v]))/length);
                    m.stretch=std::max(m.stretch,stretch);
                    if(((g.vertices[u].mask|g.vertices[v].mask)&Thumb) && stretch>m.thumbStretch){
                        m.thumbStretch=stretch;m.worstThumb=id;
                    }
                }
                if(tick>0){
                    auto &p=g.vertices[u];
                    D y=p.skin(f[-1].matrices);
                    m.step=std::max(m.step,glm::length(D(x[u])-y)*1000.);
                    if(tick>1) m.step2=std::max(m.step2,glm::length(D(x[u])-2.*y+D(p.skin(f[-2].matrices)))*1000.);
                }
            }
        }
    }
    // No normal or contact filter. Search every distal triangle (two or more
    // vertices strongest on that bone). Compare its actual winding and position
    // with the anatomical pad hemisphere defined by 4A measure.py::patches.
    void pads(const model::ModelAsset &asset,const Frame &f,const Palette &bind,Metrics &m) const {
        const auto node=[&](int k){return asset.nodes()[asset.bones()[k].nodeIndex].globalBindTransform;};
        D distal=glm::normalize(D(node(Wrist)[1]));
        D radial=glm::normalize(glm::cross(distal,D(1,0,0))), palmar=glm::cross(distal,radial);
        D ball=f.center;
        auto &skin=g.tree[g.skin];
        for(unsigned i=skin.begin;i<skin.end;++i){
            auto [a,b,c,id,mask,center]=g.faces[i];
            if(!(mask&Digit)) continue;
            int u=g.vertices[a].strongest(),v=g.vertices[b].strongest(),w=g.vertices[c].strongest();
            int k=u==v||u==w?u:v==w?v:-1;
            if(k<FirstThumb+2 || k>LastFinger || (k-FirstThumb)%3!=2) continue;
            auto &p=m.pads[(k-FirstThumb)/3];
            auto q=closest(ball,x[a],x[b],x[c]);
            double gap=glm::length(ball-q)*1000.-22.;
            if(gap>=p.gap5) continue;
            D proximal=D(node(k-1)[3]-node(k-2)[3]), axis=glm::normalize(D(node(k)[1]));
            D n=k==FirstThumb+2?-.1*radial+.4*distal-.95*palmar:glm::cross(glm::cross(proximal,palmar),axis);
            auto world=f.matrices[k]*glm::inverse(bind[k]);
            D origin=world*node(k)[3];
            auto turn=[&](D d){return glm::normalize(glm::dmat3(world)*d);};
            auto g2=std::min(p.gap2,sectionGap(ball,origin,turn(axis),.002,{x[a],x[b],x[c]}));
            auto g5=std::min(p.gap5,sectionGap(ball,origin,turn(axis),.005,{x[a],x[b],x[c]}));
            p.gap2=g2;p.gap5=g5;
            if(gap>=p.gap) continue;
            D pad=turn(n-axis*glm::dot(n,axis)), direction=glm::normalize(ball-q);
            D face=glm::normalize(glm::cross(D(x[b])-D(x[a]),D(x[c])-D(x[a])));
            p={gap,glm::dot(q-origin,turn(axis))*1000.,glm::dot(q-origin,pad)*1000.,
               glm::dot(direction,pad),glm::dot(face,direction),glm::dot(face,pad),id,g2,g5};
        }
    }
    void measure(const Frame *f,size_t tick,const Palette &bind,Metrics &m,const model::ModelAsset *sample) {
        for(size_t i=0;i<x.size();++i) x[i]=g.vertices[i].skin(f->matrices);
        for(unsigned i=unsigned(box.size());i>0;--i) refit(i-1);
        contacts(m.active);
        deformations(m,f,tick);
        if(f->hasSphere()){
            auto gap=[&](unsigned i){return std::sqrt(nearest(i,f->center))*1000.-22.;};
            m.skinGap=gap(g.skin);m.kimonoGap=gap(g.kimono);m.skirtGap=gap(g.skirt);
            if(sample) pads(*sample,*f,bind,m);
        }
        auto off=f->matrices;
        auto wrist=off[Wrist]*glm::inverse(bind[Wrist]);
        for(int j=FirstThumb;j<=LastFinger;++j) off[j]=wrist*bind[j];
        for(auto i:g.changed) x[i]=g.vertices[i].skin(off);
        for(auto i:g.refit) refit(i);
        contacts(m.control);
    }
};

void exportReference(const model::ModelAsset &a,const fs::path &dir){
    std::ofstream out(dir/"bones.txt");
    out<<std::setprecision(10);
    for(auto &b:a.bones()){
        auto d=glm::inverse(a.nodes()[b.nodeIndex].globalBindTransform*b.offsetMatrix);
        out<<b.name;
        for(int r=0;r<4;++r) for(int c=0;c<4;++c) out<<" "<<d[c][r];
        out<<'\n';
    }
    std::ofstream skin(dir/"skin.bin",std::ios::binary);
    auto &v=a.meshes().at(20).vertices;
    auto count=std::uint32_t(v.size());
    skin.write(reinterpret_cast<char*>(&count),4);
    for(auto &p:v){
        skin.write(reinterpret_cast<const char*>(&p.position),12);
        skin.write(reinterpret_cast<const char*>(&p.boneIds),16);
        skin.write(reinterpret_cast<const char*>(&p.boneWeights),16);
    }
    if(!skin || !out) throw std::runtime_error("Reference write failure");
}
int main(int argc,char **argv) try {
    if(argc<4) throw std::runtime_error("surface Detailed_4A.fbx frames.bin surface.csv [--export] [--pads 0,120,200|all] [--restart 3999]");
    auto a=model_import::ModelImporter::loadFromFile(fs::canonical(argv[1]),{});
    if(a->boneCount()!=67 || a->bones()[Wrist].name!="hand.l_0160" ||
       a->bones()[LastFinger].name!="c_pinky3.l_0166") throw std::runtime_error("Unexpected palette");
    auto size=fs::file_size(argv[2]);
    if(!size || size%sizeof(Frame)) throw std::runtime_error("Incomplete frames");
    std::vector<Frame> frames(size/sizeof(Frame));
    std::ifstream input(argv[2],std::ios::binary);
    if(!input.read(reinterpret_cast<char*>(frames.data()),std::streamsize(size))) throw std::runtime_error("Read error");
    for(const auto &f:frames)
        if(!std::isfinite(glm::length(f.center)) || std::abs(f.matrices[Wrist][3].w-1.f)>1.e-4f)
            throw std::runtime_error("Invalid world-space frames");
    std::set<size_t> samples,restarts{0};
    for(int i=4;i<argc;++i){
        if(std::string(argv[i])=="--export") exportReference(*a,fs::path(argv[3]).parent_path());
        else if(std::string(argv[i])=="--restart" && i+1<argc){
            auto start=std::stoull(argv[++i]);
            if(start>=frames.size()) throw std::runtime_error("Bad restart index");
            restarts.insert(start);
        }
        else if(std::string(argv[i])=="--pads" && i+1<argc){
            std::string select=argv[++i];
            if(select=="all") for(size_t k=0;k<frames.size();++k) samples.insert(k);
            else {
                std::istringstream list(select);
                for(std::string token;std::getline(list,token,',');) samples.insert(std::stoull(token));
                if(samples.empty() || *samples.rbegin()>=frames.size()) throw std::runtime_error("Bad pad sample");
            }
        } else throw std::runtime_error("Invalid replay option");
    }
    Palette bind;
    auto b=a->skinningMatrices();
    std::copy(b.begin(),b.end(),bind.begin());
    Geometry g(*a);
    std::vector<Metrics> results(frames.size());
    std::atomic_size_t next=0;
    std::vector<std::thread> pool;
    for(unsigned k=0;k<std::clamp(std::thread::hardware_concurrency(),1u,8u);++k) pool.emplace_back([&]{
        Replay run(g);
        for(size_t i;(i=next++)<frames.size();){
            // Do not differentiate across independent BodyInstance recordings.
            const auto tick=i-*std::prev(restarts.upper_bound(i));
            run.measure(&frames[i],tick,bind,results[i],samples.contains(i)?a.get():nullptr);
        }
    });
    for(auto &t:pool) t.join();
    if(!samples.empty()){
        auto path=fs::path(argv[3]);
        std::ofstream out(path.parent_path()/(path.stem().string()+"_pads.csv"));
        out<<"frame,digit,face,gap_mm,along_mm,inside_mm,facing,normalToBall,normalToPad,gapBeyond2_mm,gapBeyond5_mm\n"<<std::fixed<<std::setprecision(6);
        for(auto i:samples) if(frames[i].hasSphere()) for(int k=0;k<5;++k){
            auto &p=results[i].pads[k];
            out<<i<<','<<"TIMRP"[k]<<','<<p.face<<','<<p.gap<<','<<p.along<<','<<p.inside<<','<<p.facing<<','
               <<p.normalToBall<<','<<p.normalToPad<<','<<p.gap2<<','<<p.gap5<<'\n';
        }
        if(!out) throw std::runtime_error("Pad report write failure");
    }
    std::ofstream csv(argv[3]);
    csv<<"frame,skin_mm,kimono_mm,hakama_mm,step_mm,second_mm,stretch,thumbStretch,thumbFace,minArea,thumbMinArea,area50,thumb50";
    for(auto name:{"selfL","digitL","hand02","hand03","p02","p03","p23"})
        csv<<','<<name<<','<<name<<"Off,"<<name<<"New";
    csv<<"\n"<<std::fixed<<std::setprecision(6);
    size_t i=0;
    for(auto &m:results){
        csv<<i<<',';
        if(frames[i++].hasSphere()) csv<<m.skinGap<<','<<m.kimonoGap<<','<<m.skirtGap;
        else csv<<",,";
        csv<<','<<m.step<<','<<m.step2<<','<<m.stretch
           <<','<<m.thumbStretch<<','<<m.worstThumb<<','<<m.minArea<<','<<m.thumbArea<<','<<m.area50<<','<<m.thumb50;
        for(auto p:{&Contacts::selfL,&Contacts::digitL,&Contacts::hand02,&Contacts::hand03,&Contacts::p02,&Contacts::p03,&Contacts::p23}){
            auto &on=m.active.*p,&off=m.control.*p;
            std::sort(off.begin(),off.end());
            auto added=std::count_if(on.begin(),on.end(),[&](auto pair){return !std::binary_search(off.begin(),off.end(),pair);});
            csv<<','<<on.size()<<','<<off.size()<<','<<added;
        }
        csv<<'\n';
    }
    if(!csv) throw std::runtime_error("CSV write failure");
    std::cout<<i<<" FBX samples, left hand vs skin, skin vs kimono/hakama and kimono vs hakama\n";
    return 0;
} catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
