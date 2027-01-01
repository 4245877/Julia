// Detailed 4V. Replay 4A skinning palettes independently of BodyInstance.
// The BVH, Off control, contact pairs and deformation metrics follow the
// 4B surface audit. No runtime contact data or pose labels are consumed.
#include "julia/model_import/ModelImporter.hpp"
#include <glm/gtc/quaternion.hpp>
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
    glm::vec4 xyzw;
    bool hasCube() const {return center!=V(0);} // zero only in Empty
    glm::dmat3 toLocal() const {
        return glm::transpose(glm::mat3_cast(glm::normalize(glm::dquat(xyzw.w,xyzw.x,xyzw.y,xyzw.z))));
    }
};
static_assert(sizeof(Frame)==4316);
constexpr int Wrist=18, FirstThumb=19, LastFinger=33;

double sq(D v) { return glm::dot(v,v); }
// Coordinates below are millimetres in the actual oriented cube frame.
// Minimize the box signed distance on the closed triangle. On each segment
// the squared outside distance is quadratic between slab crossings. Inside,
// the distance is max(|x|,|y|,|z|)-H, linear until two coordinates tie.
// An interior minimum either projects a cube vertex onto the triangle,
// or lies on a body diagonal (three active planes inside). A continuum
// of minimizers extending to the triangle boundary is covered by the edges.
constexpr double H=18.;
using Tri=std::array<D,3>;
struct Nearest {
    double gap=1.e9;
    D skin{},cube{};
    void consider(D p){
        D q=glm::clamp(p,-H,H);
        const auto a=glm::abs(p);
        const int k=a.x>=a.y && a.x>=a.z ? 0 : a.y>=a.z ? 1 : 2;
        const double d=a[k]>H ? glm::length(p-q) : a[k]-H;
        if(d>=gap) return;
        if(d<0) q[k]=std::copysign(H,p[k]);
        *this={d,p,q};
    }
    void edge(D a,D b){
        consider(a); // Each triangle vertex once.
        const auto v=b-a;
        std::array<double,8> cuts{0.,1.};
        int n=2;
        for(int k=0;k<3;++k) if(v[k]!=0) for(double s:{-H,H}){
            double t=(s-a[k])/v[k];
            if(t>0 && t<1) {
                cuts[n++]=t;
                consider(a+v*t);
            }
        }
        std::sort(cuts.begin(),cuts.begin()+n);
        for(int j=1;j<n;++j){
            const double l=cuts[j-1],r=cuts[j];
            if(l>=r) continue;
            const auto m=a+v*((r+l)*.5);
            double u=0,w=0;
            bool outside=false;
            for(int k=0;k<3;++k) if(std::abs(m[k])>H){
                u+=v[k]*(std::copysign(H,m[k])-a[k]);
                w+=v[k]*v[k];
                outside=true;
            }
            if(outside){
                if(w>0 && u>w*l && u<w*r) consider(a+v*(u/w));
            } else {
                for(int k=0;k<3;++k) for(double s:{-1.,1.}){
                    int h=(k+1)%3;
                    double diff=v[k]-s*v[h];
                    if(diff==0) continue;
                    double t=(s*a[h]-a[k])/diff;
                    if(t>l && t<r) consider(a+v*t);
                }
            }
        }
    }
    void triangle(const Tri &t) {
        const auto &[a,b,c]=t;
        const auto e=b-a,f=c-a,n=glm::cross(e,f);
        const double area=sq(n);
        edge(a,b);edge(b,c);edge(c,a);
        if(area==0) return;
        auto interior=[&](D p){
            double u=glm::dot(glm::cross(p-a,f),n),v=glm::dot(glm::cross(e,p-a),n);
            if(u>=0 && v>=0 && u+v<=area) consider(p);
        };
        for(double y:{-H,H}) for(double z:{-H,H}){
            D corner(H,y,z);
            if(double d=glm::dot(corner,n);d!=0) {
                double s=glm::dot(a,n)/d;
                if(std::abs(s)<=1.) interior(corner*s);
            }
            if(gap<=0) continue;
            for(D p:{corner,-corner}){
                const double dist=glm::dot(p-a,n);
                if(dist*dist<gap*gap*area) interior(p-n*(dist/area));
            }
        }
    }
    double inset() const {
        auto p=glm::abs(cube);
        std::array<double,3> m{p.x,p.y,p.z};
        std::sort(m.begin(),m.end());
        return H-m[1];
    }
    std::string side() const {
        std::string s;
        for(int i=0;i<3;++i) if(std::abs(cube[i])>=H-1.e-7){
            s+=cube[i]<0?'-':'+';
            s+="XYZ"[i];
        }
        return s;
    }
    const char *feature() const {
        switch(side().size()){
            case 2:return "face";
            case 4:return "edge";
            default:return "corner";
        }
    }
};
void testDistance(){
    const auto test=[](D a,D b,D c,double want,const char *feature){
        Nearest d; d.triangle({a,b,c});
        if(std::abs(d.gap-want)>1.e-8 || std::string(d.feature())!=feature)
            throw std::runtime_error("Cube/triangle distance self-check failed");
    };
    test({19,2,0},{21,0,1},{23,1,0},1.,"face");
    test({21,17,0},{17,21,0},{22,22,1},std::sqrt(2.),"edge");
    test({25,25,10},{25,10,25},{10,25,25},std::sqrt(12.),"corner");
    // All vertices and edges outside. The diagonal pierces the triangle.
    test({100,100,7},{-100,100,7},{0,-100,7},-11.,"face");
    test({24,10,0},{10,24,0},{22,21,2},-1.,"face");
}

// Retain the 4B longitudinal cuts, now also measuring triangle interiors.
double sectionGap(D joint,D axis,double offset,const Tri &face) {
    std::array<D,4> points;
    int n=0;
    auto u=face.back();
    for(auto v:face){
        double p=glm::dot(u-joint,axis)-offset,q=glm::dot(v-joint,axis)-offset;
        if((p>=0)!=(q>=0)) points[n++]=u+(v-u)*(p/(p-q));
        if(q>=0) points[n++]=v;
        u=v;
    }
    Nearest best;
    for(int j=2;j<n;++j) best.triangle({points[0],points[j-1],points[j]});
    return best.gap;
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
};
struct Basis {
    D origin,axis,volar;
};
using Bases=std::array<Basis,LastFinger+1>;
// The same anatomical axes as 4A. The left wrist is oriented along the
// measured forearm and the dorsal axis is the projection of resource X.
Bases anatomy(const model::ModelAsset &a){
    const auto node=[&](int k){return a.nodes()[a.bones()[k].nodeIndex].globalBindTransform;};
    D distal=glm::normalize(D(241.525,916.953,23.277)-D(179.805,1096.201,0));
    D radial=glm::normalize(glm::cross(distal,D(1,0,0))),palmar=glm::cross(distal,radial);
    Bases axes{};
    for(int k=FirstThumb;k<=LastFinger;++k){
        int first=k-(k-FirstThumb)%3;
        D proximal=D(node(first+1)[3]-node(first)[3]),axis=glm::normalize(D(node(k)[1]));
        D n=first==FirstThumb?-.1*radial+.4*distal-.95*palmar:glm::cross(glm::cross(proximal,palmar),axis);
        axes[k]={D(node(k)[3]),axis,glm::normalize(n-axis*glm::dot(n,axis))};
    }
    return axes;
}

enum Mask { Hand=1, Digit=2, Thumb=4 };
struct Vertex {
    V bind{};
    glm::ivec4 ids{};
    glm::vec4 weights{};
    unsigned welded=0,mask=0;
    bool pad=false;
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
    size_t skinVertices=0;
    Bases axes;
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
    explicit Geometry(const model::ModelAsset &a):axes(anatomy(a)) {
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
                const int k=v.strongest();
                if(k>=FirstThumb && k<=LastFinger && (k-FirstThumb)%3==2){
                    const auto &b=axes[k];
                    v.pad=glm::dot(D(p)-b.origin,b.axis)>.002 && glm::dot(D(x.normal),b.volar)>.28;
                }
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
        skinVertices=vertices.size();
        kimono=load(19,104514);
        skirt=load(18,163758);
    }
};
using Pairs=std::vector<std::pair<unsigned,unsigned>>;
struct Contacts {
    Pairs selfL, digitL, hand02, hand03, p02, p03, p23;
};
struct Pad {
    Nearest hit;
    double along=0,inside=0,facing=0,normalToCube=0,normalToPad=0;
    unsigned face=0;
    int bone=-1;
    bool mask=false;
    double gap2=1.e9,gap5=1.e9;
    bool eligible(double limit) const {
        return mask && hit.gap>=0 && hit.gap<=limit && hit.inset()>=2 &&
               facing>=.65 && normalToCube>=.65;
    }
    const char *surface() const {
        if(bone<FirstThumb || bone>LastFinger) return bone==Wrist?"palm":"other";
        if(inside>0 && normalToPad>.28) return (bone-FirstThumb)%3==2?"pad":"volar";
        if(inside<0 && normalToPad<-.28) return "back";
        return "flank";
    }
};
struct Metrics {
    Contacts active,control;
    Nearest nearest;
    int nearestBone=-1;
    unsigned nearestFace=0,areaFace=0;
    double kimonoGap=0,skirtGap=0;
    double stretch=0,thumbStretch=0,minArea=1,thumbArea=1,step=0,step2=0;
    unsigned area50=0,thumb50=0,worstThumb=0;
    std::array<Pad,5> pads;
    std::vector<Pad> nearSkin;
    bool support(double limit) const {
        if(nearest.gap<=.2 || !pads[0].eligible(limit)) return false;
        if(pads[0].hit.side()!="-Y") return false;
        int count=0;
        for(int k=1;k<5;++k)
            if(pads[k].eligible(limit) && pads[k].hit.side()=="+Y") ++count;
        return count>=3;
    }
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
    // Conservative world AABB for pruning garment BVHs. Distances and
    // witnesses at the leaves use the exact OBB, never its broad phase.
    struct Cube {
        D center,extent;
        glm::dmat3 local;
        explicit Cube(const Frame& f):center(f.center),local(f.toLocal()){
            for(int j=0;j<3;++j) extent[j]=glm::dot(glm::abs(local[j]),D(H*.001));
        }
        D point(V p) const {return local*((D(p)-center)*1000.);}
        double lower(const Box &b) const {
            return sq(glm::max(glm::max(D(b.lo)-center,center-D(b.hi))-extent,D(0)))*1.e6;
        }
    };
    void garment(unsigned i,const Cube &cube,Nearest &best) const {
        const double lower=cube.lower(box[i]);
        if(lower>0 && (best.gap<=0 || lower>=best.gap*best.gap)) return;
        auto &n=g.tree[i];
        if(!n.leaf()){
            auto a=n.left,b=n.right;
            if(cube.lower(box[a])>cube.lower(box[b])) std::swap(a,b);
            garment(a,cube,best);garment(b,cube,best);
            return;
        }
        for(unsigned j=n.begin;j<n.end;++j){
            auto &f=g.faces[j];
            best.triangle({cube.point(x[f.a]),cube.point(x[f.b]),cube.point(x[f.c])});
        }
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
                if(area<m.minArea){m.minArea=area;m.areaFace=id;}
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
    // The broadest search covers the entire skin, including non-pad sides.
    // Rebuild the 4B bind mask from FBX positions, normals and bone IDs
    // independently. The actual normals below come from the posed triangles.
    void scan(const Frame &f,const Cube &cube,const Palette &bind,Metrics &m) const {
        Bases posed{};
        for(int k=FirstThumb;k<=LastFinger;++k){
            const auto world=glm::dmat4(f.matrices[k])*glm::inverse(glm::dmat4(bind[k]));
            const auto turn=[&](D d){return glm::normalize(cube.local*glm::dmat3(world)*d);};
            auto &b=g.axes[k];
            posed[k]={cube.local*(D(world*glm::dvec4(b.origin,1))-cube.center)*1000.,turn(b.axis),turn(b.volar)};
        }
        auto &skin=g.tree[g.skin];
        std::array<double,5> g2,g5;
        g2.fill(1.e9);g5.fill(1.e9);
        for(unsigned i=skin.begin;i<skin.end;++i){
            auto [a,b,c,id,mask,center]=g.faces[i];
            const auto &u=g.vertices[a],&v=g.vertices[b],&w=g.vertices[c];
            const int i1=u.strongest(),i2=v.strongest(),i3=w.strongest();
            const int k=i1==i2||i1==i3?i1:i2==i3?i2:-1;
            const bool digit=k>=FirstThumb && k<=LastFinger;
            const bool distal=digit && (k-FirstThumb)%3==2;
            const auto d=distal?(k-FirstThumb)/3:0;
            const Tri t{cube.point(x[a]),cube.point(x[b]),cube.point(x[c])};
            const D axisGap=glm::max(glm::min(t[0],glm::min(t[1],t[2])),
                                 -glm::max(t[0],glm::max(t[1],t[2])))-D(H);
            const double bound=distal?std::max({m.nearest.gap,g5[d],m.pads[d].hit.gap}):m.nearest.gap;
            if(sq(glm::max(axisGap,D(0)))>std::pow(std::max(bound,1.8),2)) continue;
            Pad p;
            p.hit.triangle(t);
            if(p.hit.gap<m.nearest.gap){
                m.nearest=p.hit;m.nearestFace=id;m.nearestBone=k;
            }
            if(!distal && p.hit.gap>1.8) continue;
            p.bone=k;p.face=id;
            D n=glm::cross(t[1]-t[0],t[2]-t[0]);
            if(sq(n)>0) n=glm::normalize(n);
            D dir=p.hit.cube-p.hit.skin;
            if(sq(dir)>0) dir=glm::normalize(dir);
            p.normalToCube=glm::dot(n,dir);
            if(digit){
                auto [origin,axis,pad]=posed[k];
                p.along=glm::dot(p.hit.skin-origin,axis);
                p.inside=glm::dot(p.hit.skin-origin,pad);
                p.facing=glm::dot(dir,pad);
                p.normalToPad=glm::dot(n,pad);
                if(distal){
                    // Longitudinal cuts deliberately include every distal
                    // triangle, even those not labelled as pads in Bind.
                    if(p.hit.gap<g2[d]) g2[d]=std::min(g2[d],sectionGap(origin,axis,2,t));
                    if(p.hit.gap<g5[d]) g5[d]=std::min(g5[d],sectionGap(origin,axis,5,t));
                    p.mask=(u.pad&&i1==k)+(v.pad&&i2==k)+(w.pad&&i3==k)>=2;
                    if(p.mask && p.hit.gap<m.pads[d].hit.gap) m.pads[d]=p;
                }
            }
            if(p.hit.gap<=1.8) m.nearSkin.push_back(p);
        }
        for(int k=0;k<5;++k){
            m.pads[k].gap2=g2[k];
            m.pads[k].gap5=g5[k];
        }
    }
    void measure(const Frame *f,size_t tick,const Palette &bind,Metrics &m,bool onlySkin) {
        const size_t end=onlySkin?g.skinVertices:x.size();
        for(size_t i=0;i<end;++i) x[i]=g.vertices[i].skin(f->matrices);
        deformations(m,f,tick);
        if(!onlySkin){
            for(unsigned i=unsigned(box.size());i>0;--i) refit(i-1);
            contacts(m.active);
        }
        if(f->hasCube()){
            Cube cube(*f);
            scan(*f,cube,bind,m);
            if(!onlySkin){
                Nearest kimono,skirt;
                garment(g.kimono,cube,kimono);garment(g.skirt,cube,skirt);
                m.kimonoGap=kimono.gap;m.skirtGap=skirt.gap;
            }
        }
        if(onlySkin) return;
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
    testDistance();
    if(argc<4) throw std::runtime_error("surface Detailed_4A.fbx frames.bin surface.csv [--export] [--pads 0,120,200|all] [--restart 3999] [--skin-only]");
    auto a=model_import::ModelImporter::loadFromFile(fs::canonical(argv[1]),{});
    if(a->boneCount()!=67 || a->bones()[Wrist].name!="hand.l_0160" ||
       a->bones()[LastFinger].name!="c_pinky3.l_0166") throw std::runtime_error("Unexpected palette");
    auto size=fs::file_size(argv[2]);
    if(!size || size%sizeof(Frame)) throw std::runtime_error("Incomplete frames");
    std::vector<Frame> frames(size/sizeof(Frame));
    std::ifstream input(argv[2],std::ios::binary);
    if(!input.read(reinterpret_cast<char*>(frames.data()),std::streamsize(size))) throw std::runtime_error("Read error");
    for(const auto &f:frames)
        if(!std::isfinite(glm::length(f.center)) ||
           (f.hasCube() && !(std::abs(glm::length(f.xyzw)-1.f)<1.e-4f)) || std::abs(f.matrices[Wrist][3].w-1.f)>1.e-4f)
            throw std::runtime_error("Invalid world-space frames");
    bool onlySkin=false;
    std::set<size_t> samples,restarts{0};
    for(int i=4;i<argc;++i){
        if(std::string(argv[i])=="--skin-only") onlySkin=true;
        else if(std::string(argv[i])=="--export") exportReference(*a,fs::path(argv[3]).parent_path());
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
            run.measure(&frames[i],tick,bind,results[i],onlySkin);
        }
    });
    for(auto &t:pool) t.join();
    if(!samples.empty()){
        auto path=fs::path(argv[3]);
        std::ofstream out(path.parent_path()/(path.stem().string()+"_pads.csv"));
        std::ofstream nearOut(path.parent_path()/(path.stem().string()+"_near.csv"));
        const auto header="frame,digit,face,gap_mm,along_mm,inside_mm,facing,normalToCube,normalToPad,gapBeyond2_mm,gapBeyond5_mm,feature,side,inset_mm,cubeX_mm,cubeY_mm,cubeZ_mm,surface,engage,release,bone,mask,skinX_mm,skinY_mm,skinZ_mm\n";
        out<<header<<std::fixed<<std::setprecision(6);
        nearOut<<header<<std::fixed<<std::setprecision(6);
        for(auto i:samples) if(frames[i].hasCube()){
            const auto row=[&](std::ostream &s,const Pad &p){
                const auto &h=p.hit;
                char digit=p.bone>=FirstThumb && p.bone<=LastFinger?"TIMRP"[(p.bone-FirstThumb)/3]:p.bone==Wrist?'H':'?';
                s<<i<<','<<digit<<','<<p.face<<','<<h.gap<<','<<p.along<<','<<p.inside<<','<<p.facing<<','
                 <<p.normalToCube<<','<<p.normalToPad<<',';
                if(p.gap2<1.e9) s<<p.gap2;
                s<<',';
                if(p.gap5<1.e9) s<<p.gap5;
                s<<','<<h.feature()<<','<<h.side()<<','<<h.inset()<<','<<h.cube.x<<','<<h.cube.y<<','<<h.cube.z
                 <<','<<p.surface()<<','<<p.eligible(1.15)<<','<<p.eligible(1.8)<<','<<p.bone<<','<<p.mask
                 <<','<<h.skin.x<<','<<h.skin.y<<','<<h.skin.z<<'\n';
            };
            for(auto &p:results[i].pads){
                if(!p.mask) throw std::runtime_error("Missing distal mask");
                row(out,p);
            }
            for(auto &p:results[i].nearSkin) row(nearOut,p);
        }
        if(!out || !nearOut) throw std::runtime_error("Pad report write failure");
    }
    std::ofstream csv(argv[3]);
    csv<<"frame,skin_mm,kimono_mm,hakama_mm,step_mm,second_mm,stretch,thumbStretch,thumbFace,minArea,thumbMinArea,area50,thumb50";
    for(auto name:{"selfL","digitL","hand02","hand03","p02","p03","p23"})
        csv<<','<<name<<','<<name<<"Off,"<<name<<"New";
    csv<<",support,release_support,nearestFace,nearestBone,nearestSide,nearestFeature,areaFace,scope\n"<<std::fixed<<std::setprecision(6);
    size_t i=0;
    for(auto &m:results){
        csv<<i<<',';
        bool active=frames[i++].hasCube();
        if(active){
            csv<<m.nearest.gap<<',';
            if(onlySkin) csv<<',';
            else csv<<m.kimonoGap<<','<<m.skirtGap;
        }
        else csv<<",,";
        csv<<','<<m.step<<','<<m.step2<<','<<m.stretch
           <<','<<m.thumbStretch<<','<<m.worstThumb<<','<<m.minArea<<','<<m.thumbArea<<','<<m.area50<<','<<m.thumb50;
        for(auto p:{&Contacts::selfL,&Contacts::digitL,&Contacts::hand02,&Contacts::hand03,&Contacts::p02,&Contacts::p03,&Contacts::p23}){
            if(onlySkin){csv<<",,,";continue;}
            auto &on=m.active.*p,&off=m.control.*p;
            std::sort(off.begin(),off.end());
            auto added=std::count_if(on.begin(),on.end(),[&](auto pair){return !std::binary_search(off.begin(),off.end(),pair);});
            csv<<','<<on.size()<<','<<off.size()<<','<<added;
        }
        if(active){
            csv<<','<<m.support(1.15)<<','<<m.support(1.8)<<','<<m.nearestFace<<','<<m.nearestBone
               <<','<<m.nearest.side()<<','<<m.nearest.feature();
        } else csv<<",,,,,,";
        csv<<','<<m.areaFace<<','<<(onlySkin?"skin":"all")<<'\n';
    }
    if(!csv) throw std::runtime_error("CSV write failure");
    std::cout<<i<<" FBX samples, "<<(onlySkin?"skin only":"skin, Off, kimono, hakama")<<'\n';
    return 0;
} catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
