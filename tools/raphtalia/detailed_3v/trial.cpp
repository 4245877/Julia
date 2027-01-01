// Standalone Release diagnostic. No changes to the shipping controller.
#define main detailed2a_main
#include "../detailed_2a/check.cpp"
#undef main
#include <map>

using Asset = std::shared_ptr<const model::ModelAsset>;
using Commands = std::vector<SetCoordinate>;

void bends(const Asset &asset, const BodyProfile &profile, const fs::path &dir)
{
    BodyInstance body{1, asset, &profile, false};
    body.enqueue(SetDirectMode{true});
    step(body);
    std::ofstream table(dir/"index.csv");
    table << std::setprecision(9) << "pose,side,hip0,hip1,hip2,knee,ankle\n";
    auto pose = [&](const std::string &name, unsigned side, float a, float b, float c, float f=1) {
        auto leg = legJoints(side ? LegSide::Right : LegSide::Left);
        Commands commands{{leg[0],0,a},{leg[0],1,b},{leg[0],2,c},{leg[1],0,55},{leg[2],0,14}};
        body.enqueue(ResetCoordinates{});
        for (auto &q : commands) {
            q.radians = glm::radians(q.radians*f);
            body.enqueue(q);
        }
        step(body);
        require(body.results().size()==commands.size()+1, "Lost command");
        for (const auto &j : profile.joints)
            for (size_t k=0;k<j.coordinates.size();++k) {
                float expected=0;
                for (auto q : commands) if (q.joint==j.id && q.coordinate==k) expected=q.radians;
                require(body.control()->coordinate(j.id,k)==expected,"Coordinate mismatch");
            }
        table << name << ',' << (side ? 'R':'L');
        for (auto q:commands) table << ',' << glm::degrees(body.control()->coordinate(q.joint,q.coordinate));
        table << '\n';
        capture(dir,name,body);
    };
    pose("L34",0,34,0,14);
    pose("L7",0,32,0,7);
    pose("R4",1,32,-4,-14);
    pose("legL",0,32,0,14);
    pose("legR",1,32,0,-14);
    for(int i : {-2,-1,1,2}) {
        std::string d=(i>0 ? "+" : "")+std::to_string(i);
        pose("L34"+d,0,34.f+i,0,14);
        pose("L7"+d,0,32,0,7.f+i);
        pose("R4"+d,1,32,-4.f-i,-14);
    }
    for(int pct : {99,97,95,90,75,50,0}) {
        auto d="back"+std::to_string(pct);
        pose("L34"+d,0,34,0,14,pct*.01f);
        pose("L7"+d,0,32,0,7,pct*.01f);
        pose("R4"+d,1,32,-4,-14,pct*.01f);
    }
    table.close();
    require(table.good(),"Probe table");
}

#ifdef CYCLES
#include "cycles.hpp"
#endif

int main(int argc, char **argv)
try {
    require(argc==4,"trial model.fbx new_directory bends|cycles|holdout");
    fs::path dir=argv[2];
    require(fs::create_directories(dir),"Need new directory");
    auto asset=model_import::ModelImporter::loadFromFile(fs::canonical(argv[1]),{});
    auto profile=profile2A();
    inspect(*asset,profile);
    if(std::string(argv[3])=="bends") bends(asset,profile,dir);
#ifdef CYCLES
    else cycles(asset,profile,dir,argv[3]);
#endif
    return 0;
} catch(const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
