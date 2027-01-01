#pragma once
#include "julia/embodiment/BodyCollision.hpp"
#include <stdexcept>

namespace julia::embodiment
{
    inline std::array<JointId,3> armJoints(std::size_t side)
    {
        return side==0 ? std::array{JointId::LeftShoulder,JointId::LeftElbow,JointId::LeftWrist} :
                         std::array{JointId::RightShoulder,JointId::RightElbow,JointId::RightWrist};
    }

    // The path layout is shared by IK, motion, and collision FK. Storage order
    // need not be anatomical: elbow[1] follows elbow[0] in the local product.
    struct ArmLayout
    {
        static constexpr ArmValues<std::size_t> joint{0,0,0,1,2,2,1}, axis{0,1,2,0,0,1,1};
        std::array<const JointDefinition*,3> definitions;
        std::size_t count;

        ArmLayout(const BodyRigBinding& binding, std::size_t side)
        {
            const auto ids=armJoints(side);
            for (std::size_t j=0;j<ids.size();++j)
                definitions[j]=&binding.profile().joints[binding.jointIndex(ids[j])];
            const auto& elbow=definitions[1]->coordinates;
            if (definitions[0]->coordinates.size()!=3 || definitions[2]->coordinates.size()!=2 ||
                !(elbow.size()==1 || (elbow.size()==2 && elbow[1].name=="forearm_roll")))
                throw std::invalid_argument("Unsupported Reach joint layout");
            count=ForearmRollSlot+elbow.size()-1;
        }
        JointId id(std::size_t k) const { return definitions[joint[k]]->id; }
        const JointCoordinate& limit(std::size_t k) const { return definitions[joint[k]]->coordinates[axis[k]]; }

        template<class T> ArmValues<T> read(const DirectBodyControl& control) const
        {
            ArmValues<T> q{};
            for (std::size_t k=0;k<count;++k) q[k]=control.coordinate(id(k),axis[k]);
            return q;
        }
        void apply(DirectBodyControl& control, const ArmCoordinates& q) const
        {
            if (count==ForearmRollSlot && q[ForearmRollSlot]!=0)
                throw std::invalid_argument("Forearm roll unavailable on this arm");
            for (std::size_t k=0;k<count;++k)
                if (control.setCoordinate(id(k),axis[k],q[k]).status!=CommandStatus::Applied)
                    throw std::invalid_argument("Arm path coordinates outside profile limits");
        }
    };
}
