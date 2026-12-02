#pragma once
#include "bpla/IRouteAlgorithm.hpp"
namespace bpla {
class DirectedTwoOpt final:public IRouteAlgorithm {
public:
 explicit DirectedTwoOpt(unsigned maxPasses=100);
 std::string name() const override;
 AlgorithmResult solve(const CostMatrix&,int) const override;
private: unsigned maxPasses_;
};
}
