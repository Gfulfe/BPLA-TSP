#pragma once
#include "bpla/IRouteAlgorithm.hpp"
namespace bpla {
class HeldKarp final:public IRouteAlgorithm {
public:
 static constexpr int kMaxVertices=18;
 std::string name() const override;
 AlgorithmResult solve(const CostMatrix&,int) const override;
};
}
