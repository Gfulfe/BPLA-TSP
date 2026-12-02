#pragma once
#include "bpla/IRouteAlgorithm.hpp"
namespace bpla {
class NearestNeighbor final:public IRouteAlgorithm {
public: std::string name() const override;
 AlgorithmResult solve(const CostMatrix& costs,int start) const override;
};
}
