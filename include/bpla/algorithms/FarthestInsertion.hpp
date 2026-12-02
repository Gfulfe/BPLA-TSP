#pragma once
#include "bpla/IRouteAlgorithm.hpp"
namespace bpla {
class FarthestInsertion final:public IRouteAlgorithm {
public: std::string name()const override;
 AlgorithmResult solve(const CostMatrix&,int)const override;
};
}
