#pragma once
#include "bpla/IRouteAlgorithm.hpp"
namespace bpla {
class CheapestInsertion final:public IRouteAlgorithm {
public: std::string name()const override;
 AlgorithmResult solve(const CostMatrix&,int)const override;
};
}
