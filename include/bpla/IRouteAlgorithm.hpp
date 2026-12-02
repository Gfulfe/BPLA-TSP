#pragma once
#include "bpla/Types.hpp"
#include <string>
namespace bpla {
class IRouteAlgorithm {
public:
 virtual ~IRouteAlgorithm()=default;
 virtual std::string name() const=0;
 virtual AlgorithmResult solve(const CostMatrix& costs,int start) const=0;
};
}
