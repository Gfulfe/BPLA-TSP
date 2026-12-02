#pragma once
#include "bpla/Types.hpp"
#include <cstddef>
namespace bpla {
double routeCost(const Route& route,const CostMatrix& costs);
bool isHamiltonianCycle(const Route& route,std::size_t vertexCount,int start);
}
