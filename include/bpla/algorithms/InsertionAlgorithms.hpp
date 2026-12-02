#pragma once
#include "bpla/IRouteAlgorithm.hpp"
namespace bpla {
class NearestInsertion final:public IRouteAlgorithm {
public: std::string name() const override;
 AlgorithmResult solve(const CostMatrix&,int) const override;
};
class FarthestInsertion final:public IRouteAlgorithm {
public: std::string name() const override;
 AlgorithmResult solve(const CostMatrix&,int) const override;
};
class CheapestInsertion final:public IRouteAlgorithm {
public: std::string name() const override;
 AlgorithmResult solve(const CostMatrix&,int) const override;
};
class Regret2Insertion final:public IRouteAlgorithm {
public: std::string name() const override;
 AlgorithmResult solve(const CostMatrix&,int) const override;
};
}
