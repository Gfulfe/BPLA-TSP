#include "bpla/algorithms/NearestInsertion.hpp"
#include "InsertionSupport.hpp"
namespace bpla {
std::string NearestInsertion::name()const{return "Nearest Insertion";}
AlgorithmResult NearestInsertion::solve(const CostMatrix& c,int s)const{return detail::runInsertion(c,s,detail::InsertionMode::Nearest);}
}
