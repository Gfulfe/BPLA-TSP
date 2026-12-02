#pragma once
#include "bpla/Types.hpp"
#include <string>
#include <vector>
namespace bpla {
class CsvReader { public: static std::vector<Coordinate> readCoordinates(const std::string& path); };
}
