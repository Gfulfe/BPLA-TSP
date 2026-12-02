#include "bpla/CsvReader.hpp"
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
namespace bpla { namespace {
std::string trim(const std::string& s) {
 auto a=s.find_first_not_of(" \t\r\n");
 if(a==std::string::npos) return {};
 return s.substr(a,s.find_last_not_of(" \t\r\n")-a+1);
}
double number(const std::string& s,const char* field) {
 auto t=trim(s); std::size_t used=0; double v=std::stod(t,&used);
 if(used!=t.size()||!std::isfinite(v)) throw std::invalid_argument(std::string("invalid ")+field);
 return v;
}
Coordinate parse(const std::string& line) {
 std::istringstream in(line); std::string a,b,c,extra;
 if(!std::getline(in,a,';')||!std::getline(in,b,';')||!std::getline(in,c)||std::getline(in,extra,';'))
  throw std::invalid_argument("expected latitude;longitude;height");
 Coordinate p{number(a,"latitude"),number(b,"longitude"),number(c,"height")};
 if(p.latitude < -90||p.latitude>90||p.longitude < -180||p.longitude>180)
  throw std::invalid_argument("coordinate outside valid range");
 return p;
}
}
std::vector<Coordinate> CsvReader::readCoordinates(const std::string& path) {
 std::ifstream f(path); if(!f) throw std::runtime_error("Cannot open input file: "+path);
 std::vector<Coordinate> points; std::string line; std::size_t lineNo=0; bool header=true;
 while(std::getline(f,line)) {
  ++lineNo; if(header){header=false;continue;} if(trim(line).empty()) continue;
  try { points.push_back(parse(line)); }
  catch(const std::exception& e){throw std::runtime_error("CSV line "+std::to_string(lineNo)+": "+e.what());}
 }
 if(points.size()<2) throw std::runtime_error("At least two valid coordinates are required");
 return points;
}
}
