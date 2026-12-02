#include "bpla/FlightModel.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace bpla { namespace { double rad(double d){return d*kPi/180.0;} }
FlightModel::FlightModel(FlightParameters p):parameters_(p) {
 if(!std::isfinite(p.airspeedKmh)||p.airspeedKmh<=0) throw std::invalid_argument("Airspeed must be positive");
 if(!std::isfinite(p.wind.speedKmh)||p.wind.speedKmh<0) throw std::invalid_argument("Wind speed cannot be negative");
 if(!std::isfinite(p.wind.directionFromDegrees)) throw std::invalid_argument("Wind direction must be finite");
}
double FlightModel::distanceKm(const Coordinate& a,const Coordinate& b) const {
 double lat1=rad(a.latitude),lat2=rad(b.latitude),dlat=lat2-lat1,dlon=rad(b.longitude-a.longitude);
 double h=std::pow(std::sin(dlat/2),2)+std::cos(lat1)*std::cos(lat2)*std::pow(std::sin(dlon/2),2);
 h=std::clamp(h,0.0,1.0);
 double surface=2*kEarthRadiusKm*std::atan2(std::sqrt(h),std::sqrt(1-h));
 double dh=(b.heightMeters-a.heightMeters)/1000.0;
 return std::hypot(surface,dh);
}
double FlightModel::azimuthDegrees(const Coordinate& a,const Coordinate& b) const {
 double l1=rad(a.latitude),l2=rad(b.latitude),dl=rad(b.longitude-a.longitude);
 double y=std::sin(dl)*std::cos(l2);
 double x=std::cos(l1)*std::sin(l2)-std::sin(l1)*std::cos(l2)*std::cos(dl);
 return std::fmod(std::atan2(y,x)*180.0/kPi+360.0,360.0);
}
double FlightModel::flightTimeMinutes(const Coordinate& a,const Coordinate& b) const {
 double d=distanceKm(a,b); if(d<=1e-12) return 0;
 double dh=(b.heightMeters-a.heightMeters)/1000.0;
 double horizontal=std::sqrt(std::max(0.0,d*d-dh*dh));
 double incline=1.0+std::sin(std::atan2(dh,horizontal));
 double windTo=std::fmod(parameters_.wind.directionFromDegrees+540.0,360.0);
 double relative=rad(windTo-azimuthDegrees(a,b));
 double ground=parameters_.airspeedKmh+parameters_.wind.speedKmh*std::cos(relative);
 if(ground<=1e-9) return kInfinity;
 return d/ground*60.0*incline;
}
}
