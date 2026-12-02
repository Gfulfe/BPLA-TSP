#include "bpla/FlightModel.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace bpla {
namespace { double rad(double d){return d*kPi/180.0;} double norm360(double d){double value=std::fmod(d,360.0);return value<0.0?value+360.0:value;} }
FlightModel::FlightModel(FlightParameters p):parameters_(p) {
 if(!std::isfinite(p.airspeedKmh)||p.airspeedKmh<=0) throw std::invalid_argument("Airspeed must be positive");
 if(!std::isfinite(p.wind.speedKmh)||p.wind.speedKmh<0) throw std::invalid_argument("Wind speed cannot be negative");
 if(!std::isfinite(p.wind.directionFromDegrees)) throw std::invalid_argument("Wind direction must be finite");
}
double FlightModel::distanceKm(const Coordinate& a,const Coordinate& b) const {
 const double lat1=rad(a.latitude),lat2=rad(b.latitude),dlat=lat2-lat1,dlon=rad(b.longitude-a.longitude);
 double h=std::pow(std::sin(dlat/2),2)+std::cos(lat1)*std::cos(lat2)*std::pow(std::sin(dlon/2),2);
 h=std::clamp(h,0.0,1.0);
 const double surface=2*kEarthRadiusKm*std::atan2(std::sqrt(h),std::sqrt(1-h));
 return std::hypot(surface,(b.heightMeters-a.heightMeters)/1000.0);
}
double FlightModel::azimuthDegrees(const Coordinate& a,const Coordinate& b) const {
 const double l1=rad(a.latitude),l2=rad(b.latitude),dl=rad(b.longitude-a.longitude);
 const double y=std::sin(dl)*std::cos(l2);
 const double x=std::cos(l1)*std::sin(l2)-std::sin(l1)*std::cos(l2)*std::cos(dl);
 return norm360(std::atan2(y,x)*180.0/kPi);
}
FlightLeg FlightModel::calculateLeg(const Coordinate& a,const Coordinate& b,const EnergyParameters& e) const {
 FlightLeg out;
 out.distanceKm=distanceKm(a,b);
 out.trackDegrees=azimuthDegrees(a,b);
 if(out.distanceKm<=1e-12){out.timeMinutes=0;out.energyWh=0;out.groundSpeedKmh=parameters_.airspeedKmh;out.airHeadingDegrees=out.trackDegrees;out.feasible=true;return out;}
 if(!std::isfinite(e.cruisePowerWatts)||e.cruisePowerWatts<=0) throw std::invalid_argument("Cruise power must be positive");
 // Meteorological direction is FROM; convert it to the direction the wind vector travels TO.
 const double windTo=norm360(parameters_.wind.directionFromDegrees+180.0);
 const double relative=rad(windTo-out.trackDegrees);
 out.headwindKmh=-parameters_.wind.speedKmh*std::cos(relative); // positive means opposing wind
 out.crosswindKmh=parameters_.wind.speedKmh*std::sin(relative); // positive is to the right of track
 // Wind triangle: crab into the crosswind so the ground track remains on the desired bearing.
 const double ratio=-out.crosswindKmh/parameters_.airspeedKmh;
 if(std::abs(ratio)>=1.0) return out; // no heading can cancel this crosswind
 const double crab=std::asin(ratio);
 out.airHeadingDegrees=norm360(out.trackDegrees+crab*180.0/kPi);
 const double alongWind=-out.headwindKmh;
 out.groundSpeedKmh=parameters_.airspeedKmh*std::cos(crab)+alongWind;
 if(out.groundSpeedKmh<=1e-9) return out;
 const double dh=(b.heightMeters-a.heightMeters)/1000.0;
 const double horizontal=std::sqrt(std::max(0.0,out.distanceKm*out.distanceKm-dh*dh));
 const double climbFactor=1.0+std::sin(std::atan2(dh,horizontal));
 out.timeMinutes=out.distanceKm/out.groundSpeedKmh*60.0*climbFactor;
 out.energyWh=e.cruisePowerWatts*out.timeMinutes/60.0;
 out.feasible=std::isfinite(out.timeMinutes)&&std::isfinite(out.energyWh);
 return out;
}
double FlightModel::flightTimeMinutes(const Coordinate& a,const Coordinate& b) const {
 EnergyParameters defaults;
 const auto leg=calculateLeg(a,b,defaults);
 return leg.feasible?leg.timeMinutes:kInfinity;
}
}
