#pragma once
#include "bpla/Types.hpp"
namespace bpla {
class FlightModel {
public:
 explicit FlightModel(FlightParameters parameters);
 double distanceKm(const Coordinate& from,const Coordinate& to) const;
 double azimuthDegrees(const Coordinate& from,const Coordinate& to) const;
 FlightLeg calculateLeg(const Coordinate& from,const Coordinate& to,
                        const EnergyParameters& energy) const;
 double flightTimeMinutes(const Coordinate& from,const Coordinate& to) const;
private:
 FlightParameters parameters_;
};
}
