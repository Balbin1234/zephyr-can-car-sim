#include "core/vehicle.hpp"

// TODO: implement the kinematic bicycle model. Until then the car stands
// still and most checks in sim/tests/vehicle_test.cpp fail.
VehicleState stepVehicle(const VehicleState& state, const VehicleCommand& /*command*/,
                         const VehicleParams& /*params*/, double /*dt*/)
{
    return state;
}
