#include "core/vehicle.hpp"

// TODO(lab 2.3): implement the kinematic bicycle model (see
// docs/labs/w2-3-bicycle-model.md). Until then the car stands still and
// most checks in sim/tests/vehicle_test.cpp fail.
VehicleState stepVehicle(const VehicleState& state, const VehicleCommand& /*command*/,
                         const VehicleParams& /*params*/, double /*dt*/)
{
    return state;
}
