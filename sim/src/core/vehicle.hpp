#pragma once

// Vehicle data types shared by the simulation, the renderer and (later) the
// CAN interface, plus the kinematic bicycle model that advances VehicleState.
//
// Conventions (ISO 8855): x forward, y left, z up; angles in radians,
// counter-clockwise positive; SI units everywhere. Unit conversions for
// display (km/h, degrees) happen only in the HUD.
//
// Part of sim_core: no SDL or OpenGL includes here (the build enforces it).

// Fixed properties of the car. Defaults describe a small passenger car.
struct VehicleParams {
    double wheelbase     = 2.6;    // [m] rear axle to front axle
    double length        = 4.2;    // [m] body, for drawing
    double width         = 1.8;    // [m] body, for drawing
    double maxAccel      = 3.5;    // [m/s^2] at full throttle
    double maxBrakeDecel = 8.0;    // [m/s^2] at full brake
    double rollingDecel  = 0.15;   // [m/s^2] constant rolling resistance
    double dragCoeff     = 0.0014; // [1/m] decel = dragCoeff * v^2 (top speed ~50 m/s)
    double maxSteerAngle = 0.55;   // [rad] front-wheel angle at full lock
    double maxSteerRate  = 1.2;    // [rad/s] how fast the steering actuator turns
};

// Everything that changes from one time step to the next.
// The reference point (x, y) is the centre of the rear axle.
struct VehicleState {
    double x          = 0.0; // [m]
    double y          = 0.0; // [m]
    double heading    = 0.0; // [rad] from +x; not wrapped, so interpolation is a plain lerp
    double speed      = 0.0; // [m/s] along the heading, >= 0 (no reverse yet)
    double steerAngle = 0.0; // [rad] actual front-wheel angle, +left
};

// What the driver, and later an ECU over CAN, asks for. Held until replaced.
struct VehicleCommand {
    double throttle   = 0.0; // [0..1]
    double brake      = 0.0; // [0..1]
    double steerAngle = 0.0; // [rad] requested front-wheel angle, +left
};

// Kinematic bicycle model: the state `dt` seconds later, with `command`
// applied for the whole step. A pure function (no hidden state, no clock),
// so the same inputs always give the same result.
//
//   x' = v cos(heading)    y' = v sin(heading)    heading' = v tan(steer) / wheelbase
//
// The steering moves toward the request at most maxSteerRate and stays within
// +-maxSteerAngle; speed changes by throttle, brake, rolling resistance and
// drag, and never goes below 0. Heading is not wrapped.
VehicleState stepVehicle(const VehicleState& state, const VehicleCommand& command,
                         const VehicleParams& params, double dt);
