#pragma once

#include "can/car_node.hpp"

#include <optional>

// car_sim --headless: the car without a window. Only the CAN node runs (the
// physics on the bus's 10 ms tick), always in CAN mode, and without our own
// HMI: CRUISE_SET has to come from another node, e.g. scripts/lap-check.sh.
//
// For automated runs and CI (M6), where there is no display. Prints a status
// line every second and a line per completed lap; SIGINT (Ctrl+C) or SIGTERM
// stops it cleanly. Returns the process exit code. laneFault: see
// CarNode::LaneFault.
int runHeadless(const std::optional<CarNode::LaneFault>& laneFault);
