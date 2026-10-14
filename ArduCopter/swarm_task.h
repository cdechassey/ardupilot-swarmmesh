#pragma once

#include <AP_Math/AP_Math.h>

// NED vector to the target this vehicle elected (ground winner, else closest air).
// Also publishes the claim on SwarmMesh. False when there is nothing to pursue.
bool swarm_task_pursuit_ned(Vector3f &dist_ned, Vector3f &vel_ned);

// Disarmed or leaving FOLLOW: drop the ground claim so the next closest node takes it.
void swarm_task_set_inactive();
