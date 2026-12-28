/** @file client.h
 * @brief Robot client SDK: both clients and the types they share.
 * @details InferenceClient sends observations and returns answers; PlaybackClient
 * also owns playback. Include this header for either.
 */

#pragma once

#include "gatekeeper/robot_client/answers.h"
#include "gatekeeper/robot_client/connection.h"
#include "gatekeeper/robot_client/inference_client.h"
#include "gatekeeper/robot_client/playback.h"
#include "gatekeeper/robot_client/playback_client.h"
#include "gatekeeper/robot_client/prepared_observation.h"
