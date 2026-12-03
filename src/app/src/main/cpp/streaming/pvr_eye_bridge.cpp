#include "eye_tracking.h"
#include "pico_sdk.h"
#include "math3d.h"
#include "app_state.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>

// Bridge the pico_oxr eye-tracking interface expected by pico_native's tracker
// and streaming_client onto wivrn-pvr's existing Pvr_UnitySDK eye state.

std::atomic<float> gGazeQuat[4] = {{0.0f}, {0.0f}, {0.0f}, {1.0f}};
std::atomic<float> gEyeOpenness[2] = {{1.0f}, {1.0f}};
std::atomic<bool>  gEyeOpennessValid{false};
std::atomic<float> gGazePitch{0.0f};
std::atomic<float> gGazeYaw{0.0f};

// Recentering: Pvr_ResetSensor and Pvr_ResetSensorAll are exported by
// libPvr_UnitySDK.so (confirmed via nm -D). The previous stub here shadowed
// the real SDK function with a no-op that only reset the tracking origin.
// We now call the real SDK functions directly via the header declarations.

// Poll the existing wivrn-pvr eye state and mirror it into the pico_oxr
// globals so the WiVRn tracker can forward gaze/openness when supported.
void pollEyeGaze()
{
	if (!gEyeOnline.load())
	{
		gGazeValid.store(false);
		gEyeOpennessValid.store(false);
		return;
	}

	float gx = gGazeLocal[0].load();
	float gy = gGazeLocal[1].load();
	float gz = gGazeLocal[2].load();

	float pitch = std::asin(gy);
	float yaw = std::atan2(-gx, -gz);
	gGazePitch.store(pitch);
	gGazeYaw.store(yaw);

	// Gaze direction -> quaternion q = Rx(pitch) * Ry(yaw) (looking down -Z, head-local).
	float sinp = std::sin(pitch * 0.5f);
	float cosp = std::cos(pitch * 0.5f);
	float siny = std::sin(yaw * 0.5f);
	float cosy = std::cos(yaw * 0.5f);
	gGazeQuat[0].store(sinp * cosy);
	gGazeQuat[1].store(cosp * siny);
	gGazeQuat[2].store(sinp * siny);
	gGazeQuat[3].store(cosp * cosy);
	gGazeValid.store(true);

	if (gEyeHaveOpen)
	{
		gEyeOpenness[0].store(gEyeOpen[0]);
		gEyeOpenness[1].store(gEyeOpen[1]);
		gEyeOpennessValid.store(true);
	}
}

std::array<XrVector2f, 2> computeFoveationAngles()
{
	constexpr float kDistance = 1.0f;
	constexpr float kFixedPitch = -10.0f * 3.14159265358979f / 180.0f;

	float yaw = 0.0f;
	float pitch = kFixedPitch;

	if (gEyeSupported.load() && gWivrnEyeFoveation.load() && gGazeValid.load())
	{
		const float qx = gGazeQuat[0].load();
		const float qy = gGazeQuat[1].load();
		const float qz = gGazeQuat[2].load();
		const float qw = gGazeQuat[3].load();

		const float sine_theta = std::clamp(-2.0f * (qy * qz - qw * qx), -1.0f, 1.0f);
		pitch = std::asin(sine_theta);

		float gaze_yaw;
		if (std::abs(sine_theta) > 0.99999f)
		{
			const float scale = std::copysign(2.0f, sine_theta);
			gaze_yaw = scale * std::atan2(-qz, qw);
		}
		else
		{
			gaze_yaw = std::atan2(2.0f * (qx * qz + qw * qy),
			                      qw * qw - qx * qx - qy * qy + qz * qz);
		}
		yaw = -gaze_yaw;
	}

	const float ipd = softIpdM();
	std::array<XrVector2f, 2> angles{};
	for (int i = 0; i < 2; i++)
	{
		const float eye_x = (i == 0 ? -ipd * 0.5f : ipd * 0.5f);
		const float target_x = kDistance * std::sin(yaw);
		const float target_z = kDistance * std::cos(yaw);
		angles[i].x = std::atan2(target_x - eye_x, target_z);
		angles[i].y = pitch;
	}
	return angles;
}
