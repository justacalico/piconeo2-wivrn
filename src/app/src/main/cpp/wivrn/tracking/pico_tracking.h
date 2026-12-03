#pragma once

#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>
#include <thread>
#include <time.h>

#include <openxr/openxr.h>

#include "wivrn_packets.h"

struct wivrn_session_pico;

namespace neo2
{
struct quat
{
	float x, y, z, w;
};

inline quat normalize_quat(const quat & q)
{
	float n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
	if (n < 1e-9f)
		return {0, 0, 0, 1};
	return {q.x / n, q.y / n, q.z / n, q.w / n};
}

inline quat conjugate_quat(const quat & q)
{
	return {-q.x, -q.y, -q.z, q.w};
}

inline quat multiply_quat(const quat & a, const quat & b)
{
	return {
		a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
		a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

inline void rotate_vector(const quat & q, const float v[3], float out[3])
{
	float tx = 2.0f * (q.y * v[2] - q.z * v[1]);
	float ty = 2.0f * (q.z * v[0] - q.x * v[2]);
	float tz = 2.0f * (q.x * v[1] - q.y * v[0]);
	out[0] = v[0] + q.w * tx + (q.y * tz - q.z * ty);
	out[1] = v[1] + q.w * ty + (q.z * tx - q.x * tz);
	out[2] = v[2] + q.w * tz + (q.x * ty - q.y * tx);
}

inline XrQuaternionf to_xr_quat(const quat & q)
{
	return {q.x, q.y, q.z, q.w};
}

inline quat slerp_quat(const quat & a, const quat & b, float t)
{
	float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
	quat b2 = b;
	if (dot < 0) { b2.x = -b2.x; b2.y = -b2.y; b2.z = -b2.z; b2.w = -b2.w; dot = -dot; }
	if (dot > 0.9995f)
	{
		return normalize_quat({
			a.x + t * (b2.x - a.x),
			a.y + t * (b2.y - a.y),
			a.z + t * (b2.z - a.z),
			a.w + t * (b2.w - a.w)});
	}
	float theta = std::acos(dot);
	float sin_theta = std::sin(theta);
	float s0 = std::sin((1 - t) * theta) / sin_theta;
	float s1 = std::sin(t * theta) / sin_theta;
	return {
		s0 * a.x + s1 * b2.x,
		s0 * a.y + s1 * b2.y,
		s0 * a.z + s1 * b2.z,
		s0 * a.w + s1 * b2.w};
}
} // namespace neo2

// One-Euro filter: adaptive low-pass that smooths aggressively when the
// signal is slow (kills jitter at rest) and lightly when it's fast (preserves
// responsiveness during motion). This is the standard de-jitter filter used
// in VR/AR tracking. A fixed-tau EMA can't do both at once; One-Euro does by
// scaling its cutoff frequency with the speed of the signal.
struct one_euro_filter
{
	float min_cutoff; // Hz, cutoff at zero speed (lower = smoother at rest)
	float beta;       // speed coefficient (higher = less lag at speed)
	float dcutoff;    // Hz, cutoff for the speed estimate itself

	one_euro_filter(float min_cutoff = 1.5f, float beta = 0.08f, float dcutoff = 1.0f)
		: min_cutoff(min_cutoff), beta(beta), dcutoff(dcutoff) {}

	void reset()
	{
		prev_initialized = false;
		prev_value = 0.0f;
		prev_derivative = 0.0f;
	}

	float filter(float x, float dt)
	{
		if (dt <= 0.0f || dt > 0.1f)
			return x;
		if (!prev_initialized)
		{
			prev_value = x;
			prev_derivative = 0.0f;
			prev_initialized = true;
			return x;
		}

		float dx = (x - prev_value) / dt;
		float d_alpha = alpha(dcutoff, dt);
		prev_derivative = prev_derivative + d_alpha * (dx - prev_derivative);

		float cutoff = min_cutoff + beta * std::abs(prev_derivative);
		float a = alpha(cutoff, dt);
		prev_value = prev_value + a * (x - prev_value);

		return prev_value;
	}

private:
	static float alpha(float cutoff, float dt)
	{
		float tau = 1.0f / (2.0f * 3.14159265f * cutoff);
		return 1.0f / (1.0f + tau / dt);
	}

	bool prev_initialized = false;
	float prev_value = 0.0f;
	float prev_derivative = 0.0f;
};

struct controller_sample
{
	float orientation[4]{};
	float position[3]{};
	float angular_velocity[3]{};
	int trigger = 0;
	int touch[2]{};
	int battery = 0;
	bool connected = false;
	bool has_angular_velocity = false;
	bool button_a = false;
	bool button_b = false;
	bool grip = false;
	bool thumbstick_click = false;
	bool menu = false;
	bool home = false;
};

class pico_native_tracker
{
public:
	wivrn_session_pico * session = nullptr;
	std::atomic<int64_t> time_offset_ns{0};

	void start();
	void stop();

	void set_head_pose(const float orient[4], const float pos[3],
	                   const float * lin_vel = nullptr, const float * ang_vel = nullptr);
	void get_head_pose(float out_orient[4], float out_pos[3]);
	void recenter_height();
	void get_controllers(controller_sample out[2]);
	void set_prediction_ns(int64_t ns);
	void set_latency_correction_ns(int64_t ns);
	std::atomic<bool> floor_relative{false};
	std::atomic<float> height_offset{1.5f};
	std::atomic<float> soft_ipd{0.064f};
	std::atomic<bool> pvr_sensor_mode{false};
	void update_controller(int hand, const float orient[4], const float pos[3],
	                       int trigger, const int touch[2], int battery,
	                       bool a, bool b, bool grip, bool click, bool menu,
	                       const float * ang_vel = nullptr);
	void update_controller_from_jni(int hand, int conn, const float * sensor,
	                                const float * ang_vel, const int * keys);
	void clear_controller(int hand);

private:
	std::thread thread;
	std::atomic<bool> running{false};

	std::mutex state_mutex;

	float head_orient[4]{0, 0, 0, 1};
	float head_pos[3]{0, 0, 0};
	bool head_valid = false;
	uint32_t head_pose_seq = 0;

	controller_sample controllers[2];

	// Velocity filter state (updated in set_head_pose on new data)
	float head_lin_vel[3]{0, 0, 0};
	float head_ang_vel[3]{0, 0, 0};
	float head_prev_pos[3]{0, 0, 0};
	neo2::quat head_prev_orient{0, 0, 0, 1};
	uint64_t head_prev_ts = 0;
	bool head_filter_init = false;
	bool height_calibrated = false;
	bool hw_velocity_valid = false;

	// HMD position is sent raw. Any position filter (fixed EMA or One-Euro)
	// either lags behind orientation during turns (eye swim) or keeps drifting
	// after the head stops (the filter catching up to where the head actually
	// is). Jitter is handled upstream by the velocity One-Euro + deadband and
	// the server's polynomial extrapolator, so no position filter is needed.

	// One-Euro filters for head velocity components. min_cutoff=1.2 Hz gives
	// strong smoothing at rest (kills the "still but shaking" jitter), beta=0.05
	// keeps it responsive enough during head turns without overshoot.
	one_euro_filter head_lin_filter[3]{{1.2f, 0.05f}, {1.2f, 0.05f}, {1.2f, 0.05f}};
	one_euro_filter head_ang_filter[3]{{1.2f, 0.05f}, {1.2f, 0.05f}, {1.2f, 0.05f}};

	// Prediction offset from server's tracking_control
	std::atomic<int64_t> prediction_ns{0};
	std::atomic<int64_t> base_prediction_ns{0};
	std::atomic<int64_t> latency_correction_ns{0};

public:
	// Exposed so streaming_client can add a latency correction from measured data.
	int64_t get_base_prediction_ns() const { return base_prediction_ns.load(); }
	std::atomic<bool> recenter_requested{false};
	std::atomic<bool> lobby_recenter_requested{false};

	float ctrl_lin_vel[2][3]{{0, 0, 0}, {0, 0, 0}};
	float ctrl_ang_vel[2][3]{{0, 0, 0}, {0, 0, 0}};
	float ctrl_prev_pos[2][3]{{0, 0, 0}, {0, 0, 0}};
	float ctrl_raw_pos[2][3]{{0, 0, 0}, {0, 0, 0}};
	neo2::quat ctrl_prev_orient[2]{{0, 0, 0, 1}, {0, 0, 0, 1}};
	uint64_t ctrl_prev_ts[2]{0, 0};
	bool ctrl_filter_init[2]{false, false};

	float ctrl_smooth_pos[2][3]{{0, 0, 0}, {0, 0, 0}};
	neo2::quat ctrl_smooth_orient[2]{{0, 0, 0, 1}, {0, 0, 0, 1}};
	bool ctrl_smooth_init[2]{false, false};

	// One-Euro filters for controller velocity. Controllers have more sensor
	// noise than the HMD (6DOF from optical tracking vs IMU-fused SLAM), so
	// min_cutoff is lower (1.0 Hz) for stronger rest smoothing. beta=0.04
	// keeps swing responsive enough for aiming.
	one_euro_filter ctrl_lin_filter[2][3]{{{1.0f, 0.04f}, {1.0f, 0.04f}, {1.0f, 0.04f}},
	                                      {{1.0f, 0.04f}, {1.0f, 0.04f}, {1.0f, 0.04f}}};
	one_euro_filter ctrl_ang_filter[2][3]{{{1.0f, 0.04f}, {1.0f, 0.04f}, {1.0f, 0.04f}},
	                                      {{1.0f, 0.04f}, {1.0f, 0.04f}, {1.0f, 0.04f}}};

	// One-Euro filters on controller position itself. The old fixed EMA
	// (tau=0.015s) was too light to kill rest jitter. One-Euro with a low
	// min_cutoff smooths aggressively at rest and opens up when moving.
	one_euro_filter ctrl_pos_filter[2][3]{{{2.0f, 0.01f}, {2.0f, 0.01f}, {2.0f, 0.01f}},
	                                      {{2.0f, 0.01f}, {2.0f, 0.01f}, {2.0f, 0.01f}}};

	struct input_state
	{
		float value = 0;
		XrTime last_change_time = 0;
	};
	input_state prev_inputs[2][10];

	void step_head_filter(const float pos[3], const neo2::quat & orient, uint64_t ts);
	void step_ctrl_filter(int hand, const float pos_m[3], const neo2::quat & orient, uint64_t ts, const float * hw_ang_vel = nullptr);

	void run();
	void transmit_tracking(int64_t headset_ns);
	void transmit_inputs(int64_t headset_ns);

	static int64_t now_ns()
	{
		struct timespec ts;
		clock_gettime(CLOCK_MONOTONIC, &ts);
		return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
	}

	int64_t to_xr_time(int64_t ns)
	{
		return ns + time_offset_ns.load();
	}
};
