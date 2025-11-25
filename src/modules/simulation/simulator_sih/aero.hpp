/****************************************************************************
 *
 *   Copyright (c) 2013-2025 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <matrix/matrix/math.hpp>
#include <conversion/rotation.h>
#include <math.h>
#include <string>

 // Auto-generated: APC D10P7B2TE (D=0.254 m)
 // T = rho D^4 (RPM/60)^2 CT(J)
 // Q = rho n^2 D^5 CQ(J)  where n=RPM/60
 // J = V / (n D)
 // CP = 2pi CQ, P = 2pi n Q

namespace apc_d10p7b2te {
    static const double J_BREAKS[] = {
	0.000000, 0.118704, 0.237408, 0.356111, 0.474815, 0.593519, 0.712223, 0.830926,
	0.949630, 1.068334, 1.187038, 1.305741, 1.424445, 1.543149, 1.661853, 1.780556,
	1.899260, 2.017964, 2.136668, 2.255371, 2.374075, 2.492779, 2.611483, 2.730186,
	2.848890, 2.967594, 3.086298, 3.205001, 3.323705, 3.442409, 3.561113, 3.679816,
	3.798520, 3.917224, 4.035928, 4.154631, 4.273335, 4.392039, 4.510743, 4.629446,
	4.748150, 4.866854, 4.985558, 5.104261, 5.222965, 5.341669, 5.460373, 5.579076,
	5.697780, 5.816484, 5.935188, 6.053892, 6.172595, 6.291299, 6.410003, 6.528707,
	6.647410, 6.766114, 6.884818, 7.003522, 7.122225, 7.240929, 7.359633, 7.478337,
	7.597040, 7.715744, 7.834448, 7.953152, 8.071855, 8.190559, 8.309263, 8.427967,
	8.546670, 8.665374, 8.784078, 8.902782, 9.021485, 9.140189, 9.258893, 9.377597,
	9.496300, 9.615004, 9.733708, 9.852412, 9.971115, 10.089819, 10.208523, 10.327227,
	10.445930, 10.564634, 10.683338, 10.802042, 10.920745, 11.039449, 11.158153, 11.276857,
	11.395560, 11.514264, 11.632968, 11.751672, 11.870375, 11.989079, 12.107783, 12.226487,
	12.345191, 12.463894, 12.582598, 12.701302, 12.820006, 12.938709, 13.057413, 13.176117,
	13.294821, 13.413524, 13.532228, 13.650932, 13.769636, 13.888339, 14.007043, 14.125747,
	14.244451, 14.363154, 14.481858, 14.600562, 14.719266, 14.837969, 14.956673, 15.075377,
	15.194081, 15.312784, 15.431488, 15.550192, 15.668896, 15.787599, 15.906303, 16.025007,
	16.143711, 16.262414, 16.381118, 16.499822, 16.618526, 16.737229, 16.855933, 16.974637,
	17.093341, 17.212044, 17.330748, 17.449452, 17.568156, 17.686859, 17.805563, 17.924267,
	18.042971, 18.161675, 18.280378, 18.399082, 18.517786, 18.636490, 18.755193, 18.873897,
	18.992601, 19.111305, 19.230008, 19.348712, 19.467416, 19.586120, 19.704823, 19.823527,
	19.942231, 20.060935, 20.179638, 20.298342, 20.417046, 20.535750, 20.654453, 20.773157,
	20.891861, 21.010565, 21.129268, 21.247972, 21.366676, 21.485380, 21.604083, 21.722787,
	21.841491, 21.960195, 22.078898, 22.197602, 22.316306, 22.435010, 22.553713, 22.672417,
	22.791121, 22.909825, 23.028528, 23.147232, 23.265936, 23.384640, 23.503343, 23.622047
    };
    static const size_t J_BREAKS_N = sizeof(J_BREAKS) / sizeof(J_BREAKS[0]);

    static const double CT_BREAKS[] = {
	0.123492, 0.119070, 0.111433, 0.104978, 0.087737, 0.072427, 0.039432, 0.019984,
	-0.000724, 0.000000, 0.000007, 0.000000, 0.000009, 0.000000, 0.000010, 0.000000,
	0.000010, 0.000000, 0.000013, 0.000000, 0.000014, 0.000050, 0.000017, 0.000191,
	0.001899, 0.000121, 0.000018, 0.000002, 0.000017, 0.000009, 0.000018, 0.000007,
	0.000017, 0.000000, 0.000000, 0.000006, 0.000027, 0.000004, 0.000000, 0.000001,
	0.000030, 0.000081, 0.000072, 0.000082, 0.000056, 0.000084, 0.000067, 0.000085,
	0.000052, 0.000087, 0.000116, 0.000100, 0.000100, 0.000100, 0.000140, 0.000100,
	0.000100, 0.000100, 0.000138, 0.000100, 0.000100, 0.000100, 0.000136, 0.000100,
	0.000100, 0.000100, 0.000100, 0.000134, 0.000166, 0.000135, 0.000165, 0.000136,
	0.000164, 0.000137, 0.000163, 0.000138, 0.000162, 0.000139, 0.000161, 0.000140,
	0.000160, 0.000141, 0.000159, 0.000142, 0.000158, 0.000143, 0.000157, 0.000144,
	0.000156, 0.000145, 0.000155, 0.000146, 0.000154, 0.000147, 0.000153, 0.000148,
	0.000152, 0.000149, 0.000151, 0.000150, 0.000225, 0.000275, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300,
	0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300, 0.000300
    };
    static const size_t CT_BREAKS_N = sizeof(CT_BREAKS) / sizeof(CT_BREAKS[0]);

    static const double CQ_BREAKS[] = {
	0.009878, 0.011592, 0.011631, 0.012307, 0.010503, 0.009607, 0.006315, 0.004303,
	0.001858, 0.001629, 0.001392, 0.001106, 0.001400, 0.001153, 0.001478, 0.001231,
	0.001522, 0.001341, 0.001607, 0.001455, 0.001689, 0.001501, 0.001749, 0.001746,
	0.002011, 0.001706, 0.001852, 0.001671, 0.001839, 0.002006, 0.001912, 0.001988,
	0.001904, 0.001885, 0.001910, 0.001983, 0.002049, 0.001952, 0.001910, 0.001922,
	0.002145, 0.002456, 0.002549, 0.002453, 0.002285, 0.002450, 0.002519, 0.002447,
	0.002273, 0.002444, 0.002697, 0.002533, 0.002419, 0.002518, 0.002831, 0.002503,
	0.002419, 0.002489, 0.002810, 0.002474, 0.002419, 0.002459, 0.002789, 0.002444,
	0.002419, 0.002429, 0.002419, 0.003097, 0.003274, 0.003103, 0.003268, 0.003108,
	0.003263, 0.003114, 0.003257, 0.003119, 0.003252, 0.003125, 0.003246, 0.003131,
	0.003241, 0.003136, 0.003235, 0.003142, 0.003230, 0.003147, 0.003224, 0.003153,
	0.003219, 0.003158, 0.003213, 0.003164, 0.003208, 0.003169, 0.003202, 0.003175,
	0.003197, 0.003180, 0.003191, 0.003186, 0.003600, 0.003876, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011,
	0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011, 0.004011
    };
    static const size_t CQ_BREAKS_N = sizeof(CQ_BREAKS) / sizeof(CQ_BREAKS[0]);


    inline double CT_of_J(double J) {
	if (J <= J_BREAKS[0]) return CT_BREAKS[0];
	if (J >= J_BREAKS[J_BREAKS_N - 1]) return CT_BREAKS[CT_BREAKS_N - 1];
	size_t lo = 0, hi = J_BREAKS_N - 1;
	while (hi - lo > 1) {
	    size_t mid = (lo + hi) >> 1;
	    if (J_BREAKS[mid] <= J) lo = mid; else hi = mid;
	}
	const double x0 = J_BREAKS[lo], x1 = J_BREAKS[lo + 1];
	const double y0 = CT_BREAKS[lo], y1 = CT_BREAKS[lo + 1];
	const double t = (J - x0) / (x1 - x0);
	return y0 + t * (y1 - y0);
    }

    inline double CQ_of_J(double J) {
	if (J <= J_BREAKS[0]) return CQ_BREAKS[0];
	if (J >= J_BREAKS[J_BREAKS_N - 1]) return CQ_BREAKS[CQ_BREAKS_N - 1];
	size_t lo = 0, hi = J_BREAKS_N - 1;
	while (hi - lo > 1) {
	    size_t mid = (lo + hi) >> 1;
	    if (J_BREAKS[mid] <= J) lo = mid; else hi = mid;
	}
	const double x0 = J_BREAKS[lo], x1 = J_BREAKS[lo + 1];
	const double y0 = CQ_BREAKS[lo], y1 = CQ_BREAKS[lo + 1];
	const double t = (J - x0) / (x1 - x0);
	return y0 + t * (y1 - y0);
    }

    inline double thrust_from_rpm_velocity(double rpm, double V_mps, double rho = 1.225, double D = 0.254) {
	const double n = rpm / 60.0;
	if (n <= 0.0) return 0.0;
	const double J = V_mps / (n * D);
	const double CT = CT_of_J(J);
	return CT * rho * n * n * std::pow(D, 4);
    }

    inline double torque_from_rpm_velocity(double rpm, double V_mps, double rho = 1.225, double D = 0.254) {
	const double n = rpm / 60.0;
	if (n <= 0.0) return 0.0;
	const double J = V_mps / (n * D);
	const double CQ = CQ_of_J(J);
	return CQ * rho * n * n * std::pow(D, 5);
    }

    inline double power_from_rpm_velocity(double rpm, double V_mps, double rho = 1.225, double D = 0.254) {
	const double n = rpm / 60.0;
	if (n <= 0.0) return 0.0;
	const double Q = torque_from_rpm_velocity(rpm, V_mps, rho, D);
	return 2.0 * M_PI * n * Q; // P = 2pi n Q
    }

} // namespace apc_d10p7b2te


class MantaWorld {
private:
    float _rho;

public:
    // Constructor
    MantaWorld() {
	_rho = 1.225f; // Default for sea level
    }

    void update(float altitude) {
	// ISA air density
	const float P0 = 101325.0f;
	const float R = 287.04f;
	const float T0_K = 288.15f;
	const float TEMP_GRADIENT = -6.5e-3f;
	const float pressure = P0 * powf(1.0f - 0.0065f * altitude / T0_K, 5.2561f);
	const float temperature = T0_K + TEMP_GRADIENT * altitude;
	_rho = pressure / (R * temperature);
    }

    // accessors
    float get_rho() const { return _rho; }
};

///////////////////////////// Manta aerodynamic structures ////////////////////////////////
class MantaPropInteraction {
private:
    const float _centreOfLiftLon{ 0.08f };
    const float _centreOfMassLon{ 0.09f };
    const float _scaler{ 7.0e-8f }; // Discovered empirically to require IRL elevon trim

    // outputs (Body frame)
    matrix::Vector3f _Fa{}; // Body frame
    matrix::Vector3f _Ma{}; //  "     "  

public:
    // Constructor
    MantaPropInteraction() {
	// outputs (Body frame)
	_Fa = matrix::Vector3f(0.0f, 0.0f, 0.0f);
	_Ma = matrix::Vector3f(0.0f, 0.0f, 0.0f);
    }

    // Update aerodynamic forces & moments
    void update(float left_rpm, float right_rpm) {

	const float mean_rpm = (left_rpm + right_rpm) / 2.0f;
	const float F = (mean_rpm * mean_rpm) * _scaler;
	const float M =  F * _centreOfLiftLon;
	const float L = -F * (_centreOfLiftLon / _centreOfMassLon);

	_Fa = matrix::Vector3f(0.0f, 0.0f, L);
	_Ma = matrix::Vector3f(0.0f, M, 0.0f);
    }

    // accessors
    matrix::Vector3f get_Fa() const { return _Fa; }
    matrix::Vector3f get_Ma() const { return _Ma; }
};

struct MantaAero {
protected:
    static float Airspeed(const matrix::Vector3f& v_B) {
	const float vx = v_B(0);
	const float vy = v_B(1);
	const float vz = v_B(2);

	// Get airspeed
	float sumSqr = (vx * vx) + (vy * vy) + (vz * vz);
	if (sumSqr <= 0.0f) {
	    return 0.0f;
	}
	else {
	    return(sqrtf(sumSqr));
	}
    }

    static float EffectiveAirspeed(float alpha,float airspeed,float jetspeed) {
	const float vx = airspeed * std::cos(alpha);
	const float vz = airspeed * std::sin(alpha);

	// Add jet speed along +x (chordwise)
	const float vx_eff = vx + jetspeed;
	const float vz_eff = vz;

	// Calculate effective airspeed and alpha
	return(std::sqrt(vx_eff * vx_eff + vz_eff * vz_eff));
    }

    static float Alpha(const matrix::Vector3f& v_B) {
	const float v_fwd = -v_B(2);
	const float v_dwn =  v_B(0);
	float alpha_rad = 0.0f;
	// Only compute if vx not tiny and significant forwad motion
	const float eps = 1e-6f;
	const float minFwdAirspeed = 0.1f;
	if (abs(v_fwd) > minFwdAirspeed) {
	    if (abs(v_dwn) > eps) alpha_rad = atan2f(v_dwn, v_fwd);
	}
	//printf("v_fwd[%f] v_dwn[%f] alpha_rad[%f]\n", (double)v_fwd, (double)v_dwn, (double)alpha_rad);
	return(alpha_rad);
    }

    static float EffectiveAlpha(float alpha, float airspeed, float jetspeed) {
	const float vx = airspeed * std::cos(alpha);
	const float vz = airspeed * std::sin(alpha);

	// Add jet speed along +x (chordwise)
	const float vx_eff = vx + jetspeed;
	const float vz_eff = vz;

	// Calculate effective alpha
	return(std::atan2(vz_eff, vx_eff));
    }

    static float Beta(const matrix::Vector3f& v_B) {
	const float v_fwd   = -v_B(2);
	const float v_right =  v_B(1);
	float beta_rad = 0.0f;
	// Only compute if vx not tiny and significant forwad motion
	const float eps = 1e-6f;
	const float minFwdAirspeed = 0.1f;
	if (abs(v_fwd) > minFwdAirspeed) {
	    if (abs(v_right) > eps) beta_rad = atan2f(v_right, v_fwd);
	}
	// printf("v_fwd[%f] v_right[%f] beta_rad[%f]\n", (double)v_fwd, (double)v_right, (double)beta_rad);
	return(beta_rad);
    }

    // Dynamic pressure(pressure due to airspeed)
    float  Q(float rho, float airspeed) {
	return(0.5f * (rho * (airspeed * airspeed)));
    }
    
    float  FlatPlateCl(float deflection) {
	return (2.0f * M_PI_F) * deflection;
    }

    float FlatPlateForce(float rho, float airspeed, float area, float deflection) {
	return(Q(rho, airspeed) * area * FlatPlateCl(deflection));
    }

};

class MantaProp : private MantaAero {
private:
    // Config
    float _right_dir{ 0 };
    const float _kv = 780.0f;
    const float _voltage = 22.0f;
    const float _lateralLocation{ 0.11f };
    const float _maxReactiveTorque{ 1.4f };
    const float _diameter{ 0.254f };
    const float _radius{ _diameter / 2.0f };

    // State
    float _jetspeed{0.0f};
    float _rpm{0.0f};

    // outputs (Body frame)
    matrix::Vector3f _Fa{}; // Body frame
    matrix::Vector3f _Ma{}; //  "     "  

public:
    // Constructor
    MantaProp(float right_dir) {
	// Config
	_right_dir = right_dir;

	// outputs (Body frame)
	_Fa = matrix::Vector3f(0.0f, 0.0f, 0.0f);
	_Ma = matrix::Vector3f(0.0f, 0.0f, 0.0f);
    }

    // Update aerodynamic forces & moments
    void update(const matrix::Vector3f& v_B, const matrix::Vector3f& w_B, float rho, float throttle) {

	// Assume perfect kV behaviour
	const float rpm = throttle * _kv * _voltage;
	_rpm = rpm;

	// Get vehicle airspeed
	const float airspeed = Airspeed(v_B);

	// Thrust from the APC D10P7B2TE model (Newtons, positive = along +axis of the prop)
	const float thrust = -apc_d10p7b2te::thrust_from_rpm_velocity(rpm, airspeed, rho, _diameter);

	// Airspeed
	_jetspeed = Jetspeed(thrust, rho);

	// Hover-roll torque
	const float torqueX = thrust* _lateralLocation* _right_dir;

	// Hover-yaw torque
	const float torqueZ = -(float)apc_d10p7b2te::torque_from_rpm_velocity(rpm, airspeed, rho, _diameter) * _right_dir;

	// printf("Throttle=%f Thrust=%f TorqueZ = % f \n", (double)throttle, (double)thrust, (double)torqueZ);
	_Fa = matrix::Vector3f(0.0f, 0.0f, thrust);
	_Ma = matrix::Vector3f(torqueX, 0.0f, torqueZ);
    }

    // accessors
    float            get_rpm() const { return _rpm; }
    float            get_jetspeed() const { return _jetspeed; }
    matrix::Vector3f get_Fa() const { return _Fa; }
    matrix::Vector3f get_Ma() const { return _Ma; }

private:
    float Jetspeed(float thrust, float rho)
    {
	const float A = M_PI_F * _radius * _radius;

	// Induced velocity at disk: v_i = sqrt(T / (2 rho A))
	float v_i = sqrtf(abs(thrust) / (2.0f * rho * A));

	// Scale for narrowing of jet pipe
	const float jetPipeWidthFactor = 0.7f;
	const float v_add = v_i / (jetPipeWidthFactor * jetPipeWidthFactor);

	// Report
	return v_add;
    }
};

class MantaFlap : private MantaAero {

private:
    // Config
    float _right_dir;
    const float _chord{ 0.08f };
    const float _span{ 0.16f };
    const float _area{ _chord * _span };

    const float _centreOfLiftLatAbs{ 0.13f };
    float       _centreOfLiftLat;
    const float _centreOfLiftLon{ -0.2f } ;
    const float _maxDeflectionRads{ math::radians(55.0f) };
    const float _trimDeflectionRads{ math::radians(-15.0f) };

    // outputs (Body frame)
    matrix::Vector3f _Fa{};
    matrix::Vector3f _Ma{};

public:
    // Constructor
    MantaFlap(float right_dir) {
	_right_dir = right_dir;
	_centreOfLiftLat = _centreOfLiftLatAbs * right_dir;

	_Fa = matrix::Vector3f(0.0f, 0.0f, 0.0f);
	_Ma = matrix::Vector3f(0.0f, 0.0f, 0.0f);
    }

    // Update aerodynamic forces & moments
    void update(const matrix::Vector3f& v_B, const matrix::Vector3f& w_B, float rho, float elevon, float jetspeed) {

	// Get aircraft airspeed/alpha
	float airspeed = Airspeed(v_B);
	const float alpha_rad = Alpha(v_B);

	// Get effective airspeed and alpha
	const float airspeed_eff = EffectiveAirspeed(alpha_rad, airspeed, jetspeed);
	const float alpha_eff_rad = EffectiveAlpha(alpha_rad, airspeed, jetspeed);

	const float elev_deflection_rad = elevon * _maxDeflectionRads;
	const float deflection_rad = -alpha_eff_rad + elev_deflection_rad + _trimDeflectionRads;

	// Get lift force
	const float L = FlatPlateForce(rho, airspeed_eff, _area, deflection_rad);

	// Get drag force
	const float v_down = -w_B(1) * _centreOfLiftLon;
	const float sideDeflection = ((v_down > 0.0f) ? math::radians(-90.0f) : math::radians(90.0f));
	const float D = FlatPlateForce(rho, v_down, _area, sideDeflection);

	// Net force
	const float F = L - D;

	// Resulting moments
	float momentLon = -F * _centreOfLiftLon;
	float momentLat = -F * _centreOfLiftLat;

	_Fa = matrix::Vector3f(0.0f, 0.0f, 0.0f);
	_Ma = matrix::Vector3f(0.0f, momentLon, momentLat);
    }

    // accessors
    matrix::Vector3f get_Fa() const { return _Fa; }
    matrix::Vector3f get_Ma() const { return _Ma; }
};

class MantaFin : private MantaAero {
private:
    float _right_dir;
    const float _centreOfLiftLon{ -0.06f };
    const float _span{ 0.03f };
    const float _mac{ 0.02f };
    const float _area{ _span * _mac };

    // outputs (Body frame)
    matrix::Vector3f _Fa{};
    matrix::Vector3f _Ma{};

public:
    // Constructor
    MantaFin(float right_dir) {
	_right_dir = right_dir;
	_Fa = matrix::Vector3f(0.0f, 0.0f, 0.0f);
	_Ma = matrix::Vector3f(0.0f, 0.0f, 0.0f);
    }

    // Update aerodynamic forces & moments
    void update(const matrix::Vector3f& v_B, const matrix::Vector3f& w_B, float rho, float jetspeed) {

	// Calculate lateral force
	const float airspeed = Airspeed(v_B) + jetspeed;
	const float beta = Beta(v_B);
	const float L = FlatPlateForce(rho, airspeed, _area, beta);

	// Calculate drag force
	const float v_right = w_B(0) * _centreOfLiftLon;
	const float sideDeflection = ((v_right > 0.0f) ? math::radians(-90.0f) : math::radians(90.0f));
	const float D = FlatPlateForce(rho, v_right, _area, sideDeflection);

	// Net force/moment
	const float F = L - D;
	const float aeroMomentLon = -F * _centreOfLiftLon;

	// Pack result
	_Fa = matrix::Vector3f(0.0f, 0.0f, 0.0f);
	_Ma = matrix::Vector3f(aeroMomentLon, 0.0f, 0.0f);
    }

    // accessors
    matrix::Vector3f get_Fa() const { return _Fa; }
    matrix::Vector3f get_Ma() const { return _Ma; }
};

class MantaWing : private MantaAero {
private:
    // geometry & state
    float _right_dir{ 0.0f };
    const float _span{ 0.15f };
    const float _mac{ 0.32f };
    const float _area{ _span * _mac };
    const float _peakClAlpha{ 25.0f };
    const float _peakCl{ 1.6f };
    const float _Cd0  = 0.0414f;
    const float _Cdi = 0.0769f;

    const float _centreOfLiftLon{ -0.05f };
    const float _centreOfLiftLatAbs{ 0.04f };
    float       _centreOfLiftLat{ 0.0f };

    // outputs (Body frame)
    float _airspeed{ 0.0f };
    float _alpha{ 0.0f };
    matrix::Vector3f _Fa{};
    matrix::Vector3f _Ma{};
    matrix::Vector3f _v_S{};

public:
    // Constructor
    MantaWing(float right_dir) {
	_right_dir = right_dir;
	_centreOfLiftLat = _centreOfLiftLatAbs * right_dir;
    }

    // Update aerodynamic forces & moments
    void update(const matrix::Vector3f& v_B, const matrix::Vector3f& w_B, float rho, float jetspeed) {
	
	// Get aircraft airspeed/alpha
	const float alpha_rad = Alpha(v_B);
	_alpha = math::degrees(alpha_rad);
	const float airspeed = Airspeed(v_B);
	_airspeed = airspeed;

	// Get effective airspeed and alpha
	const float airspeed_eff = EffectiveAirspeed(alpha_rad, airspeed, jetspeed);
	const float alpha_eff_deg = math::degrees(EffectiveAlpha(alpha_rad, airspeed, jetspeed));

	// Aerodynamic forces/moments
	const float lift = Lift(rho, airspeed_eff, alpha_eff_deg);    // TODO - split lift into x/z components
	const float aeroMomentLon = -lift * _centreOfLiftLon;
	const float aeroMomentLat = 0.0f;                             // Rolling moment assumed to be symmetrical due to propwash mixing
	const float dragLon = Drag(rho, airspeed_eff, alpha_eff_deg); // TODO - split drag into x/z components

	// Empirically discovered rotational drag around pitch axis
	const float KDW_y = -0.01f; // TODO - get calculated value
	const float dragMomentLon = KDW_y * w_B(1);

	// Calculate lateral-drift drag
	const float v_right = v_B(1);
	const float sideDeflection = ((v_right > 0.0f) ? math::radians(90.0f) : math::radians(-90.0f));
	const float sideArea = 0.03f * 0.20f;
	const float dragLat = FlatPlateForce(rho, v_right, sideArea, sideDeflection);

	// Pack result
	_Fa = matrix::Vector3f(-lift, -dragLat, dragLon);
	_Ma = matrix::Vector3f(0.0f, aeroMomentLon + dragMomentLon, aeroMomentLat);
    }

    // accessors
    float            get_airspeed() const { return _airspeed; }
    float            get_alpha()    const { return _alpha; }
    matrix::Vector3f get_Fa() const { return _Fa; }
    matrix::Vector3f get_Ma() const { return _Ma; }
    matrix::Vector3f get_vS() const { return _v_S; }

private:

    float Drag(float rho, float speed, float alphaDegs) {
	// Aerodynamic drag
	return DragCoef(alphaDegs) * Q(rho, speed) * _area;
    }

    float Lift(float rho, float airspeed, float alphaDegs) {
	const float liftCoef = LiftCoef(alphaDegs);
	const float lift = liftCoef * Q(rho, airspeed) * _area;
	return lift;
    }

    float DragCoef(float alphaDegs) {
	const float Cl = LiftCoef(alphaDegs);
	return _Cd0 + (_Cdi * Cl *Cl);
    }

    float LiftCoef(float alphaDegs) {
	const float alphaDegsAbs = fabsf(alphaDegs);

	float Cl = 0.0f;
	if (alphaDegsAbs < _peakClAlpha) {
	    Cl = (_peakCl / _peakClAlpha) * alphaDegsAbs;
	}
	else {
	    Cl = (_peakCl - ((alphaDegsAbs - _peakClAlpha) / (90.0f - _peakClAlpha))) * _peakCl;
	    if (Cl < 0.0f) Cl = 0.0f;
	}

	return (alphaDegs < 0.0f) ? -Cl : Cl;
    }
};
