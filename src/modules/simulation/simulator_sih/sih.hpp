/**
 * @file sih.hpp
 * Simulator in Hardware
 *
 * @author Steve Wright  <steve@wright-airborne.com>
 *
 * AAV Ltd - November 2025
 */

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>

#include <matrix/matrix/math.hpp>   // matrix, vectors, dcm, quaterions
#include <conversion/rotation.h>    // math::radians,
#include <lib/atmosphere/atmosphere.h>        // to get the physical constants
#include <drivers/drv_hrt.h>        // to get the real time
#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>
#include <lib/drivers/gyroscope/PX4Gyroscope.hpp>
#include <lib/geo/geo.h>
#include <lib/lat_lon_alt/lat_lon_alt.hpp>
#include <lib/perf/perf_counter.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/airspeed.h>
#include <uORB/topics/actuator_outputs.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
#include <sys/time.h>
#endif

using namespace time_literals;

class Sih : public ModuleBase<Sih>, public ModuleParams
{
public:
	Sih();
	virtual ~Sih();

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static Sih *instantiate(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase::print_status() */
	int print_status() override;

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::run() */
	void run() override;

	static float generate_wgn();    // generate white Gaussian noise sample

	// generate white Gaussian noise sample as a 3D vector with specified std
	static matrix::Vector3f noiseGauss3f(float stdx, float stdy, float stdz);

private:
	void parameters_updated(bool);

	// simulated sensors
	PX4Accelerometer _px4_accel{1310988}; // 1310988: DRV_IMU_DEVTYPE_SIM, BUS: 1, ADDR: 1, TYPE: SIMULATION
	PX4Gyroscope     _px4_gyro{1310988};  // 1310988: DRV_IMU_DEVTYPE_SIM, BUS: 1, ADDR: 1, TYPE: SIMULATION
	uORB::Publication<distance_sensor_s>  _distance_snsr_pub{ORB_ID(distance_sensor)};
	uORB::Publication<airspeed_s>         _airspeed_pub{ORB_ID(airspeed)};

	// groundtruth
	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_ground_truth_pub{ORB_ID(vehicle_angular_velocity_groundtruth)};
	uORB::Publication<vehicle_attitude_s>         _attitude_ground_truth_pub{ORB_ID(vehicle_attitude_groundtruth)};
	uORB::Publication<vehicle_local_position_s>   _local_position_ground_truth_pub{ORB_ID(vehicle_local_position_groundtruth)};
	uORB::Publication<vehicle_global_position_s>  _global_position_ground_truth_pub{ORB_ID(vehicle_global_position_groundtruth)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _actuator_out_sub{ORB_ID(actuator_outputs)};

	// hard constants
	static constexpr uint16_t NUM_ACTUATORS_MAX = 9;
	static constexpr float T1_C = 15.0f;                        // ground temperature in Celsius
	static constexpr float T1_K = T1_C - atmosphere::kAbsoluteNullCelsius;   // ground temperature in Kelvin
	static constexpr float TEMP_GRADIENT = -6.5f / 1000.0f;    // temperature gradient in degrees per metre
	// Aerodynamic coefficients
	static constexpr float RHO = 1.225f; 	// air density at sea level [kg/m^3]

	void init_variables();
	void check_reset(float, float, float, float);

	// read the motor signals outputted from the mixer
	void read_motors(const float dt);

	// generate the motors thrust and torque in the body frame
	void generate_force_and_torques();

	// apply the equations of motion of a rigid body and integrate one step
	void equations_of_motion(const float dt);

	// reconstruct the noisy sensor signals
	void reconstruct_sensors_signals(const hrt_abstime &time_now_us);
	void send_airspeed(const hrt_abstime &time_now_us);
	void send_dist_snsr(const hrt_abstime &time_now_us);
	void publish_ground_truth(const hrt_abstime &time_now_us);
	void generate_manta_aerodynamics(const float roll_cmd, const float pitch_cmd, const float yaw_cmd, const float thrust);
	void sensor_step();
	static float computeGravity(double lat);

	void ecefToNed();
	static matrix::Dcmf computeRotEcefToNed(const LatLonAlt &lla);

	struct Wgs84 {
		static constexpr double equatorial_radius = 6378137.0;
		static constexpr double eccentricity = 0.0818191908425;
		static constexpr double eccentricity2 = eccentricity * eccentricity;
		static constexpr double gravity_equator = 9.7803253359;
	};


#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	void lockstep_loop();
	uint64_t _current_simulation_time_us{0};
	float _achieved_speedup{0.f};
#endif

	void realtime_loop();

	px4_sem_t       _data_semaphore;
	hrt_call 	_timer_call{};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": cycle interval")};

	hrt_abstime _last_run{0};
	hrt_abstime _last_actuator_output_time{0};
	hrt_abstime _airspeed_time{0};
	hrt_abstime _dist_snsr_time{0};

	bool        _grounded{true};// whether the vehicle is on the ground

	matrix::Vector3f    _T_B{};           // thrust force in body frame [N]
	matrix::Vector3f    _Mt_B{};          // thruster moments in the body frame [Nm]
	matrix::Vector3f    _Ma_B{};          // aerodynamic moments in the body frame [Nm]
	matrix::Vector3f    _lpos{};          // position in a local tangent-plane frame [m]
	matrix::Vector3f    _v_N{};           // velocity in local navigation frame (NED, body-fixed) [m/s]
	matrix::Vector3f    _v_N_dot{};       // time derivative of velocity in local navigation frame [m/s2]
	matrix::Quatf       _q{};             // quaternion attitude in local navigation frame
	matrix::Vector3f    _w_B{};           // body rates in body frame [rad/s]

	LatLonAlt _lla{};

	// Quantities in Earth-centered-Earth-fixed coordinates
	matrix::Vector3f    _Fa_E{};          // aerodynamic force in ECEF frame [N]
	matrix::Vector3f    _specific_force_E{};
	matrix::Quatf       _q_E{};
	matrix::Vector3d    _p_E{};
	matrix::Vector3f    _v_E{};
	matrix::Vector3f    _v_E_dot{};
	matrix::Dcmf        _R_N2E;           // local navigation to ECEF frame rotation matrix

	float       _u[NUM_ACTUATORS_MAX] {};         // thruster signals

	enum class VehicleType {Multicopter, FixedWing, TailsitterVTOL, StandardVTOL};

	VehicleType _vehicle = VehicleType::TailsitterVTOL;

	// Manta components
	const float RIGHT =  1.0;
	const float LEFT  = -1.0;

	MantaWorld _world    = MantaWorld();
	MantaWing _wing_left = MantaWing(LEFT);
	MantaProp _prop_left = MantaProp(LEFT);
	MantaFlap _flap_left = MantaFlap(LEFT);
	MantaFin  _fin_left  = MantaFin( LEFT);

	MantaWing _wing_right = MantaWing(RIGHT);
	MantaProp _prop_right = MantaProp(RIGHT);
	MantaFlap _flap_right = MantaFlap(RIGHT);
	MantaFin  _fin_right  = MantaFin( RIGHT);

	MantaPropInteraction _prop_interaction = MantaPropInteraction();

	// parameters
	MapProjection _lpos_ref{};
	float _lpos_ref_alt;
	float _MASS, _T_MAX, _Q_MAX, _L_ROLL, _L_PITCH, _KDV, _KDW, _T_TAU;
	matrix::Matrix3f _I;    // vehicle inertia matrix
	matrix::Matrix3f _Im1;  // inverse of the inertia matrix

	float _distance_snsr_min, _distance_snsr_max, _distance_snsr_override;

	// parameters defined in sih_params.c
	DEFINE_PARAMETERS(
	    (ParamInt<px4::params::IMU_GYRO_RATEMAX>) _imu_gyro_ratemax,
	    (ParamInt<px4::params::IMU_INTEG_RATE>) _imu_integration_rate,
	    (ParamFloat<px4::params::SIH_MASS>) _sih_mass,
	    (ParamFloat<px4::params::SIH_IXX>) _sih_ixx,
	    (ParamFloat<px4::params::SIH_IYY>) _sih_iyy,
	    (ParamFloat<px4::params::SIH_IZZ>) _sih_izz,
	    (ParamFloat<px4::params::SIH_IXY>) _sih_ixy,
	    (ParamFloat<px4::params::SIH_IXZ>) _sih_ixz,
	    (ParamFloat<px4::params::SIH_IYZ>) _sih_iyz,
	    (ParamFloat<px4::params::SIH_LOC_LAT0>) _sih_lat0,
	    (ParamFloat<px4::params::SIH_LOC_LON0>) _sih_lon0,
	    (ParamFloat<px4::params::SIH_LOC_H0>) _sih_h0,
	    (ParamFloat<px4::params::SIH_DISTSNSR_MIN>) _sih_distance_snsr_min,
	    (ParamFloat<px4::params::SIH_DISTSNSR_MAX>) _sih_distance_snsr_max,
	    (ParamFloat<px4::params::SIH_DISTSNSR_OVR>) _sih_distance_snsr_override,
	    (ParamFloat<px4::params::SIH_T_TAU>) _sih_thrust_tau,
	    (ParamInt<px4::params::SIH_VEHICLE_TYPE>) _sih_vtype
	    (ParamFloat<px4::params::SIH_WIND_SPD>) _sih_wind_spd,
	    (ParamFloat<px4::params::SIH_WIND_DIR>) _sih_wind_dir,
	    )
};
