/**
 * @file sih.cpp
 * Simulator in Hardware
 */

#include "aero.hpp"
#include "sih.hpp"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>

#include <drivers/drv_pwm_output.h>         // to get PWM flags
#include <lib/drivers/device/Device.hpp>

using namespace math;
using namespace matrix;
using namespace time_literals;

Sih::Sih() :
    ModuleParams(nullptr)
{}

Sih::~Sih()
{
    perf_free(_loop_perf);
    perf_free(_loop_interval_perf);
}

void Sih::run()
{
    _px4_accel.set_temperature(T1_C);
    _px4_gyro.set_temperature(T1_C);

    init_variables();
    parameters_updated(false);

    const hrt_abstime task_start = hrt_absolute_time();
    _last_run = task_start;
    _airspeed_time = task_start;
    _dist_snsr_time = task_start;
    _vehicle = (VehicleType)constrain(_sih_vtype.get(), static_cast<typeof _sih_vtype.get()>(0),
	static_cast<typeof _sih_vtype.get()>(3));

    _actuator_out_sub = uORB::Subscription{ ORB_ID(actuator_outputs_sim) };

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
    lockstep_loop();
#else
    realtime_loop();
#endif
    exit_and_cleanup();
}

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
// Get current timestamp in microseconds
static uint64_t micros()
{
    struct timeval t;
    gettimeofday(&t, nullptr);
    return t.tv_sec * ((uint64_t)1000000) + t.tv_usec;
}

void Sih::lockstep_loop()
{
    int rate = math::min(_imu_gyro_ratemax.get(), _imu_integration_rate.get());

    // default to 400Hz (2500 us interval)
    if (rate <= 0) {
	rate = 400;
    }

    // 200 - 2000 Hz
    int sim_interval_us = math::constrain(int(roundf(1e6f / rate)), 500, 5000);

    float speed_factor = 1.f;
    const char* speedup = getenv("PX4_SIM_SPEED_FACTOR");

    if (speedup) {
	speed_factor = atof(speedup);
    }

    int rt_interval_us = int(roundf(sim_interval_us / speed_factor));

    PX4_INFO("Simulation loop with %d Hz (%d us sim time interval)", rate, sim_interval_us);
    PX4_INFO("Simulation with %.1fx speedup. Loop with (%d us wall time interval)", (double)speed_factor, rt_interval_us);
    uint64_t pre_compute_wall_time_us;

    while (!should_exit()) {
	pre_compute_wall_time_us = micros();
	perf_count(_loop_interval_perf);

	_current_simulation_time_us += sim_interval_us;
	struct timespec ts;
	abstime_to_ts(&ts, _current_simulation_time_us);
	px4_clock_settime(CLOCK_MONOTONIC, &ts);

	perf_begin(_loop_perf);
	sensor_step();
	perf_end(_loop_perf);

	// Only do lock-step once we received the first actuator output
	int sleep_time;
	uint64_t current_wall_time_us;

	if (_last_actuator_output_time <= 0) {
	    PX4_DEBUG("SIH starting up - no lockstep yet");
	    current_wall_time_us = micros();
	    sleep_time = math::max(0, sim_interval_us - (int)(current_wall_time_us - pre_compute_wall_time_us));

	}
	else {
	    px4_lockstep_wait_for_components();
	    current_wall_time_us = micros();
	    sleep_time = math::max(0, rt_interval_us - (int)(current_wall_time_us - pre_compute_wall_time_us));
	}

	_achieved_speedup = 0.99f * _achieved_speedup + 0.01f * ((float)sim_interval_us / (float)(
	    current_wall_time_us - pre_compute_wall_time_us + sleep_time));
	usleep(sleep_time);
    }
}
#endif

static void timer_callback(void* sem)
{
    px4_sem_post((px4_sem_t*)sem);
}

void Sih::realtime_loop()
{
    int rate = _imu_gyro_ratemax.get();

    // default to 250 Hz (4000 us interval)
    if (rate <= 0) {
	rate = 250;
    }

    // 200 - 2000 Hz
    int interval_us = math::constrain(int(roundf(1e6f / rate)), 500, 5000);

    px4_sem_init(&_data_semaphore, 0, 0);
    hrt_call_every(&_timer_call, interval_us, interval_us, timer_callback, &_data_semaphore);

    while (!should_exit()) {
	px4_sem_wait(&_data_semaphore);     // periodic real time wakeup
	perf_begin(_loop_perf);
	sensor_step();
	perf_end(_loop_perf);
    }

    hrt_cancel(&_timer_call);
    px4_sem_destroy(&_data_semaphore);
}

void Sih::sensor_step()
{
    // check for parameter updates
    if (_parameter_update_sub.updated()) {
	// clear update
	parameter_update_s pupdate;
	_parameter_update_sub.copy(&pupdate);

	// update parameters from storage
	updateParams();
	parameters_updated(false);
    }

    perf_begin(_loop_perf);

    const hrt_abstime now = hrt_absolute_time();
    const float dt = (now - _last_run) * 1e-6f;
    _last_run = now;

    read_motors(dt);
    generate_force_and_torques();
    equations_of_motion(dt);
    reconstruct_sensors_signals(now);

    if ((_vehicle == VehicleType::TailsitterVTOL) && (now - _airspeed_time >= 50_ms)) {
	_airspeed_time = now;
	send_airspeed(now);
    }

    // distance sensor published at 50 Hz
    if (now - _dist_snsr_time >= 20_ms
	&& fabs(_distance_snsr_override) < 10000) {
	_dist_snsr_time = now;
	send_dist_snsr(now);
    }

    publish_ground_truth(now);
    perf_end(_loop_perf);
}

void Sih::parameters_updated(bool force_reset)
{
    if (!_lpos_ref.isInitialized()
	|| force_reset
	|| (fabsf(static_cast<float>(_lpos_ref.getProjectionReferenceLat()) - _sih_lat0.get()) > FLT_EPSILON)
	|| (fabsf(static_cast<float>(_lpos_ref.getProjectionReferenceLon()) - _sih_lon0.get()) > FLT_EPSILON)
	|| (fabsf(_lpos_ref_alt - _sih_h0.get()) > FLT_EPSILON)) {
	_lpos_ref.initReference(static_cast<double>(_sih_lat0.get()), static_cast<double>(_sih_lon0.get()));
	_lpos_ref_alt = _sih_h0.get();

	// Reset earth position, velocity and attitude
	_lla.setLatitudeDeg(static_cast<double>(_sih_lat0.get()));
	_lla.setLongitudeDeg(static_cast<double>(_sih_lon0.get()));
	_lla.setAltitude(_lpos_ref_alt);
	_p_E = _lla.toEcef();

	const Dcmf R_E2N = computeRotEcefToNed(_lla);
	_R_N2E = R_E2N.transpose();
	_v_E = _R_N2E * _v_N;

	_q_E = Quatf(_R_N2E) * _q;
	_q_E.normalize();
    }

    _MASS = _sih_mass.get();

    _I = diag(Vector3f(_sih_ixx.get(), _sih_iyy.get(), _sih_izz.get()));
    _I(0, 1) = _I(1, 0) = _sih_ixy.get();
    _I(0, 2) = _I(2, 0) = _sih_ixz.get();
    _I(1, 2) = _I(2, 1) = _sih_iyz.get();

    // guards against too-small determinants
    _Im1 = 100.0f * inv(static_cast<typeof _I>(100.0f * _I));

    _distance_snsr_min = _sih_distance_snsr_min.get();
    _distance_snsr_max = _sih_distance_snsr_max.get();
    _distance_snsr_override = _sih_distance_snsr_override.get();

    _T_TAU = _sih_thrust_tau.get();
}

void Sih::init_variables()
{
    srand(1234);    // initialize the random seed once before calling generate_wgn()

    _lpos = Vector3f(0.0f, 0.0f, 0.0f);
    _v_N = Vector3f(0.0f, 0.0f, 0.0f);
    _p_E = Vector3d(Wgs84::equatorial_radius, 0.0, 0.0);
    _v_E = Vector3f(0.0f, 0.0f, 0.0f);
    _q = Quatf(1.0f, 0.0f, 0.0f, 0.0f);
    _q_E = Quatf(Eulerf(0.f, -M_PI_2_F, 0.f));
    _w_B = Vector3f(0.0f, 0.0f, 0.0f);

    for (int i = 0; i < NUM_ACTUATORS_MAX; i++) {
	_u[i] = 0.0f;
    }

    _Fa_E.setAll(0.f);
    _Ma_B.setAll(0.f);
    _T_B.setAll(0.f);
    _Mt_B.setAll(0.f);
    _specific_force_E.setAll(0.f);
    _v_E_dot.setAll(0.f);
    _v_N_dot.setAll(0.f);
    _grounded = false;
}

void Sih::check_reset(float left_throt,float right_throt,float left_elev,float right_elev)
{
    static bool _reset_triggered = false;
    static int  _reset_count = 0;

    // Check for reset trigger
    const float throt_limit = 0.001f;
    const float elev_limit = -0.990f;
    // printf("Throt[%f / %f] Elev[%f / %f]\n", (double)left_throt, (double)right_throt, (double)left_elev, (double)right_elev);
    if ((left_throt < throt_limit) && (right_throt < throt_limit) && (left_elev < elev_limit)) {
	// Start reset state machine
	if (!_reset_triggered) {
	    printf("*** RESET START ***\n");
	    _reset_triggered = true;
	    _reset_count = 0;
	}
    }

    // Run reset state machine
    if (_reset_triggered) {
	if (_reset_count < 500) {
	    init_variables();
	    parameters_updated(true);
	    _reset_count++;
	}
	else {
	    _reset_triggered = false;
	    printf("*** RESET END ***\n");
	}
    }
}

void Sih::read_motors(const float dt)
{
    actuator_outputs_s actuators_out;
    if (_actuator_out_sub.update(&actuators_out)) {
	_last_actuator_output_time = actuators_out.timestamp;

	for (int i = 0; i < NUM_ACTUATORS_MAX; i++) { // saturate the motor signals
	    if ((_vehicle == VehicleType::FixedWing && i < 3) || (_vehicle == VehicleType::TailsitterVTOL && i > 3)) {
		_u[i] = actuators_out.output[i];

	    }
	    else {
		float u_sp = actuators_out.output[i];
		_u[i] = _u[i] + dt / _T_TAU * (u_sp - _u[i]); // first order transfer function with time constant tau
	    }
	}
    }
}

void Sih::generate_force_and_torques()
{
    // Only Manta supported
    if (_vehicle != VehicleType::TailsitterVTOL) {
	PX4_INFO("Only TailsitterVTOL supported by Manta model");
    }

    // Extract controls (assumes FLAP_MAX is in radians)
    float left_elev = _u[5];
    float right_elev = _u[4];
    float left_throt = _u[0];
    float right_throt = _u[1];

    // Check for external reset
    check_reset(left_throt, right_throt, left_elev, right_elev);

    // Kinematics and altitude
    const Vector3f v_B = _q_E.rotateVectorInverse(_v_E);
    const float& alt = _lla.altitude();

    // Update environment
    _world.update(alt);

    // Update aero components
    // printf("Alt[%.1f]\n", (double)alt);
    _prop_left.update(v_B, _w_B, _world.get_rho(), left_throt);
    _wing_left.update(v_B, _w_B, _world.get_rho(), _prop_left.get_jetspeed());
    _flap_left.update(v_B, _w_B, _world.get_rho(), left_elev, _prop_left.get_jetspeed());
    _fin_left.update(v_B, _w_B, _world.get_rho(), _prop_left.get_jetspeed());

    _prop_right.update(v_B, _w_B, _world.get_rho(), right_throt);
    _wing_right.update(v_B, _w_B, _world.get_rho(), _prop_right.get_jetspeed());
    _flap_right.update(v_B, _w_B, _world.get_rho(), right_elev, _prop_right.get_jetspeed());
    _fin_right.update(v_B, _w_B, _world.get_rho(), _prop_right.get_jetspeed());

    _prop_interaction.update(_prop_left.get_rpm(), _prop_right.get_rpm());

    // Component forces (in body frame)
    const Vector3f Fa_B =
	_wing_left.get_Fa() + _wing_right.get_Fa() +
	_prop_left.get_Fa() + _prop_right.get_Fa() +
	_flap_left.get_Fa() + _flap_right.get_Fa() +
	_fin_left.get_Fa() + _fin_right.get_Fa() +
	_prop_interaction.get_Fa();
    _Fa_E = _q_E.rotateVector(Fa_B); // Rotate summed aerodynamic forces to earth frame

    // Component moments (in body frame)
    _Ma_B =
	_wing_left.get_Ma() + _wing_right.get_Ma() +
	_prop_left.get_Ma() + _prop_right.get_Ma() +
	_flap_left.get_Ma() + _flap_right.get_Ma() +
	_fin_left.get_Ma() + _fin_right.get_Ma() +
	_prop_interaction.get_Ma();

    // printf("Throt[%.2f/%.2f Elev[%.2f/%.2f] \n", (double)left_throt, (double)right_throt, (double)left_elev, (double)right_elev);
    //printf("Fa[%.2f/%.2f/%.2f] Ma[%.2f/%.2f/%.2f] \n", (double)_Fa_E(0), (double)_Fa_E(1), (double)_Fa_E(2), (double)_Ma_B(0), (double)_Ma_B(1), (double)_Ma_B(2));
}

float Sih::computeGravity(const double lat)
{
    // Somigliana formula for gravitational acceleration
    const double sin_lat = sin(lat);
    const double g = LatLonAlt::Wgs84::gravity_equator * (1.0 + 0.001931851353 * sin_lat * sin_lat) / sqrt(
	1.0 - LatLonAlt::Wgs84::eccentricity2 * sin_lat * sin_lat);
    return static_cast<float>(g);
}

void Sih::equations_of_motion(const float dt)
{
    const Vector3f gravity_acceleration_E = Vector3f(_R_N2E.col(2)) * computeGravity(
	_lla.latitude_rad()); // gravity along the Down axis
    const Vector3f coriolis_acceleration_E = -2.f * Vector3f(0.f, 0.f, CONSTANTS_EARTH_SPIN_RATE).cross(_v_E);

    const Vector3f weight_E = _MASS * gravity_acceleration_E;
    Vector3f sum_of_forces_E = _Fa_E + _q_E.rotateVector(_T_B) + weight_E;

    // fake ground, avoid free fall
    const float force_down = Vector3f(_R_N2E.transpose() * sum_of_forces_E)(2);
    Vector3f ground_force_E;

    if ((_lla.altitude() - _lpos_ref_alt) < 0.f && force_down > 0.f) {
	ground_force_E = -sum_of_forces_E;
	if (!_grounded) {
	    // if we just hit the floor
	    // compute the force that will stop the vehicle in one time step
	    ground_force_E += -_v_E / dt * _MASS;
	}
	_grounded = true;

    }
    else {
	_grounded = false;
    }

    if (_grounded) {
	// Lock the vehicle in place when grounded
	_v_E(0) = 0.f;
	_v_E(1) = 0.f;
	_w_B.setAll(0.f);
    }

    sum_of_forces_E += ground_force_E;
    const Vector3f acceleration_E = sum_of_forces_E / _MASS;
    _specific_force_E = acceleration_E - gravity_acceleration_E;

    _v_E_dot = acceleration_E + coriolis_acceleration_E;

    // add fictitious transport rate acceleration as the local navigation frame rotates
    // to stay tangent to the ellipsoid
    const Vector3f transport_rate = -_lla.computeAngularRateNavFrame(_v_N).cross(_v_N);
    _v_N_dot = _R_N2E.transpose() * _v_E_dot + transport_rate;

    // forward Euler velocity integation
    Vector3f v_E_prev = _v_E;
    _v_E = _v_E + (_v_E_dot * dt);
    // trapezoidal position integration
    _p_E = _p_E + Vector3d(_v_E + v_E_prev) * 0.5 * static_cast<double>(dt);

    const Quatf dq(AxisAnglef(_w_B * dt));

    _q_E = _q_E * dq;
    _q_E.normalize();

    const Vector3f w_B_dot = _Im1 * (_Mt_B + _Ma_B - _w_B.cross(_I * _w_B)); // conservation of angular momentum
    _w_B = constrain(_w_B + w_B_dot * dt, -6.0f * M_PI_F, 6.0f * M_PI_F);

    ecefToNed();

    _lpos_ref.project(_lla.latitude_deg(), _lla.longitude_deg(), _lpos(0), _lpos(1));
    _lpos(2) = -(_lla.altitude() - _lpos_ref_alt);
}

void Sih::ecefToNed()
{
    _lla = LatLonAlt::fromEcef(_p_E);

    const Dcmf C_SE = computeRotEcefToNed(_lla);
    _R_N2E = C_SE.transpose();

    // Transform velocity to NED frame
    _v_N = C_SE * _v_E;
    _q = Quatf(C_SE) * _q_E;
    _q.normalize();
}

Dcmf Sih::computeRotEcefToNed(const LatLonAlt& lla)
{
    // Calculate the ECEF to NED coordinate transformation matrix
    const double cos_lat = cos(lla.latitude_rad());
    const double sin_lat = sin(lla.latitude_rad());
    const double cos_lon = cos(lla.longitude_rad());
    const double sin_lon = sin(lla.longitude_rad());

    const float val[] = { (float)(-sin_lat * cos_lon), (float)(-sin_lat * sin_lon), (float)cos_lat,
			 (float)-sin_lon, (float)cos_lon, 0.f,
			 (float)(-cos_lat * cos_lon), (float)(-cos_lat * sin_lon), (float)-sin_lat
    };

    return Dcmf(val);
}

void Sih::reconstruct_sensors_signals(const hrt_abstime& time_now_us)
{
    // The sensor signals reconstruction and noise levels are from [1]
    // [1] Bulka, Eitan, and Meyer Nahon. "Autonomous fixed-wing aerobatics: from theory to flight."
    //     In 2018 IEEE International Conference on Robotics and Automation (ICRA), pp. 6573-6580. IEEE, 2018.

    // IMU
    const Dcmf R_E2B(_q_E.inversed());
    Vector3f accel_noise;
    Vector3f gyro_noise;

    if (_T_B.longerThan(FLT_EPSILON)) {
	accel_noise = noiseGauss3f(0.5f, 1.7f, 1.4f);
	gyro_noise = noiseGauss3f(0.14f, 0.07f, 0.03f);

    }
    else {
	// Lower noise when not armed
	accel_noise = noiseGauss3f(0.1f, 0.1f, 0.1f);
	gyro_noise = noiseGauss3f(0.01f, 0.01f, 0.01f);
    }

    Vector3f specific_force_B = R_E2B * _specific_force_E;
    Vector3f accel = specific_force_B + accel_noise;

    const Vector3f earth_spin_rate_B = R_E2B * Vector3f(0.f, 0.f, CONSTANTS_EARTH_SPIN_RATE);
    Vector3f gyro = _w_B + earth_spin_rate_B + gyro_noise;

    // update IMU every iteration
    _px4_accel.update(time_now_us, accel(0), accel(1), accel(2));
    _px4_gyro.update(time_now_us, gyro(0), gyro(1), gyro(2));
}

void Sih::send_airspeed(const hrt_abstime& time_now_us)
{
    // TODO: send differential pressure instead?
    airspeed_s airspeed{};
    airspeed.timestamp_sample = time_now_us;

    // regardless of vehicle type, body frame, etc this holds as long as wind=0
    airspeed.true_airspeed_m_s = fmaxf(0.1f, _v_E.norm() + generate_wgn() * 0.2f);
    airspeed.indicated_airspeed_m_s = airspeed.true_airspeed_m_s * sqrtf(_world.get_rho() / RHO);
    airspeed.confidence = 0.7f;
    airspeed.timestamp = hrt_absolute_time();
    _airspeed_pub.publish(airspeed);
}

void Sih::send_dist_snsr(const hrt_abstime& time_now_us)
{
    device::Device::DeviceId device_id;
    device_id.devid_s.bus_type = device::Device::DeviceBusType::DeviceBusType_SIMULATION;
    device_id.devid_s.bus = 0;
    device_id.devid_s.address = 0;
    device_id.devid_s.devtype = DRV_DIST_DEVTYPE_SIM;

    distance_sensor_s distance_sensor{};
    // distance_sensor.timestamp_sample = time_now_us;
    distance_sensor.device_id = device_id.devid;
    distance_sensor.type = distance_sensor_s::MAV_DISTANCE_SENSOR_LASER;
    distance_sensor.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
    distance_sensor.min_distance = _distance_snsr_min;
    distance_sensor.max_distance = _distance_snsr_max;
    distance_sensor.signal_quality = -1;

    if (_distance_snsr_override >= 0.f) {
	distance_sensor.current_distance = _distance_snsr_override;

    }
    else {
	distance_sensor.current_distance = -_lpos(2) / _q.dcm_z()(2);

	if (distance_sensor.current_distance > _distance_snsr_max) {
	    // this is based on lightware lw20 behaviour
	    distance_sensor.current_distance = UINT16_MAX / 100.f;

	}
    }

    distance_sensor.timestamp = hrt_absolute_time();
    _distance_snsr_pub.publish(distance_sensor);
}

void Sih::publish_ground_truth(const hrt_abstime& time_now_us)
{
    {
	// publish angular velocity groundtruth
	vehicle_angular_velocity_s angular_velocity{};
	angular_velocity.timestamp_sample = time_now_us;
	angular_velocity.xyz[0] = _w_B(0); // rollspeed;
	angular_velocity.xyz[1] = _w_B(1); // pitchspeed;
	angular_velocity.xyz[2] = _w_B(2); // yawspeed;
	angular_velocity.timestamp = hrt_absolute_time();
	_angular_velocity_ground_truth_pub.publish(angular_velocity);
    }

    {
	// publish attitude groundtruth
	vehicle_attitude_s attitude{};
	attitude.timestamp_sample = time_now_us;
	_q.copyTo(attitude.q);
	attitude.timestamp = hrt_absolute_time();
	_attitude_ground_truth_pub.publish(attitude);
    }

    {
	// publish local position groundtruth
	vehicle_local_position_s local_position{};
	local_position.timestamp_sample = time_now_us;

	local_position.xy_valid = true;
	local_position.z_valid = true;
	local_position.v_xy_valid = true;
	local_position.v_z_valid = true;

	local_position.x = _lpos(0);
	local_position.y = _lpos(1);
	local_position.z = _lpos(2);

	local_position.vx = _v_N(0);
	local_position.vy = _v_N(1);
	local_position.vz = _v_N(2);

	local_position.z_deriv = _v_N(2);

	local_position.ax = _v_N_dot(0);
	local_position.ay = _v_N_dot(1);
	local_position.az = _v_N_dot(2);

	local_position.xy_global = true;
	local_position.z_global = true;
	local_position.ref_timestamp = _last_run;
	local_position.ref_lat = _lpos_ref.getProjectionReferenceLat();
	local_position.ref_lon = _lpos_ref.getProjectionReferenceLon();
	local_position.ref_alt = _lpos_ref_alt;

	local_position.heading = Eulerf(_q).psi();
	local_position.heading_good_for_control = true;
	local_position.unaided_heading = NAN;

	local_position.timestamp = hrt_absolute_time();
	_local_position_ground_truth_pub.publish(local_position);
    }

    {
	// publish global position groundtruth
	vehicle_global_position_s global_position{};
	global_position.timestamp_sample = time_now_us;
	global_position.lat = _lla.latitude_deg();
	global_position.lon = _lla.longitude_deg();
	global_position.alt = _lla.altitude();
	global_position.alt_ellipsoid = global_position.alt;
	global_position.terrain_alt = -_lpos(2);
	global_position.timestamp = hrt_absolute_time();
	_global_position_ground_truth_pub.publish(global_position);
    }
}

float Sih::generate_wgn()   // generate white Gaussian noise sample with std=1
{
    // algorithm 1:
    // float temp=((float)(rand()+1))/(((float)RAND_MAX+1.0f));
    // return sqrtf(-2.0f*logf(temp))*cosf(2.0f*M_PI_F*rand()/RAND_MAX);
    // algorithm 2: from BlockRandGauss.hpp
    static float V1, V2, S;
    static bool phase = true;
    float X;

    if (phase) {
	do {
	    float U1 = (float)rand() / (float)RAND_MAX;
	    float U2 = (float)rand() / (float)RAND_MAX;
	    V1 = 2.0f * U1 - 1.0f;
	    V2 = 2.0f * U2 - 1.0f;
	    S = V1 * V1 + V2 * V2;
	} while (S >= 1.0f || fabsf(S) < 1e-8f);

	X = V1 * float(sqrtf(-2.0f * float(logf(S)) / S));

    }
    else {
	X = V2 * float(sqrtf(-2.0f * float(logf(S)) / S));
    }

    phase = !phase;
    return X;
}

Vector3f Sih::noiseGauss3f(float stdx, float stdy, float stdz)
{
    return Vector3f(generate_wgn() * stdx, generate_wgn() * stdy, generate_wgn() * stdz);
}

int Sih::print_status()
{
    // SJW TODO
    PX4_INFO("Manta status here");
    return 0;
}

int Sih::task_spawn(int argc, char* argv[])
{
    _task_id = px4_task_spawn_cmd("sih",
	SCHED_DEFAULT,
	SCHED_PRIORITY_MAX,
	1560,
	(px4_main_t)&run_trampoline,
	(char* const*)argv);

    if (_task_id < 0) {
	_task_id = -1;
	return -errno;
    }

    return 0;
}

Sih* Sih::instantiate(int argc, char* argv[])
{
    Sih* instance = new Sih();

    if (instance == nullptr) {
	PX4_ERR("alloc failed");
    }

    return instance;
}

int Sih::custom_command(int argc, char* argv[])
{
    return print_usage("unknown command");
}

int Sih::print_usage(const char* reason)
{
    if (reason) {
	PX4_WARN("%s\n", reason);
    }

    PRINT_MODULE_DESCRIPTION(
	R"DESCR_STR(
		### Description
		This module provides a simulator for Manta
		)DESCR_STR");

    PRINT_MODULE_USAGE_NAME("simulator_sih", "simulation");
    PRINT_MODULE_USAGE_COMMAND("start");
    PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

    return 0;
}

extern "C" __EXPORT int simulator_sih_main(int argc, char* argv[])
{
    return Sih::main(argc, argv);
}
