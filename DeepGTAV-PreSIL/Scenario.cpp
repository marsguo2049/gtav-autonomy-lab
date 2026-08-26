#include "Scenario.h"
#include "lib/utils.h"
#include "lib/rapidjson/writer.h"
#include "Rewarders\GeneralRewarder.h"
#include "Rewarders\LaneRewarder.h"
#include "Rewarders\SpeedRewarder.h"
#include "defaults.h"
#include <algorithm>
#include <cmath>
#include <time.h>
#include <fstream>
#include <limits>
#include <string>
#include <sstream>
#include "Functions.h"
#include "Constants.h"
#include <Eigen/Core>
#include <sstream>
#include "AreaRoaming.h"
#include "DiagnosticLog.h"

// #include "base64.h"

const int PEDESTRIAN_CLASS_ID = 10;

char* Scenario::weatherList[14] = { "CLEAR", "EXTRASUNNY", "CLOUDS", "OVERCAST", "RAIN", "CLEARING", "THUNDER", "SMOG", "FOGGY", "XMAS", "SNOWLIGHT", "BLIZZARD", "NEUTRAL", "SNOW" };
char* Scenario::vehicleList[3] = { "blista", "blista", "blista" };//voltic, packer

namespace {
const double MANUAL_COMMAND_TIMEOUT_SECONDS = 0.75;
const double MANUAL_CONTROL_SECONDS = 3.00;
const double MANUAL_COAST_SECONDS = 0.50;
const float MANUAL_TARGET_SPEED_MPS = 1.00f;
const float MANUAL_MAX_THROTTLE = 0.50f;
const float MANUAL_THROTTLE_FEEDFORWARD = 0.30f;
const float MANUAL_THROTTLE_PROPORTIONAL_GAIN = 0.20f;
const float MANUAL_INITIAL_SPEED_LIMIT_MPS = 0.08f;
const float MANUAL_HARD_SPEED_LIMIT_MPS = 1.50f;
const float MANUAL_HARD_DISPLACEMENT_LIMIT_M = 1.50f;
const float MANUAL_UNEXPECTED_REVERSE_MPS = -0.15f;

// Frozen offline implementation: the bounded heading profile (drivingMode -3)
// adds only lateral feedback to the validated low-speed longitudinal envelope.
// Steering validation was not executed because the final startup gate failed;
// retaining this source does not imply a runtime-validated steering actuator.
const double MANUAL_HEADING_CONTROL_SECONDS = 5.00;
const float MANUAL_HEADING_DELTA_DEGREES = 20.0f;
const float MANUAL_HEADING_TOLERANCE_DEGREES = 3.0f;
const float MANUAL_HEADING_MAX_ERROR_DEGREES = 35.0f;
const float MANUAL_HEADING_STEERING_GAIN = 0.02f;
const float MANUAL_HEADING_MAX_STEERING = 0.25f;
const float MANUAL_HEADING_HARD_DISPLACEMENT_LIMIT_M = 3.00f;

// A separate, still-low-speed profile exists only for an attended visual
// demonstration (drivingMode -2). The validated -1 probe envelope above is
// intentionally unchanged.
const double MANUAL_DEMO_CONTROL_SECONDS = 5.00;
const double MANUAL_DEMO_COAST_SECONDS = 0.75;
const float MANUAL_DEMO_TARGET_SPEED_MPS = 2.00f;
const float MANUAL_DEMO_HARD_SPEED_LIMIT_MPS = 2.50f;
const float MANUAL_DEMO_HARD_DISPLACEMENT_LIMIT_M = 8.00f;

float clampControl(float value, float minimum, float maximum) {
	if (!std::isfinite(value)) return 0.0f;
	return std::max(minimum, std::min(value, maximum));
}

float normalizeHeading360(float degrees) {
	if (!std::isfinite(degrees)) return std::numeric_limits<float>::quiet_NaN();
	float normalized = std::fmod(degrees, 360.0f);
	if (normalized < 0.0f) normalized += 360.0f;
	return normalized;
}

float normalizeHeadingError(float degrees) {
	if (!std::isfinite(degrees)) return std::numeric_limits<float>::quiet_NaN();
	float normalized = std::fmod(degrees + 180.0f, 360.0f);
	if (normalized < 0.0f) normalized += 360.0f;
	return normalized - 180.0f;
}
}

float Scenario::signedLongitudinalSpeed() const {
	const Vector3 forward = ENTITY::GET_ENTITY_FORWARD_VECTOR(m_ownVehicle);
	const Vector3 velocity = ENTITY::GET_ENTITY_VELOCITY(m_ownVehicle);
	return forward.x * velocity.x + forward.y * velocity.y + forward.z * velocity.z;
}

float Scenario::currentHeadingDegrees() const {
	const Vector3 forward = ENTITY::GET_ENTITY_FORWARD_VECTOR(m_ownVehicle);
	const float horizontalNormSquared = forward.x * forward.x + forward.y * forward.y;
	if (!std::isfinite(horizontalNormSquared) || horizontalNormSquared < 0.25f) {
		return std::numeric_limits<float>::quiet_NaN();
	}
	// GTA's heading convention is 0 degrees along +Y. Positive heading turns
	// toward -X (left in the local vehicle frame).
	return normalizeHeading360(
		std::atan2(-forward.x, forward.y) * 180.0f / 3.14159265358979323846f);
}

float Scenario::manualControlDisplacement() const {
	const Vector3 position = ENTITY::GET_ENTITY_COORDS(m_ownVehicle, TRUE);
	return GAMEPLAY::GET_DISTANCE_BETWEEN_COORDS(
		manualControlOrigin.x, manualControlOrigin.y, manualControlOrigin.z,
		position.x, position.y, position.z, TRUE);
}

void Scenario::engageManualSafetyClamp(const char* reason) {
	if (manualSafetyClamped) return;
	if (_drivingMode == -3 && m_ownVehicle != 0) {
		VEHICLE::SET_VEHICLE_STEER_BIAS(m_ownVehicle, 0.0f);
	}
	manualSafetyClamped = true;
	manualControlActive = false;
	manualClampReason = reason;
	manualControllerState = "clamped";
	manualStopReason = reason;
	currentThrottle = 0.0f;
	currentBrake = 0.0f;
	currentSteering = 0.0f;

	std::ostringstream detail;
	const Vector3 position = ENTITY::GET_ENTITY_COORDS(m_ownVehicle, TRUE);
	detail << "reason=" << manualClampReason
		<< ",origin_x=" << manualControlOrigin.x
		<< ",origin_y=" << manualControlOrigin.y
		<< ",origin_z=" << manualControlOrigin.z
		<< ",position_x=" << position.x
		<< ",position_y=" << position.y
		<< ",position_z=" << position.z
		<< ",speed_mps=" << ENTITY::GET_ENTITY_SPEED(m_ownVehicle)
		<< ",signed_longitudinal_mps=" << signedLongitudinalSpeed()
		<< ",displacement_m=" << (manualControlStarted ? manualControlDisplacement() : 0.0f)
		<< ",start_heading_degrees=" << manualStartHeadingDegrees
		<< ",target_heading_degrees=" << manualTargetHeadingDegrees
		<< ",current_heading_degrees=" << manualCurrentHeadingDegrees
		<< ",heading_error_degrees=" << manualHeadingErrorDegrees
		<< ",throttle_command=" << currentThrottle
		<< ",steering_command=" << currentSteering
		<< ",controller_state=" << manualControllerState
		<< ",peak_speed_mps=" << manualControlPeakSpeed
		<< ",peak_forward_mps=" << manualControlPeakForwardSpeed
		<< ",injection_calls=" << manualControlInjectionCalls
		<< ",injection_accepted=" << manualControlInjectionAccepted
		<< ",injection_rejected=" << manualControlInjectionRejected
		<< ",max_control_readback=" << manualControlMaxControlReadback
		<< ",steering_injection_calls=" << manualSteeringInjectionCalls
		<< ",steering_injection_accepted=" << manualSteeringInjectionAccepted
		<< ",steering_injection_rejected=" << manualSteeringInjectionRejected
		<< ",max_abs_steering_bias_command=" << manualSteeringMaxAbsBiasCommand
		<< ",player_control_on=" << PLAYER::IS_PLAYER_CONTROL_ON(player)
		<< ",is_driver=" << (VEHICLE::GET_PED_IN_VEHICLE_SEAT(m_ownVehicle, -1) == ped)
		<< ",engine_on=" << VEHICLE::_IS_VEHICLE_ENGINE_ON(m_ownVehicle)
		<< ",driveable=" << VEHICLE::IS_VEHICLE_DRIVEABLE(m_ownVehicle, FALSE);
	deepgtav_diag::write("manual_control.safety_clamp", "engaged", detail.str());
}

void Scenario::parseScenarioConfig(const Value& sc, bool setDefaults) {
	const Value& location = sc["location"];
	const Value& time = sc["time"];
	const Value& weather = sc["weather"];
	const Value& vehicle = sc["vehicle"];
	const Value& drivingMode = sc["drivingMode"];

	if (location.IsArray()) {
		if (!location[0].IsNull()) x = location[0].GetFloat();
		else if (setDefaults) x = 5000 * ((float)rand() / RAND_MAX) - 2500;

		if (!location[1].IsNull()) y = location[1].GetFloat(); 
		else if (setDefaults) y = 8000 * ((float)rand() / RAND_MAX) - 2000;

        if (!location[2].IsNull()) z = location[2].GetFloat();
        else if (setDefaults) z = 0;

        if (!location[3].IsNull()) {
            log("Location 2 is not null");
            startHeading = location[3].GetFloat();
        }
        else if (setDefaults) {
            log("Location 3 is NULL");
            startHeading = 0;
        }
	}
	else if (setDefaults) {
		x = 5000 * ((float)rand() / RAND_MAX) - 2500;
		y = 8000 * ((float)rand() / RAND_MAX) - 2000;
	}

	if (time.IsArray()) {
		if (!time[0].IsNull()) hour = time[0].GetInt();
		else if (setDefaults) hour = rand() % 24;

		if (!time[1].IsNull()) minute = time[1].GetInt();
		else if (setDefaults) minute = rand() % 60;
	}
	else if (setDefaults) {
        hour = 16;//TODO Do we want random times? rand() % 24;
		minute = rand() % 60;
	}

	if (!weather.IsNull()) _weather = weather.GetString();
    //TODO: Do we want other weather?
    else if (setDefaults) _weather = "CLEAR";// weatherList[rand() % 14];

	if (!vehicle.IsNull()) _vehicle = vehicle.GetString();
    else if (setDefaults) _vehicle = "ingot";// vehicleList[rand() % 3];

	if (drivingMode.IsArray()) {
		if (!drivingMode[0].IsNull()) _drivingMode = drivingMode[0].GetInt();
		else if (setDefaults)  _drivingMode = rand() % 4294967296;
		if (drivingMode[1].IsNull()) _setSpeed = drivingMode[1].GetFloat(); 
		else if (setDefaults) _setSpeed = 1.0*(rand() % 10) + 10;
	}
	else if (setDefaults) {
		_drivingMode = -1;
	}
	if (!sc["spawnedEntitiesDespawnSeconds"].IsNull()) {
		spawnedEntitiesDespawnSeconds = sc["spawnedEntitiesDespawnSeconds"].GetDouble();
	}
	else if (setDefaults) {
		spawnedEntitiesDespawnSeconds = 60;
	}


}

void Scenario::parseDatasetConfig(const Value& dc, bool setDefaults) {
	if (!dc["rate"].IsNull()) rate = dc["rate"].GetFloat();
	else if (setDefaults) rate = _RATE_;

	if (!dc["frame"].IsNull()) {
		if (!dc["frame"][0].IsNull()) s_camParams.width = dc["frame"][0].GetInt();
		else if (setDefaults) s_camParams.width = _DEFAULT_CAMERA_WIDTH_;

		if (!dc["frame"][1].IsNull()) s_camParams.height = dc["frame"][1].GetInt();
		else if (setDefaults) s_camParams.height = _DEFAULT_CAMERA_HEIGHT_;
	}
	else if (setDefaults) {
		s_camParams.width = _DEFAULT_CAMERA_WIDTH_;
		s_camParams.height = _DEFAULT_CAMERA_HEIGHT_;
	}

    //Need to reset camera params when dataset config is received
    s_camParams.init = false;


    if (!dc["offscreen"].IsNull()) offscreen = dc["offscreen"].GetBool();
    else if (setDefaults) offscreen = _OFFSCREEN_;
    if (!dc["showBoxes"].IsNull()) showBoxes = dc["showBoxes"].GetBool();
    else if (setDefaults) showBoxes = _SHOWBOXES_;
    if (!dc["stationaryScene"].IsNull()) stationaryScene = dc["stationaryScene"].GetBool();
    else if (setDefaults) stationaryScene = _STATIONARY_SCENE_;
    if (!dc["collectTracking"].IsNull()) collectTracking = dc["collectTracking"].GetBool();
    else if (setDefaults) collectTracking = _COLLECT_TRACKING_;

	
    if (stationaryScene || TRUPERCEPT_SCENARIO) {
        vehiclesToCreate.clear();
        log("About to get vehicles");
        if (!dc["vehiclesToCreate"].IsNull()) {
            log("Vehicles non-null");
            const rapidjson::Value& jsonVehicles = dc["vehiclesToCreate"];
            for (rapidjson::SizeType i = 0; i < jsonVehicles.Size(); i++) {
                log("At least one");
                bool noHit = false;
                VehicleToCreate vehicleToCreate;
                const rapidjson::Value& jVeh = jsonVehicles[i];

                if (!jVeh[0].IsNull()) vehicleToCreate.model = jVeh[0].GetString();
                if (!jVeh[1].IsNull()) vehicleToCreate.forward = jVeh[1].GetFloat();
                if (!jVeh[2].IsNull()) vehicleToCreate.right = jVeh[2].GetFloat();
                if (!jVeh[3].IsNull()) vehicleToCreate.heading = jVeh[3].GetFloat();
                if (!jVeh[4].IsNull()) vehicleToCreate.color = jVeh[4].GetInt();
                if (!jVeh[5].IsNull()) vehicleToCreate.color2 = jVeh[5].GetInt();
                else noHit = true;

                if (!noHit) {
                    log("Pushing back vehicle");
                    vehiclesToCreate.push_back(vehicleToCreate);
                }
            }
        }
        pedsToCreate.clear();
        log("About to get ped");
        if (!dc["pedsToCreate"].IsNull()) {
            log("ped non-null");
            const rapidjson::Value& jsonPeds = dc["pedsToCreate"];
            for (rapidjson::SizeType i = 0; i < jsonPeds.Size(); i++) {
                log("At least one");
                bool noHit = false;
                PedToCreate pedToCreate;
                const rapidjson::Value& jPed = jsonPeds[i];

                if (!jPed[0].IsNull()) pedToCreate.model = jPed[0].GetInt();
                if (!jPed[1].IsNull()) pedToCreate.forward = jPed[1].GetFloat();
                if (!jPed[2].IsNull()) pedToCreate.right = jPed[2].GetFloat();
                if (!jPed[3].IsNull()) pedToCreate.heading = jPed[3].GetFloat();
                else noHit = true;

                if (!noHit) {
                    log("Pushing back ped");
                    pedsToCreate.push_back(pedToCreate);
                }
            }
        }
        vehicles_created = false;
    }


	exporter.parseDatasetConfig(dc, setDefaults);
	//exporter.camera = &camera;
	//exporter.cameraPositionOffset = &cameraPositionOffset;
	//exporter.cameraRotationOffset = &cameraRotationOffset;
	exporter.m_ownVehicle = &m_ownVehicle;
	exporter.manualControlThrottleCommand = &currentThrottle;
	exporter.manualControlTargetSpeed = &manualTargetSpeed;
	exporter.manualControlThrottleCap = &manualThrottleCap;
	exporter.manualControlSteeringCommand = &currentSteering;
	exporter.manualControlSteeringCap = &manualSteeringCap;
	exporter.manualControlStartHeadingDegrees = &manualStartHeadingDegrees;
	exporter.manualControlTargetHeadingDegrees = &manualTargetHeadingDegrees;
	exporter.manualControlCurrentHeadingDegrees = &manualCurrentHeadingDegrees;
	exporter.manualControlHeadingErrorDegrees = &manualHeadingErrorDegrees;
	exporter.manualControlDisplacementMeters = &manualControlDisplacementMeters;
	exporter.manualControlHeadingTargetReached = &manualHeadingTargetReached;
	exporter.manualControlState = &manualControllerState;
	exporter.manualControlStopReason = &manualStopReason;
	exporter.manualControlActive = &manualControlActive;
	exporter.manualControlSafetyClamped = &manualSafetyClamped;
	exporter.manualControlThrottleInjectionCalls = &manualControlInjectionCalls;
	exporter.manualControlThrottleInjectionAccepted = &manualControlInjectionAccepted;
	exporter.manualControlThrottleInjectionRejected = &manualControlInjectionRejected;
	exporter.manualControlSteeringInjectionCalls = &manualSteeringInjectionCalls;
	exporter.manualControlSteeringInjectionAccepted = &manualSteeringInjectionAccepted;
	exporter.manualControlSteeringInjectionRejected = &manualSteeringInjectionRejected;
	//exporter.instance_index = &instance_index;
}

void Scenario::buildScenario() {
	Vector3 pos;
	Hash vehicleHash;
	float heading;

    if (!stationaryScene) {
        GAMEPLAY::SET_RANDOM_SEED(std::time(NULL));
        while (!PATHFIND::_0xF7B79A50B905A30D(-8192.0f, 8192.0f, -8192.0f, 8192.0f)) WAIT(0);
        PATHFIND::GET_CLOSEST_VEHICLE_NODE_WITH_HEADING(x, y, 0, &pos, &heading, 0, 0, 0);
    }

	ENTITY::DELETE_ENTITY(&m_ownVehicle);
	vehicleHash = GAMEPLAY::GET_HASH_KEY((char*)_vehicle);
	STREAMING::REQUEST_MODEL(vehicleHash);
	while (!STREAMING::HAS_MODEL_LOADED(vehicleHash)) WAIT(0);
    if (stationaryScene) {
        pos.x = x;
        pos.y = y;
        pos.z = z;
        heading = startHeading;
        std::ostringstream oss;
        oss << "Start heading: " << startHeading;
        std::string str = oss.str();
        log(str);
        vehicles_created = false;
    }
	m_ownVehicle = VEHICLE::CREATE_VEHICLE(vehicleHash, pos.x, pos.y, pos.z, heading, FALSE, FALSE);
	VEHICLE::SET_VEHICLE_ON_GROUND_PROPERLY(m_ownVehicle);

	while (!ENTITY::DOES_ENTITY_EXIST(ped)) {
		ped = PLAYER::PLAYER_PED_ID();
        WAIT(0);
	}

	player = PLAYER::PLAYER_ID();
	PLAYER::START_PLAYER_TELEPORT(player, pos.x, pos.y, pos.z, heading, 0, 0, 0);
	while (PLAYER::IS_PLAYER_TELEPORT_ACTIVE()) WAIT(0);

	PED::SET_PED_INTO_VEHICLE(ped, m_ownVehicle, -1);
	STREAMING::SET_MODEL_AS_NO_LONGER_NEEDED(vehicleHash);
	if (_drivingMode < 0) {
		// Pre-arm the freshly spawned manual-control vehicle. The bounded
		// pulse should measure drivetrain response, not engine-start latency.
		VEHICLE::SET_VEHICLE_UNDRIVEABLE(m_ownVehicle, FALSE);
		VEHICLE::SET_VEHICLE_ENGINE_ON(m_ownVehicle, TRUE, TRUE, FALSE);
		deepgtav_diag::write(
			"manual_control.vehicle",
			"prearmed",
			"engine_on=" + std::to_string(VEHICLE::_IS_VEHICLE_ENGINE_ON(m_ownVehicle)) +
			";driveable=" + std::to_string(VEHICLE::IS_VEHICLE_DRIVEABLE(m_ownVehicle, FALSE)));
	}

	TIME::SET_CLOCK_TIME(hour, minute, 0);

	GAMEPLAY::SET_WEATHER_TYPE_NOW_PERSIST((char*)_weather);

	exporter.initialize();

    if (stationaryScene) {
        _setSpeed = 0;
    }

    CAM::RENDER_SCRIPT_CAMS(TRUE, FALSE, 0, TRUE, TRUE);

	AI::CLEAR_PED_TASKS(ped);
	if (_drivingMode >= 0 && !stationaryScene) {
		AI::TASK_VEHICLE_DRIVE_WANDER(ped, m_ownVehicle, _setSpeed, _drivingMode);
    }


}


// TODO Scenario::start and Scenario::config are very similar!
void Scenario::start(const Value& sc, const Value& dc) {
	if (running) return;

	running = true;
	//Parse options
	srand(std::time(NULL));
	parseScenarioConfig(sc, true);
	parseDatasetConfig(dc, true);
	currentThrottle = 0.0f;
	currentBrake = 0.0f;
	currentSteering = 0.0f;
	hasReceivedManualCommand = false;
	manualCommandWatchdogEngaged = false;
	manualControlStarted = false;
	manualControlActive = false;
	manualControlConsumed = false;
	manualSafetyClamped = false;
	manualClampReason = "none";
	manualTargetSpeed = 0.0f;
	manualThrottleCap = 0.0f;
	manualSteeringCap = 0.0f;
	manualStartHeadingDegrees = 0.0f;
	manualTargetHeadingDegrees = 0.0f;
	manualCurrentHeadingDegrees = 0.0f;
	manualHeadingErrorDegrees = 0.0f;
	manualControlDisplacementMeters = 0.0f;
	manualHeadingTargetReached = false;
	manualControllerState = "waiting_for_arm";
	manualStopReason = "none";
	manualControlInjectionCalls = 0;
	manualControlInjectionAccepted = 0;
	manualControlInjectionRejected = 0;
	manualControlMaxControlReadback = 0.0f;
	manualSteeringInjectionCalls = 0;
	manualSteeringInjectionAccepted = 0;
	manualSteeringInjectionRejected = 0;
	manualSteeringMaxAbsBiasCommand = 0.0f;
	manualControlPeakSpeed = 0.0f;
	manualControlPeakForwardSpeed = 0.0f;
	manualControlCoastLogged = false;
	lastManualCommand = std::chrono::steady_clock::now();

	//Build scenario
	buildScenario();

	running = true;
	lastSafetyCheck = std::clock();
}

void Scenario::config(const Value& sc, const Value& dc) {
	if (!running) return;

	//Parse options
	srand(std::time(NULL));
	parseScenarioConfig(sc, false);
	parseDatasetConfig(dc, false);

	//Build scenario
	buildScenario();

	lastSafetyCheck = std::clock();
}

void Scenario::run() {
	if (running) {

		std::clock_t now = std::clock();

        if (SAME_TIME_OF_DAY) {
            TIME::SET_CLOCK_TIME(hour, minute, 0);
        }

		if (_drivingMode < 0) {
			const std::chrono::steady_clock::time_point commandNow = std::chrono::steady_clock::now();
			const double commandAgeSeconds = std::chrono::duration<double>(commandNow - lastManualCommand).count();
			const bool visualDemoProfile = _drivingMode == -2;
			const bool headingControlProfile = _drivingMode == -3;
			const double controlSeconds = headingControlProfile
				? MANUAL_HEADING_CONTROL_SECONDS
				: (visualDemoProfile ? MANUAL_DEMO_CONTROL_SECONDS : MANUAL_CONTROL_SECONDS);
			const double coastSeconds = headingControlProfile
				? 0.0
				: (visualDemoProfile ? MANUAL_DEMO_COAST_SECONDS : MANUAL_COAST_SECONDS);
			const float targetSpeed = visualDemoProfile ? MANUAL_DEMO_TARGET_SPEED_MPS : MANUAL_TARGET_SPEED_MPS;
			const float hardSpeedLimit = visualDemoProfile ? MANUAL_DEMO_HARD_SPEED_LIMIT_MPS : MANUAL_HARD_SPEED_LIMIT_MPS;
			const float hardDisplacementLimit = headingControlProfile
				? MANUAL_HEADING_HARD_DISPLACEMENT_LIMIT_M
				: (visualDemoProfile ? MANUAL_DEMO_HARD_DISPLACEMENT_LIMIT_M : MANUAL_HARD_DISPLACEMENT_LIMIT_M);
			// The one-shot Python message only arms the bounded native controller.
			// Once armed, its own time/speed/distance limits remain authoritative
			// even if the client disappears.
			const bool commandStale = !manualControlStarted &&
				(!hasReceivedManualCommand || commandAgeSeconds > MANUAL_COMMAND_TIMEOUT_SECONDS);

			if (manualSafetyClamped) {
				currentThrottle = 0.0f;
				currentBrake = 0.0f;
				currentSteering = 0.0f;
				VEHICLE::SET_VEHICLE_FORWARD_SPEED(m_ownVehicle, 0.0f);
				VEHICLE::SET_VEHICLE_HANDBRAKE(m_ownVehicle, TRUE);
				return;
			}

			if (commandStale) {
				currentThrottle = 0.0f;
				// INPUT_VEH_BRAKE (72) becomes reverse drive at a standstill.
				// A stale-command watchdog must therefore release both pedals;
				// treating full "brake" as fail-safe can accelerate backwards.
				currentBrake = 0.0f;
				currentSteering = 0.0f;
				if (!manualCommandWatchdogEngaged) {
					std::ostringstream detail;
					detail << "age_seconds=" << commandAgeSeconds;
					deepgtav_diag::write("manual_control.watchdog", "engaged", detail.str());
					manualCommandWatchdogEngaged = true;
				}
			}
			else if (manualCommandWatchdogEngaged) {
				deepgtav_diag::write("manual_control.watchdog", "recovered");
				manualCommandWatchdogEngaged = false;
			}

			if (currentThrottle > 0.0f && !manualControlStarted) {
				const float speed = ENTITY::GET_ENTITY_SPEED(m_ownVehicle);
				const float signedSpeed = signedLongitudinalSpeed();
				if (manualControlConsumed) {
					currentThrottle = 0.0f;
					deepgtav_diag::write("manual_control.closed_loop", "rejected", "reason=one_controller_per_scenario_limit");
				}
				else if (speed > MANUAL_INITIAL_SPEED_LIMIT_MPS || std::fabs(signedSpeed) > MANUAL_INITIAL_SPEED_LIMIT_MPS) {
					engageManualSafetyClamp("vehicle_not_stationary");
				}
				else {
					const float initialHeading = headingControlProfile ? currentHeadingDegrees() : 0.0f;
					if (headingControlProfile && !std::isfinite(initialHeading)) {
						engageManualSafetyClamp("invalid_initial_heading");
						return;
					}
					const BOOL engineWasOn = VEHICLE::_IS_VEHICLE_ENGINE_ON(m_ownVehicle);
					manualThrottleCap = currentThrottle;
					manualSteeringCap = headingControlProfile ? std::fabs(currentSteering) : 0.0f;
					manualTargetSpeed = targetSpeed;
					manualStartHeadingDegrees = initialHeading;
					manualTargetHeadingDegrees = headingControlProfile
						? normalizeHeading360(initialHeading + MANUAL_HEADING_DELTA_DEGREES)
						: 0.0f;
					manualCurrentHeadingDegrees = initialHeading;
					manualHeadingErrorDegrees = headingControlProfile
						? normalizeHeadingError(manualTargetHeadingDegrees - initialHeading)
						: 0.0f;
					manualControllerState = "active";
					manualControlStarted = true;
					manualControlActive = true;
					manualControlConsumed = true;
					manualControlStartedAt = commandNow;
					manualControlOrigin = ENTITY::GET_ENTITY_COORDS(m_ownVehicle, TRUE);
					VEHICLE::SET_VEHICLE_UNDRIVEABLE(m_ownVehicle, FALSE);
					VEHICLE::SET_VEHICLE_ENGINE_ON(m_ownVehicle, TRUE, TRUE, FALSE);
					VEHICLE::SET_VEHICLE_HANDBRAKE(m_ownVehicle, FALSE);
					std::ostringstream detail;
					detail << "profile=" << (headingControlProfile ? "bounded_heading" : (visualDemoProfile ? "visual_demo" : "validation"))
						<< ",target_speed_mps=" << manualTargetSpeed
						<< ",throttle_cap=" << manualThrottleCap
						<< ",steering_cap=" << manualSteeringCap
						<< ",start_heading_degrees=" << manualStartHeadingDegrees
						<< ",target_heading_degrees=" << manualTargetHeadingDegrees
						<< ",initial_heading_error_degrees=" << manualHeadingErrorDegrees
						<< ",heading_tolerance_degrees=" << MANUAL_HEADING_TOLERANCE_DEGREES
						<< ",heading_max_error_degrees=" << MANUAL_HEADING_MAX_ERROR_DEGREES
						<< ",throttle_feedforward=" << MANUAL_THROTTLE_FEEDFORWARD
						<< ",throttle_proportional_gain=" << MANUAL_THROTTLE_PROPORTIONAL_GAIN
						<< ",control_seconds=" << controlSeconds
						<< ",coast_seconds=" << coastSeconds
						<< ",hard_speed_limit_mps=" << hardSpeedLimit
						<< ",hard_displacement_limit_m=" << hardDisplacementLimit
						<< ",player_ped=" << PLAYER::PLAYER_PED_ID()
						<< ",stored_ped=" << ped
						<< ",driver_ped=" << VEHICLE::GET_PED_IN_VEHICLE_SEAT(m_ownVehicle, -1)
						<< ",player_control_on=" << PLAYER::IS_PLAYER_CONTROL_ON(player)
						<< ",engine_was_on=" << engineWasOn
						<< ",engine_on=" << VEHICLE::_IS_VEHICLE_ENGINE_ON(m_ownVehicle)
						<< ",driveable=" << VEHICLE::IS_VEHICLE_DRIVEABLE(m_ownVehicle, FALSE);
					deepgtav_diag::write("manual_control.closed_loop", "started", detail.str());
				}
			}

			if (manualControlStarted && !manualSafetyClamped) {
				const double controlAgeSeconds = std::chrono::duration<double>(commandNow - manualControlStartedAt).count();
				const float speed = ENTITY::GET_ENTITY_SPEED(m_ownVehicle);
				const float signedSpeed = signedLongitudinalSpeed();
				const float displacement = manualControlDisplacement();
				manualControlDisplacementMeters = displacement;
				manualControlPeakSpeed = std::max(manualControlPeakSpeed, speed);
				manualControlPeakForwardSpeed = std::max(manualControlPeakForwardSpeed, signedSpeed);
				if (speed >= hardSpeedLimit) engageManualSafetyClamp("hard_speed_limit");
				else if (displacement >= hardDisplacementLimit) engageManualSafetyClamp("hard_displacement_limit");
				else if (signedSpeed <= MANUAL_UNEXPECTED_REVERSE_MPS) engageManualSafetyClamp("unexpected_reverse_motion");
				else if (headingControlProfile) {
					manualCurrentHeadingDegrees = currentHeadingDegrees();
					manualHeadingErrorDegrees = normalizeHeadingError(
						manualTargetHeadingDegrees - manualCurrentHeadingDegrees);
					if (!std::isfinite(manualCurrentHeadingDegrees) || !std::isfinite(manualHeadingErrorDegrees)) {
						engageManualSafetyClamp("invalid_heading_telemetry");
					}
					else if (std::fabs(manualHeadingErrorDegrees) > MANUAL_HEADING_MAX_ERROR_DEGREES) {
						engageManualSafetyClamp("heading_error_diverged");
					}
					else if (std::fabs(manualHeadingErrorDegrees) <= MANUAL_HEADING_TOLERANCE_DEGREES) {
						manualHeadingTargetReached = true;
						engageManualSafetyClamp("heading_tolerance_reached");
					}
					else if (controlAgeSeconds >= controlSeconds) {
						engageManualSafetyClamp("heading_control_timeout");
					}
					else {
						const float speedError = manualTargetSpeed - signedSpeed;
						currentThrottle = speedError <= 0.03f
							? 0.0f
							: clampControl(
								MANUAL_THROTTLE_FEEDFORWARD +
									MANUAL_THROTTLE_PROPORTIONAL_GAIN * speedError,
								0.0f,
								manualThrottleCap);
						// Positive heading error means the target is left. Vehicle steer bias
						// also uses positive values for left, so no sign inversion is needed.
						currentSteering = clampControl(
							MANUAL_HEADING_STEERING_GAIN * manualHeadingErrorDegrees,
							-manualSteeringCap,
							manualSteeringCap);
						const Vector3 position = ENTITY::GET_ENTITY_COORDS(m_ownVehicle, TRUE);
						std::ostringstream detail;
						detail << "origin_x=" << manualControlOrigin.x
							<< ",origin_y=" << manualControlOrigin.y
							<< ",origin_z=" << manualControlOrigin.z
							<< ",position_x=" << position.x
							<< ",position_y=" << position.y
							<< ",position_z=" << position.z
							<< ",start_heading_degrees=" << manualStartHeadingDegrees
							<< ",target_heading_degrees=" << manualTargetHeadingDegrees
							<< ",current_heading_degrees=" << manualCurrentHeadingDegrees
							<< ",heading_error_degrees=" << manualHeadingErrorDegrees
							<< ",throttle_command=" << currentThrottle
							<< ",steering_command=" << currentSteering
							<< ",signed_longitudinal_mps=" << signedSpeed
							<< ",displacement_m=" << displacement
							<< ",controller_state=" << manualControllerState
							<< ",control_age_seconds=" << controlAgeSeconds;
						deepgtav_diag::write("manual_control.heading_sample", "sample", detail.str());
					}
				}
				else if (controlAgeSeconds >= controlSeconds + coastSeconds) engageManualSafetyClamp("control_window_complete");
				else if (controlAgeSeconds >= controlSeconds) {
					currentThrottle = 0.0f;
					manualControlActive = false;
					manualControllerState = "coasting";
					if (!manualControlCoastLogged) {
						std::ostringstream detail;
						detail << "age_seconds=" << controlAgeSeconds
							<< ",peak_speed_mps=" << manualControlPeakSpeed
							<< ",peak_forward_mps=" << manualControlPeakForwardSpeed
							<< ",injection_calls=" << manualControlInjectionCalls
							<< ",injection_accepted=" << manualControlInjectionAccepted
							<< ",injection_rejected=" << manualControlInjectionRejected
							<< ",max_control_readback=" << manualControlMaxControlReadback;
						deepgtav_diag::write("manual_control.closed_loop", "coasting", detail.str());
						manualControlCoastLogged = true;
					}
				}
				else {
					const float speedError = manualTargetSpeed - signedSpeed;
					currentThrottle = speedError <= 0.03f
						? 0.0f
						: clampControl(
							MANUAL_THROTTLE_FEEDFORWARD +
								MANUAL_THROTTLE_PROPORTIONAL_GAIN * speedError,
							0.0f,
							manualThrottleCap);
				}
			}

			if (manualSafetyClamped) {
				VEHICLE::SET_VEHICLE_FORWARD_SPEED(m_ownVehicle, 0.0f);
				VEHICLE::SET_VEHICLE_HANDBRAKE(m_ownVehicle, TRUE);
				currentThrottle = 0.0f;
				currentSteering = 0.0f;
			}

			// Simulated input is next-frame-only. Inject a positive accelerator
			// value on every frame requested by the bounded feedback controller,
			// and never inject control 72 (brake/reverse).
			if (!manualSafetyClamped && currentThrottle > 0.0f) {
				const BOOL accepted = CONTROLS::_SET_CONTROL_NORMAL(0, 71, currentThrottle); //[0,1]
				const float readback = CONTROLS::GET_CONTROL_NORMAL(0, 71);
				++manualControlInjectionCalls;
				if (accepted) ++manualControlInjectionAccepted;
				else ++manualControlInjectionRejected;
				manualControlMaxControlReadback = std::max(manualControlMaxControlReadback, readback);
				if (manualControlInjectionCalls == 1) {
					std::ostringstream detail;
					detail << "set_result=" << accepted
						<< ",readback=" << readback
						<< ",player_control_on=" << PLAYER::IS_PLAYER_CONTROL_ON(player)
						<< ",is_driver=" << (VEHICLE::GET_PED_IN_VEHICLE_SEAT(m_ownVehicle, -1) == ped)
						<< ",engine_on=" << VEHICLE::_IS_VEHICLE_ENGINE_ON(m_ownVehicle)
						<< ",driveable=" << VEHICLE::IS_VEHICLE_DRIVEABLE(m_ownVehicle, FALSE);
					deepgtav_diag::write("manual_control.injection", "first_call", detail.str());
				}
			}
			if (headingControlProfile && !manualSafetyClamped && manualControlActive && currentSteering != 0.0f) {
				// SET_VEHICLE_STEER_BIAS is tick-scoped: +1 is full left, -1 full right,
				// and stopping the calls releases the lock. Completion of this void native
				// is logged separately from the GTA-truth heading response used for acceptance.
				VEHICLE::SET_VEHICLE_STEER_BIAS(m_ownVehicle, currentSteering);
				++manualSteeringInjectionCalls;
				++manualSteeringInjectionAccepted;
				manualSteeringMaxAbsBiasCommand = std::max(
					manualSteeringMaxAbsBiasCommand,
					std::fabs(currentSteering));
				if (manualSteeringInjectionCalls == 1) {
					std::ostringstream detail;
					detail << "actuator=vehicle_steer_bias"
						<< ",bias_command=" << currentSteering
						<< ",heading_error_degrees=" << manualHeadingErrorDegrees;
					deepgtav_diag::write("manual_control.steering_bias", "first_call", detail.str());
				}
			}
		}
		
		float delay = ((float)(now - lastSafetyCheck)) / CLOCKS_PER_SEC;
		if (delay > 10) {
            //Need to delay first camera parameters being set so native functions return correct values
            if (!s_camParams.firstInit) {
                s_camParams.init = false;
                exporter.setCamParams();
                s_camParams.firstInit = true;
            }

			lastSafetyCheck = std::clock();
			//Avoid bad things such as getting killed by the police, robbed, dying in car accidents or other horrible stuff
			PLAYER::SET_EVERYONE_IGNORE_PLAYER(player, TRUE);
			PLAYER::SET_POLICE_IGNORE_PLAYER(player, TRUE);
			PLAYER::CLEAR_PLAYER_WANTED_LEVEL(player); // Never wanted

			// Put on seat belt
			PED::SET_PED_CONFIG_FLAG(ped, 32, FALSE);

			// Invincible vehicle
			VEHICLE::SET_VEHICLE_TYRES_CAN_BURST(m_ownVehicle, FALSE);
			VEHICLE::SET_VEHICLE_WHEELS_CAN_BREAK(m_ownVehicle, FALSE);
			VEHICLE::SET_VEHICLE_HAS_STRONG_AXLES(m_ownVehicle, TRUE);

			VEHICLE::SET_VEHICLE_CAN_BE_VISIBLY_DAMAGED(m_ownVehicle, FALSE);
			ENTITY::SET_ENTITY_INVINCIBLE(m_ownVehicle, TRUE);
			ENTITY::SET_ENTITY_PROOFS(m_ownVehicle, 1, 1, 1, 1, 1, 1, 1, 1);

			// Player invincible
			PLAYER::SET_PLAYER_INVINCIBLE(player, TRUE);

			// Driving characteristics
			PED::SET_DRIVER_AGGRESSIVENESS(ped, 0.0);
			PED::SET_DRIVER_ABILITY(ped, 100.0);
		}

		despawnSpawnedObjectsAfterTime();

	}
	// ScriptMain owns the single per-frame yield. A second yield here leaves
	// every other game frame without the next-frame-only simulated input.
}

void Scenario::stop() {
	if (!running) return;
	running = false;
	CAM::DESTROY_ALL_CAMS(TRUE);
	CAM::RENDER_SCRIPT_CAMS(FALSE, TRUE, 500, FALSE, FALSE);
	AI::CLEAR_PED_TASKS(ped);
	currentThrottle = 0.0f;
	currentBrake = 0.0f;
	currentSteering = 0.0f;
	hasReceivedManualCommand = false;
	manualControlActive = false;
	VEHICLE::SET_VEHICLE_HANDBRAKE(m_ownVehicle, FALSE);
}

void Scenario::setCommands(float throttle, float brake, float steering) {
	const float requestedThrottle = clampControl(throttle, 0.0f, MANUAL_MAX_THROTTLE);
	const float requestedBrake = clampControl(brake, 0.0f, 1.0f);
	const float requestedSteering = clampControl(steering, -1.0f, 1.0f);
	const bool headingControlProfile = _drivingMode == -3;
	if (manualControlConsumed && (requestedThrottle > 0.0f || requestedSteering != 0.0f)) {
		currentThrottle = 0.0f;
		currentSteering = 0.0f;
		deepgtav_diag::write("manual_control.closed_loop", "rejected", "reason=one_controller_per_scenario_limit");
		return;
	}
	if (requestedBrake > 0.0f) {
		engageManualSafetyClamp("control_72_rejected");
	}
	else if (!headingControlProfile && requestedSteering != 0.0f) {
		engageManualSafetyClamp("steering_rejected");
	}
	else if (headingControlProfile && requestedSteering <= 0.001f) {
		engageManualSafetyClamp("heading_steering_arm_invalid");
	}
	currentThrottle = (!manualSafetyClamped && !manualControlConsumed) ? requestedThrottle : 0.0f;
	currentBrake = 0.0f;
	currentSteering = (!manualSafetyClamped && !manualControlConsumed && headingControlProfile)
		? clampControl(requestedSteering, 0.0f, MANUAL_HEADING_MAX_STEERING)
		: 0.0f;
	lastManualCommand = std::chrono::steady_clock::now();
	hasReceivedManualCommand = true;

	std::ostringstream detail;
	detail << "requested_throttle=" << requestedThrottle
		<< ",requested_brake=" << requestedBrake
		<< ",requested_steering=" << requestedSteering
		<< ",accepted_throttle_cap=" << currentThrottle
		<< ",accepted_steering_cap=" << currentSteering
		<< ",profile=" << (headingControlProfile ? "bounded_heading" : "longitudinal")
		<< ",safety_clamped=" << manualSafetyClamped;
	deepgtav_diag::write("manual_control.command", "received", detail.str());
}

StringBuffer Scenario::generateMessage() {
	return exporter.generateMessage();
}



//TODO remove
void Scenario::setRecording_active(bool x) {
	exporter.setRecording_active(x);
}

void Scenario::goToLocation(float x, float y, float z, float speed) {
	Hash vehicleHash;
	vehicleHash = GAMEPLAY::GET_HASH_KEY((char*)_vehicle);

	AI::CLEAR_PED_TASKS(ped);
	AI::TASK_VEHICLE_DRIVE_TO_COORD(ped, m_ownVehicle, x, y, z, speed, Any(1.f), vehicleHash, _drivingMode, 2.f, true);
}

void Scenario::teleportToLocation(float x, float y, float z) {
	//Hash vehicleHash;
	//float heading;

	//ENTITY::DELETE_ENTITY(&m_ownVehicle);
	//vehicleHash = GAMEPLAY::GET_HASH_KEY((char*)_vehicle);
	//STREAMING::REQUEST_MODEL(vehicleHash);

	//m_ownVehicle = VEHICLE::CREATE_VEHICLE(vehicleHash, x, y, z, heading, FALSE, FALSE);
	////VEHICLE::SET_VEHICLE_ON_GROUND_PROPERLY(m_ownVehicle);

	//while (!ENTITY::DOES_ENTITY_EXIST(ped)) {
	//	ped = PLAYER::PLAYER_PED_ID();
	//	WAIT(0);
	//}

	//player = PLAYER::PLAYER_ID();


	//PLAYER::START_PLAYER_TELEPORT(player, x, y, z, heading, 0, 0, 0);
	//while (PLAYER::IS_PLAYER_TELEPORT_ACTIVE()) WAIT(0);

	//PED::SET_PED_INTO_VEHICLE(ped, m_ownVehicle, -1);
	//STREAMING::SET_MODEL_AS_NO_LONGER_NEEDED(vehicleHash);


	//ENTITY::SET_ENTITY_COORDS(m_ownVehicle, x, y, z, 0, 0, 1);
	ENTITY::SET_ENTITY_COORDS_NO_OFFSET(m_ownVehicle, x, y, z, 0, 0, 1);
	ENTITY::SET_ENTITY_HAS_GRAVITY(m_ownVehicle, false);

	bool isStrong = true;
	int forceFlags = 0u;
	if (isStrong) forceFlags |= (1u << 0);
	//Set first bit	
	//LAST BOOL HAS TO BE FALSE (SCRIPT STOPS RUNNING)
	bool isDirRel = false;
	bool isMassRel = false;
	ENTITY::APPLY_FORCE_TO_ENTITY_CENTER_OF_MASS(m_ownVehicle, forceFlags, 0, 0, 5000, FALSE, isDirRel, isMassRel, FALSE);
	//ENTITY::APPLY_FORCE_TO_ENTITY_CENTER_OF_MASS(m_ownVehicle, 0, 0, 0, 50, false, BOOL p6, BOOL p7, BOOL p8);
	//ENTITY::APPLY_FORCE_TO_ENTITY(Entity entity, int forceType, float x, float y, float z, float xRot, float yRot, float zRot, int p8, BOOL isRel, BOOL ignoreUpVec, BOOL p11, BOOL p12, BOOL p13);

	// TODO try to set vehicle controls (e.g. rotors half speed at start

	//SIMULATE_PLAYER_INPUT_GAIT(Player player, float amount, int gaitType, float speed, BOOL p4, BOOL p5) { invoke<Void>(0x477D5D63E63ECA5D, player, amount, gaitType, speed, p4, p5); } // 0x477D5D63E63ECA5D 0x0D77CC34
	//static void RESET_PLAYER_INPUT_GAIT(Player player)

}

void Scenario::setCameraPositionAndRotation(float x, float y, float z, float rot_x, float rot_y, float rot_z) {
	exporter.setCameraPositionAndRotation(x, y, z, rot_x, rot_y, rot_z);
}


void Scenario::createVehicle(const char* model, float relativeForward, float relativeRight, float heading, int color, int color2, bool placeOnGround, bool withLifeJacketPed) {
	log("Scenario::CreateVehicle");

	Vector3 currentForwardVector, currentRightVector, currentUpVector, currentPos;
	ENTITY::GET_ENTITY_MATRIX(m_ownVehicle, &currentForwardVector, &currentRightVector, &currentUpVector, &currentPos);

	Hash vehicleHash = GAMEPLAY::GET_HASH_KEY(const_cast<char*>(model));

	Vector3 pos;
	pos.x = currentPos.x + currentForwardVector.x * relativeForward + currentRightVector.x * relativeRight;
	pos.y = currentPos.y + currentForwardVector.y * relativeForward + currentRightVector.y * relativeRight;
	pos.z = currentPos.z + currentForwardVector.z * relativeForward + currentRightVector.z * relativeRight;

	if (placeOnGround) {
		float groundZ;
		GAMEPLAY::GET_GROUND_Z_FOR_3D_COORD(pos.x, pos.y, pos.z, &groundZ, false);
		float waterZ;
		WATER::GET_WATER_HEIGHT(pos.x, pos.y, pos.z, &waterZ);
		float heightZ = std::max(groundZ, waterZ);
		pos.z = heightZ;
	}


	STREAMING::REQUEST_MODEL(vehicleHash);
	while (!STREAMING::HAS_MODEL_LOADED(vehicleHash)) WAIT(0);
	Vehicle tempV = VEHICLE::CREATE_VEHICLE(vehicleHash, pos.x, pos.y, pos.z, heading, FALSE, FALSE);
	if (color != -1) {
		VEHICLE::SET_VEHICLE_COLOURS(tempV, color, color2);
	}

	if (placeOnGround) {
		VEHICLE::SET_VEHICLE_ON_GROUND_PROPERLY(tempV);
	}

	Ped tempPed;
	if (withLifeJacketPed) {
		Hash modelHash = 0x0b4a6862;
		STREAMING::REQUEST_MODEL(modelHash);
		while (!STREAMING::HAS_MODEL_LOADED(modelHash)) WAIT(0);
		tempPed = PED::CREATE_PED(4, modelHash, pos.x, pos.y, pos.z, heading, FALSE, FALSE);
		PED::SET_PED_COMPONENT_VARIATION(tempPed, 9, 1, 0, 2);
	}
	else {
		tempPed = PED::CREATE_RANDOM_PED(pos.x, pos.y, pos.z);
	}
	PED::SET_PED_INTO_VEHICLE(tempPed, tempV, -1);

	WAIT(0);
	AI::TASK_VEHICLE_DRIVE_WANDER(tempPed, tempV, 2.0f, 16777216);

	SpawnedPed sp;
	sp.ped = tempPed;
	sp.spawntime = time(NULL);
	spawnedPeds.push_back(sp);

	SpawnedVehicle sv;
	sv.vehicle = tempV;
	sv.spawntime = time(NULL);
	spawnedVehicles.push_back(sv);


}

void Scenario::createPed(const char* model, float relativeForward, float relativeRight, float relativeUp, float heading, bool placeOnGround, const char* animDict, const char* animName) {
	log("Scenario::createPed");
	std::string s = model;
	unsigned int modelInt;
	std::stringstream ss;
	ss << std::hex << model;
	ss >> modelInt;
	Hash modelHash = (Hash)modelInt;

	Vector3 currentForwardVector, currentRightVector, currentUpVector, currentPos;
	ENTITY::GET_ENTITY_MATRIX(m_ownVehicle, &currentForwardVector, &currentRightVector, &currentUpVector, &currentPos);

    Vector3 pos;
    pos.x = currentPos.x + currentForwardVector.x * relativeForward + currentRightVector.x * relativeRight + currentUpVector.x * relativeUp;
    pos.y = currentPos.y + currentForwardVector.y * relativeForward + currentRightVector.y * relativeRight + currentUpVector.y * relativeUp;
    pos.z = currentPos.z + currentForwardVector.z * relativeForward + currentRightVector.z * relativeRight + currentUpVector.z * relativeUp;

	if (placeOnGround) {
		float groundZ;
		GAMEPLAY::GET_GROUND_Z_FOR_3D_COORD(pos.x, pos.y, pos.z, &groundZ, false);
		float waterZ;
		WATER::GET_WATER_HEIGHT(pos.x, pos.y, pos.z, &waterZ);
		float heightZ = std::max(groundZ, waterZ);

		pos.z = heightZ-0.5;
	}

	STREAMING::REQUEST_MODEL(modelHash);
	while (!STREAMING::HAS_MODEL_LOADED(modelHash)) WAIT(0);
	Ped tempPed = PED::CREATE_PED(4, modelHash, pos.x, pos.y, pos.z, heading, FALSE, FALSE);
	if (placeOnGround) {
		OBJECT::PLACE_OBJECT_ON_GROUND_PROPERLY(tempPed);
	}
	
	// This is a dirty fix, to only spawn lifeguards with LifeJackets
	if (modelHash == 0x0b4a6862) {
		PED::SET_PED_COMPONENT_VARIATION(tempPed, 9, 1, 0, 2);
	}

	WAIT(0); 
	
	if (strlen(animDict) != 0 && strlen(animName) != 0) {
		AI::CLEAR_PED_TASKS(tempPed);
		PCHAR animDict1 = const_cast<PCHAR>(animDict);
		PCHAR animName1 = const_cast<PCHAR>(animName);

		STREAMING::REQUEST_ANIM_DICT(animDict1);
		while (!STREAMING::HAS_ANIM_DICT_LOADED(animDict1)) {
			WAIT(0);
		}

		AI::TASK_PLAY_ANIM(tempPed, animDict1, animName1, 4.0f, -4.0f, -1, 1, 0, false, false, false);
	}
	else {
		AI::TASK_WANDER_STANDARD(tempPed, 10.0f, 10);
	}
	
	SpawnedPed sp;
	sp.ped = tempPed;
	sp.spawntime = time(NULL);
	spawnedPeds.push_back(sp);
}

void Scenario::despawnSpawnedObjectsAfterTime() {
	time_t currentTime = time(NULL);
	std::vector<SpawnedPed> newSpawnedPeds;
	std::vector<SpawnedVehicle> newSpawnedVehicles;

	for (SpawnedPed sp : spawnedPeds) {
		if (difftime(currentTime, sp.spawntime) > spawnedEntitiesDespawnSeconds) {
			PED::DELETE_PED(&sp.ped);
		}
		else {
			newSpawnedPeds.push_back(sp);
		}
	}
	for (SpawnedVehicle sv : spawnedVehicles) {
		if (difftime(currentTime, sv.spawntime) > spawnedEntitiesDespawnSeconds) {
			VEHICLE::DELETE_VEHICLE(&sv.vehicle);
		}
		else {
			newSpawnedVehicles.push_back(sv);
		}
	}
	spawnedPeds = newSpawnedPeds;
	spawnedVehicles = newSpawnedVehicles;

}


//void Scenario::createVehicles() {
//    setPosition();
//    if ((stationaryScene || TRUPERCEPT_SCENARIO) && !vehicles_created) {
//        log("Creating peds");
//        for (int i = 0; i < pedsToCreate.size(); i++) {
//            PedToCreate p = pedsToCreate[i];
//            createPed(p.model, p.forward, p.right, p.heading, i);
//        }
//        log("Creating vehicles");
//        for (int i = 0; i < vehiclesToCreate.size(); i++) {
//            VehicleToCreate v = vehiclesToCreate[i];
//            createVehicle(v.model.c_str(), v.forward, v.right, v.heading, v.color, v.color2);
//        }
//        vehicles_created = true;
//    }
//}


void Scenario::setWeather(const char* weather) {
	GAMEPLAY::SET_WEATHER_TYPE_NOW_PERSIST((char*)weather);
}

void Scenario::setClockTime(int hour, int minute, int second) {
	TIME::SET_CLOCK_TIME(hour, minute, second);
}

////Saves the position and vectors of the capture vehicle
//void Scenario::setPosition() {
//    //NOTE: The forward and right vectors are swapped (compared to native function labels) to keep consistency with coordinate system
//    ENTITY::GET_ENTITY_MATRIX(m_ownVehicle, &currentForwardVector, &currentRightVector, &currentUpVector, &currentPos); //Blue or red pill
//}


//void Scenario::drawBoxes(Vector3 BLL, Vector3 FUR, Vector3 dim, Vector3 upVector, Vector3 rightVector, Vector3 forwardVector, Vector3 position, int colour) {
//    //log("Inside draw boxes");
//    if (showBoxes) {
//        log("Inside show boxes");
//        Vector3 edge1 = BLL;
//        Vector3 edge2;
//        Vector3 edge3;
//        Vector3 edge4;
//        Vector3 edge5 = FUR;
//        Vector3 edge6;
//        Vector3 edge7;
//        Vector3 edge8;
//
//        int green = colour * 255;
//        int blue = abs(colour - 1) * 255;
//
//        edge2.x = edge1.x + 2 * dim.y*rightVector.x;
//        edge2.y = edge1.y + 2 * dim.y*rightVector.y;
//        edge2.z = edge1.z + 2 * dim.y*rightVector.z;
//
//        edge3.x = edge2.x + 2 * dim.z*upVector.x;
//        edge3.y = edge2.y + 2 * dim.z*upVector.y;
//        edge3.z = edge2.z + 2 * dim.z*upVector.z;
//
//        edge4.x = edge1.x + 2 * dim.z*upVector.x;
//        edge4.y = edge1.y + 2 * dim.z*upVector.y;
//        edge4.z = edge1.z + 2 * dim.z*upVector.z;
//
//        edge6.x = edge5.x - 2 * dim.y*rightVector.x;
//        edge6.y = edge5.y - 2 * dim.y*rightVector.y;
//        edge6.z = edge5.z - 2 * dim.y*rightVector.z;
//
//        edge7.x = edge6.x - 2 * dim.z*upVector.x;
//        edge7.y = edge6.y - 2 * dim.z*upVector.y;
//        edge7.z = edge6.z - 2 * dim.z*upVector.z;
//
//        edge8.x = edge5.x - 2 * dim.z*upVector.x;
//        edge8.y = edge5.y - 2 * dim.z*upVector.y;
//        edge8.z = edge5.z - 2 * dim.z*upVector.z;
//
//        GRAPHICS::DRAW_LINE(edge1.x, edge1.y, edge1.z, edge2.x, edge2.y, edge2.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge1.x, edge1.y, edge1.z, edge4.x, edge4.y, edge4.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge2.x, edge2.y, edge2.z, edge3.x, edge3.y, edge3.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge3.x, edge3.y, edge3.z, edge4.x, edge4.y, edge4.z, 0, green, blue, 200);
//
//        GRAPHICS::DRAW_LINE(edge5.x, edge5.y, edge5.z, edge6.x, edge6.y, edge6.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge5.x, edge5.y, edge5.z, edge8.x, edge8.y, edge8.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge6.x, edge6.y, edge6.z, edge7.x, edge7.y, edge7.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge7.x, edge7.y, edge7.z, edge8.x, edge8.y, edge8.z, 0, green, blue, 200);
//
//        GRAPHICS::DRAW_LINE(edge1.x, edge1.y, edge1.z, edge7.x, edge7.y, edge7.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge2.x, edge2.y, edge2.z, edge8.x, edge8.y, edge8.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge3.x, edge3.y, edge3.z, edge5.x, edge5.y, edge5.z, 0, green, blue, 200);
//        GRAPHICS::DRAW_LINE(edge4.x, edge4.y, edge4.z, edge6.x, edge6.y, edge6.z, 0, green, blue, 200);
//        WAIT(0);
//    }
//}
