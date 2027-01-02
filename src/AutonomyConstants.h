/******************************************************************************
 * @brief Declares constants for the autonomy software.
 *
 * @file AutonomyConstants.h
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2025-04-06
 *
 * @copyright Copyright Mars Rover Design Team 2025 - All Rights Reserved
 ******************************************************************************/

#ifndef AUTONOMY_CONSTANTS_H
#define AUTONOMY_CONSTANTS_H

#include "./interfaces/Camera.hpp"
#include "./util/vision/BoundingBoxTracking.h"

/// \cond
#include <chrono>
#include <cstddef>
#include <opencv2/opencv.hpp>
#include <quill/core/LogLevel.h>
#include <sl/Camera.hpp>

/// \endcond

/******************************************************************************
 * @brief Namespace containing all constants for autonomy software. Including
 *      AutonomyGlobals.h will also include this namespace.
 *
 *
 * @author ClayJay3 (claytonraycowen@gmail.com)
 * @date 2023-08-05
 ******************************************************************************/
namespace constants
{
    ///////////////////////////////////////////////////////////////////////////
    //// General Constants.
    ///////////////////////////////////////////////////////////////////////////

    // Sim mode constants.
    extern const bool MODE_SIM;
    extern const std::string SIM_IP_ADDRESS;
    extern const uint SIM_WEBSOCKET_PORT;
    extern const uint SIM_WEBRTC_QP;
    extern const std::string SIM_MAINCAM_NAME;
    extern const std::string SIM_REARCAM_NAME;

    // Safety constants.
    extern const double BATTERY_MINIMUM_CELL_VOLTAGE;
    extern const bool BATTERY_CHECKS_ENABLED;

    // Logging constants.
    extern const std::string LOGGING_OUTPUT_PATH_ABSOLUTE;
    extern const quill::LogLevel CONSOLE_MIN_LEVEL;
    extern const quill::LogLevel FILE_MIN_LEVEL;
    extern const quill::LogLevel ROVECOMM_MIN_LEVEL;
    extern const quill::LogLevel CONSOLE_DEFAULT_LEVEL;
    extern const quill::LogLevel FILE_DEFAULT_LEVEL;
    extern const quill::LogLevel ROVECOMM_DEFAULT_LEVEL;

    // Logging color constants.
    extern const std::string szTraceL3Color;
    extern const std::string szTraceL2Color;
    extern const std::string szTraceL1Color;
    extern const std::string szDebugColor;
    extern const std::string szInfoColor;
    extern const std::string szNoticeColor;
    extern const std::string szWarningColor;
    extern const std::string szErrorColor;
    extern const std::string szCriticalColor;
    extern const std::string szBacktraceColor;

    // RoveComm constants.
    extern const int ROVECOMM_OUTGOING_UDP_PORT;
    extern const int ROVECOMM_OUTGOING_TCP_PORT;
    extern const std::string ROVECOMM_TCP_INTERFACE_IP;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Drive Constants.
    ///////////////////////////////////////////////////////////////////////////

    // Power constants.
    extern const float DRIVE_MAX_POWER;
    extern const float DRIVE_MIN_POWER;
    extern const float DRIVE_MAX_SAFE_POWER;

    // Control constants.
    extern const double DRIVE_PID_PROPORTIONAL;
    extern const double DRIVE_PID_INTEGRAL;
    extern const double DRIVE_PID_DERIVATIVE;
    extern const double DRIVE_PID_FEEDFORWARD;
    extern const double DRIVE_PID_MAX_ERROR;
    extern const double DRIVE_PID_MAX_INTEGRAL_TERM;
    extern const double DRIVE_PID_MAX_RAMP_RATE;
    extern const double DRIVE_PID_OUTPUT_FILTER;
    extern const double DRIVE_PID_TOLERANCE;
    extern const bool DRIVE_PID_OUTPUT_REVERSED;
    extern const bool DRIVE_SQUARE_CONTROL_INPUTS;
    extern const bool DRIVE_CURVATURE_KINEMATICS_ALLOW_TURN_WHILE_STOPPED;

    // Drive Board constants
    extern const float DRIVE_BOARD_MIN_SLOPE;
    extern const float DRIVE_BOARD_MAX_SLOPE;
    extern const float DRIVE_BOARD_MIN_DAMP;
    extern const float DRIVE_BOARD_MAX_DAMP;
    extern const float DRIVE_BOARD_ROLL_WEIGHT;
    extern const float DRIVE_BOARD_PITCH_WEIGHT;
    extern const float DRIVE_BOARD_YAW_WEIGHT;
    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Recording Handler Adjustments.
    ///////////////////////////////////////////////////////////////////////////

    // Recording adjustments.
    extern const int RECORDER_FPS;
    // Camera recording toggles.
    extern const bool ZED_MAINCAM_ENABLE_RECORDING;
    extern const bool ZED_REARCAM_ENABLE_RECORDING;
    // TagDetector recording toggles.
    extern const bool TAGDETECT_MAINCAM_ENABLE_RECORDING;
    extern const bool TAGDETECT_REARCAM_ENABLE_RECORDING;
    // ObjectDetector recording toggles.
    extern const bool OBJECTDETECT_MAINCAM_ENABLE_RECORDING;
    extern const bool OBJECTDETECT_REARCAM_ENABLE_RECORDING;
    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Camera Constants.
    ///////////////////////////////////////////////////////////////////////////

    // ZedCam Basic Config.
    extern const sl::RESOLUTION ZED_BASE_RESOLUTION;
    extern const sl::UNIT ZED_MEASURE_UNITS;
    extern const sl::COORDINATE_SYSTEM ZED_COORD_SYSTEM;
    extern const sl::DEPTH_MODE ZED_DEPTH_MODE;
    extern const sl::VIEW ZED_RETRIEVE_VIEW;
    extern const bool ZED_SDK_VERBOSE;
    extern const bool ZED_SENSING_FILL;
    extern const float ZED_DEFAULT_MINIMUM_DISTANCE;
    extern const float ZED_DEFAULT_MAXIMUM_DISTANCE;
    extern const float ZED_DEFAULT_FLOOR_PLANE_ERROR;
    extern const int ZED_DEPTH_STABILIZATION;
    extern const unsigned long long ZED_POOL_DIAGNOSTICS_INTERVAL;
    extern const size_t PUBLISHER_POOL_PREALLOC;
    extern const size_t PUBLISHER_POOL_GROWTH_CEILING;
    extern const std::chrono::milliseconds DETECTOR_FRAME_WAIT_TIMEOUT;
    extern const std::chrono::milliseconds SNAPSHOT_MAX_AGE;
    extern const std::chrono::milliseconds CAMERA_RECONNECT_RETRY_INTERVAL;
    extern const std::chrono::milliseconds SIM_STREAM_RECONNECT_RETRY_INTERVAL;
    extern const std::chrono::milliseconds SIM_STREAM_CLOSE_TIMEOUT;
    // ZedCam SVO Recording Config.
    extern const sl::SVO_COMPRESSION_MODE ZED_SVO_COMPRESSION;
    extern const int ZED_SVO_BITRATE;
    // ZedCam Positional Tracking Config.
    extern const sl::POSITIONAL_TRACKING_MODE ZED_POSETRACK_MODE;
    extern const bool ZED_POSETRACK_AREA_MEMORY;
    extern const bool ZED_POSETRACK_POSE_SMOOTHING;
    extern const bool ZED_POSETRACK_FLOOR_IS_ORIGIN;
    extern const bool ZED_POSETRACK_ENABLE_IMU_FUSION;
    extern const float ZED_POSETRACK_USABLE_DEPTH_MIN;
    extern const bool ZED_POSETRACK_USE_GRAVITY_ORIGIN;
    // ZedCam Spatial Mapping Config.
    extern const sl::SpatialMappingParameters::SPATIAL_MAP_TYPE ZED_MAPPING_TYPE;
    extern const float ZED_MAPPING_RANGE_METER;
    extern const float ZED_MAPPING_RESOLUTION_METER;
    extern const int ZED_MAPPING_MAX_MEMORY;
    extern const bool ZED_MAPPING_USE_CHUNK_ONLY;
    extern const int ZED_MAPPING_STABILITY_COUNTER;
    // ZedCam Object Detection Config.
    extern const bool ZED_OBJDETECTION_TRACK_OBJ;
    extern const bool ZED_OBJDETECTION_SEGMENTATION;
    extern const sl::OBJECT_FILTERING_MODE ZED_OBJDETECTION_FILTERING;
    extern const float ZED_OBJDETECTION_TRACKING_PREDICTION_TIMEOUT;
    extern const float ZED_OBJDETECTION_BATCH_RETENTION_TIME;
    extern const float ZED_OBJDETECTION_BATCH_LATENCY;
    // Zed Fusion Config.
    extern const sl::UNIT FUSION_MEASUREMENT_UNITS;
    extern const sl::COORDINATE_SYSTEM FUSION_COORD_SYSTEM;
    extern const bool FUSION_SDK_VERBOSE;
    extern const bool FUSION_ENABLE_GNSS_FUSION;

    // BasicCam Basic Config.
    extern const cv::InterpolationFlags BASICCAM_RESIZE_INTERPOLATION_METHOD;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Camera Handler Adjustments.
    ///////////////////////////////////////////////////////////////////////////

    // Main ZED Camera.
    extern const int ZED_MAINCAM_RESOLUTIONX;
    extern const int ZED_MAINCAM_RESOLUTIONY;
    extern const int ZED_MAINCAM_FPS;
    extern const int ZED_MAINCAM_HORIZONTAL_FOV;
    extern const int ZED_MAINCAM_VERTICAL_FOV;
    extern const bool ZED_MAINCAM_EXPORT_SVO_RECORDING;
    extern const bool ZED_MAINCAM_EXPORT_SPATIAL_MAP;
    extern const bool ZED_MAINCAM_USE_GPU_MAT;
    extern const bool ZED_MAINCAM_USE_HALF_PRECISION_DEPTH;
    extern const int ZED_MAINCAM_FRAME_RETRIEVAL_THREADS;
    extern const int ZED_MAINCAM_SERIAL;
    extern const double ZED_MAINCAM_EASTING_OFFSET;
    extern const double ZED_MAINCAM_NORTHING_OFFSET;
    extern const double ZED_MAINCAM_ALTITUDE_OFFSET;
    extern const double ZED_MAINCAM_QUATERNION_OFFSET_X;
    extern const double ZED_MAINCAM_QUATERNION_OFFSET_Y;
    extern const double ZED_MAINCAM_QUATERNION_OFFSET_Z;
    extern const double ZED_MAINCAM_QUATERNION_OFFSET_W;

    // Rear ZED Camera.
    extern const bool MODE_REAR_ZED;
    extern const int ZED_REARCAM_RESOLUTIONX;
    extern const int ZED_REARCAM_RESOLUTIONY;
    extern const int ZED_REARCAM_FPS;
    extern const int ZED_REARCAM_HORIZONTAL_FOV;
    extern const int ZED_REARCAM_VERTICAL_FOV;
    extern const bool ZED_REARCAM_EXPORT_SVO_RECORDING;
    extern const bool ZED_REARCAM_EXPORT_SPATIAL_MAP;
    extern const bool ZED_REARCAM_USE_GPU_MAT;
    extern const bool ZED_REARCAM_USE_HALF_PRECISION_DEPTH;
    extern const int ZED_REARCAM_FRAME_RETRIEVAL_THREADS;
    extern const int ZED_REARCAM_SERIAL;
    extern const double ZED_REARCAM_EASTING_OFFSET;
    extern const double ZED_REARCAM_NORTHING_OFFSET;
    extern const double ZED_REARCAM_ALTITUDE_OFFSET;
    extern const double ZED_REARCAM_QUATERNION_OFFSET_X;
    extern const double ZED_REARCAM_QUATERNION_OFFSET_Y;
    extern const double ZED_REARCAM_QUATERNION_OFFSET_Z;
    extern const double ZED_REARCAM_QUATERNION_OFFSET_W;

    // Basic Cam.
    extern const int BASICCAM_CAM_RESOLUTIONX;
    extern const int BASICCAM_CAM_RESOLUTIONY;
    extern const int BASICCAM_CAM_FPS;
    extern const int BASICCAM_CAM_HORIZONTAL_FOV;
    extern const int BASICCAM_CAM_VERTICAL_FOV;
    extern const int BASICCAM_CAM_FRAME_RETRIEVAL_THREADS;
    extern const int BASICCAM_CAM_INDEX;
    extern const PIXEL_FORMATS BASICCAM_CAM_PIXELTYPE;
    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Bounding Box Tracking Constants.
    ///////////////////////////////////////////////////////////////////////////

    extern const double BBOX_MIN_LIFETIME_THRESHOLD;
    extern const double BBOX_MIN_SCREEN_PERCENTAGE;
    extern const double BBOX_TRACKER_LOST_TIMEOUT;
    extern const double BBOX_TRACKER_MAX_TRACK_TIME;
    extern const double BBOX_TRACKER_IOU_MATCH_THRESHOLD;
    extern const tracking::TrackerType BBOX_TRACKER_TYPE;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Tag Detection Handler Adjustments.
    ///////////////////////////////////////////////////////////////////////////

    // Models to use for detection.
    extern const std::string TAGDETECT_TORCH_MODEL;

    // Main ZED Camera.
    extern const int TAGDETECT_MAINCAM_DATA_RETRIEVAL_THREADS;
    extern const int TAGDETECT_MAINCAM_CORNER_REFINE_MAX_ITER;
    extern const int TAGDETECT_MAINCAM_CORNER_REFINE_METHOD;
    extern const bool TAGDETECT_MAINCAM_DETECT_INVERTED_MARKER;
    extern const int TAGDETECT_MAINCAM_MARKER_BORDER_BITS;
    extern const bool TAGDETECT_MAINCAM_USE_ARUCO3_DETECTION;
    extern const bool TAGDETECT_MAINCAM_ENABLE_TRACKING;
    extern const int TAGDETECT_MAINCAM_MAX_FPS;
    extern const bool TAGDETECT_MAINCAM_ENABLE_TORCH;
    extern const float TAGDETECT_MAINCAM_TORCH_CONFIDENCE;
    extern const float TAGDETECT_MAINCAM_TORCH_NMS_THRESH;

    // Rear ZED Camera.
    extern const int TAGDETECT_REARCAM_DATA_RETRIEVAL_THREADS;
    extern const int TAGDETECT_REARCAM_CORNER_REFINE_MAX_ITER;
    extern const int TAGDETECT_REARCAM_CORNER_REFINE_METHOD;
    extern const bool TAGDETECT_REARCAM_DETECT_INVERTED_MARKER;
    extern const int TAGDETECT_REARCAM_MARKER_BORDER_BITS;
    extern const bool TAGDETECT_REARCAM_USE_ARUCO3_DETECTION;
    extern const bool TAGDETECT_REARCAM_ENABLE_TRACKING;
    extern const int TAGDETECT_REARCAM_MAX_FPS;
    extern const bool TAGDETECT_REARCAM_ENABLE_TORCH;
    extern const float TAGDETECT_REARCAM_TORCH_CONFIDENCE;
    extern const float TAGDETECT_REARCAM_TORCH_NMS_THRESH;

    ///////////////////////////////////////////////////////////////////////////
    //// Object Detection Handler Adjustments.
    ///////////////////////////////////////////////////////////////////////////

    // Models to use for detection.
    extern const std::string OBJECTDETECT_TORCH_MODEL;

    // Main ZED Camera.
    extern const int OBJECTDETECT_MAINCAM_DATA_RETRIEVAL_THREADS;
    extern const bool OBJECTDETECT_MAINCAM_ENABLE_TRACKING;
    extern const int OBJECTDETECT_MAINCAM_MAX_FPS;
    extern const bool OBJECTDETECT_MAINCAM_ENABLE_TORCH;
    extern const float OBJECTDETECT_MAINCAM_TORCH_CONFIDENCE;
    extern const float OBJECTDETECT_MAINCAM_TORCH_NMS_THRESH;

    // Rear ZED Camera.
    extern const int OBJECTDETECT_REARCAM_DATA_RETRIEVAL_THREADS;
    extern const bool OBJECTDETECT_REARCAM_ENABLE_TRACKING;
    extern const int OBJECTDETECT_REARCAM_MAX_FPS;
    extern const bool OBJECTDETECT_REARCAM_ENABLE_TORCH;
    extern const float OBJECTDETECT_REARCAM_TORCH_CONFIDENCE;
    extern const float OBJECTDETECT_REARCAM_TORCH_NMS_THRESH;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// LiDAR Data Handler Adjustments.
    ///////////////////////////////////////////////////////////////////////////

    // LiDAR Data Handler.
    extern const std::string LIDAR_HANDLER_DB_PATH;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Visualization Handler Adjustments.
    ///////////////////////////////////////////////////////////////////////////

    // LiDAR Data Handler.
    extern const int VISUALIZER_WEBSERVER_PORT;
    extern const std::string VISUALIZER_THREEJS_PATH;
    extern const std::string VISUALIZER_ORBITCONTROLS_PATH;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// GeoPlanner Adjustments.
    ///////////////////////////////////////////////////////////////////////////

    // Global GeoPlanner
    extern const double GEOPLANNER_TILE_SIZE;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// ArUco Vision Constants.
    ///////////////////////////////////////////////////////////////////////////

    // OpenCV ArUco detection config.
    extern const cv::aruco::PredefinedDictionaryType ARUCO_DICTIONARY;
    extern const float ARUCO_TAG_SIDE_LENGTH;
    extern const double ARUCO_PIXEL_THRESHOLD;
    extern const double ARUCO_PIXEL_THRESHOLD_MAX_VALUE;
    extern const cv::Mat ARUCO_SHARPEN_KERNEL_FAST;
    extern const cv::Mat ARUCO_SHARPEN_KERNEL_EXTRA;
    extern const cv::Mat ARUCO_EDGE_KERNEL;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// State Constants.
    ///////////////////////////////////////////////////////////////////////////

    // Handler.
    extern const int STATEMACHINE_MAX_IPS;
    extern const double STATEMACHINE_ZED_REALIGN_THRESHOLD;
    extern const double ZED_REALIGN_ROT_THRESH;
    extern const double ZED_REALIGN_VEL_THRESH;

    // Approaching Marker State
    extern const double APPROACH_MARKER_MOTOR_POWER;
    extern const double APPROACH_MARKER_PROXIMITY_THRESHOLD;
    extern const double APPROACH_MARKER_LOST_GIVE_UP_TIME;
    extern const bool APPROACH_MARKER_VERIFY_POSITION;
    extern const double APPROACH_MARKER_VERIFY_TIME;
    extern const double APPROACH_MARKER_TAG_LOST_BUFFER_TIME;
    extern const bool APPROACH_MARKER_ENABLE_STUCK_DETECT;
    extern const double APPROACH_MARKER_STUCK_CHECK_INTERVAL;
    extern const unsigned int APPROACH_MARKER_STUCK_CHECK_ATTEMPTS;
    extern const double APPROACH_MARKER_STUCK_CHECK_ROT_THRESH;
    extern const double APPROACH_MARKER_STUCK_CHECK_VEL_THRESH;

    // Approaching Object State
    extern const double APPROACH_OBJECT_MOTOR_POWER;
    extern const double APPROACH_OBJECT_PROXIMITY_THRESHOLD;
    extern const double APPROACH_OBJECT_LOST_GIVE_UP_TIME;
    extern const bool APPROACH_OBJECT_VERIFY_POSITION;
    extern const double APPROACH_OBJECT_VERIFY_TIME;
    extern const double APPROACH_OBJECT_REQUIRED_TIME_HIT_RATE;
    extern const double APPROACH_OBJECT_LOST_BUFFER_TIME;
    extern const bool APPROACH_OBJECT_ENABLE_STUCK_DETECT;
    extern const double APPROACH_OBJECT_STUCK_CHECK_INTERVAL;
    extern const unsigned int APPROACH_OBJECT_STUCK_CHECK_ATTEMPTS;
    extern const double APPROACH_OBJECT_STUCK_CHECK_ROT_THRESH;
    extern const double APPROACH_OBJECT_STUCK_CHECK_VEL_THRESH;

    // Stuck State
    extern const double STUCK_SAME_POINT_PROXIMITY;
    extern const double STUCK_HEADING_ALIGN_TIMEOUT;
    extern const double STUCK_ALIGN_DEGREES;
    extern const double STUCK_ALIGN_TOLERANCE;
    extern const double STUCK_OBSTACLE_DISTANCE;
    extern const double STUCK_OBSTACLE_RADIUS;

    // Reverse State.
    extern const double REVERSE_MOTOR_POWER;
    extern const double REVERSE_DISTANCE;
    extern const double REVERSE_TIMEOUT_PER_METER;
    extern const bool REVERSE_MAINTAIN_HEADING;

    // Search Pattern State
    extern const double SEARCH_MOTOR_POWER;
    extern const double SEARCH_ANGULAR_STEP_DEGREES;
    extern const double SEARCH_SPIRAL_SPACING;
    extern const double SEARCH_ZIGZAG_SPACING;
    extern const double SEARCH_SNAKE_SLITHERS;
    extern const double SEARCH_WAYPOINT_PROXIMITY;
    extern const bool SEARCH_ENABLE_STUCK_DETECT;
    extern const double SEARCH_STUCK_CHECK_INTERVAL;
    extern const unsigned int SEARCH_STUCK_CHECK_ATTEMPTS;
    extern const double SEARCH_STUCK_CHECK_ROT_THRESH;
    extern const double SEARCH_STUCK_CHECK_VEL_THRESH;
    // Navigating State.
    extern const double NAVIGATING_MOTOR_POWER;
    extern const double NAVIGATING_REACHED_GOAL_RADIUS;
    extern const bool NAVIGATING_VERIFY_POSITION;
    extern const double NAVIGATING_VERIFY_SAMPLE_TIME;
    extern const bool NAVIGATING_ENABLE_STUCK_DETECT;
    extern const bool NAVIGATING_SLOWDOWN_WITHIN_WAYPOINT_RADIUS;
    extern const double NAVIGATING_STUCK_CHECK_INTERVAL;
    extern const unsigned int NAVIGATING_STUCK_CHECK_ATTEMPTS;
    extern const double NAVIGATING_STUCK_CHECK_ROT_THRESH;
    extern const double NAVIGATING_STUCK_CHECK_VEL_THRESH;

    // URC 2027 State Machine Redesign Constants (legacy constants kept until cutover).
    extern const bool ENABLE_STATE_INJECTION;
    extern const double CAMERA_TO_FRONT_BUMPER_OFFSET_M;
    extern const double NAVIGATING_REACHED_GOAL_RADIUS_NAV_M;
    extern const double NAVIGATING_REACHED_GOAL_RADIUS_MARKER_M;
    extern const double NAVIGATING_REACHED_GOAL_RADIUS_ASTRONAUT_M;
    extern const double GEOPLANNER_MAX_SEARCH_TIME_S;
    extern const double MACRO_REPLAN_CROSS_TRACK_M;
    extern const double MACRO_REPLAN_STALL_TIME_S;
    extern const double VERIFY_POSITION_TOLERANCE_M;
    extern const double VERIFY_POSITION_SAMPLE_TIME_S;
    extern const double VERIFY_CLOSE_IN_TIMEOUT_S;
    extern const int MAX_VERIFY_RETRIES;
    extern const int MAX_CLIFF_RETRIES_PER_LEG;
    extern const int MAX_SCAN_CYCLES;
    extern const int MAX_APPROACH_CYCLES;
    extern const double GPS_WAIT_TIMEOUT_S;
    extern const double GPS_STALE_TIMEOUT_S;
    extern const double GPS_MAX_HEALTHY_2D_ACCURACY_M;
    extern const double SCANNING_MARKER_YAW_RATE_DPS;
    extern const double SCANNING_MARKER_TIMEOUT_S;
    extern const double APPROACH_MARKER_STOP_DISTANCE_M;
    extern const double APPROACH_MARKER_MAX_EFFORT;
    extern const double APPROACH_MARKER_LOST_GIVE_UP_S;
    extern const double VERIFY_MARKER_HOLD_TIME_S;
    extern const double VERIFY_MARKER_MAX_BUMPER_DIST_M;
    extern const double VERIFY_MARKER_LOST_BUFFER_S;
    extern const double REVERSE_DISTANCE_ROUTE_M;
    extern const double REVERSE_DISTANCE_ASTRONAUT_M;
    extern const double REVERSE_TIMEOUT_PER_HALF_METER_S;
    extern const double STUCK_OBSTACLE_RADIUS_M;
    extern const double STUCK_OBSTACLE_DISTANCE_M;
    extern const double STUCK_SAME_LOCATION_RADIUS_M;
    extern const double STUCK_SAME_LOCATION_WINDOW_S;
    extern const double STUCK_ALIGN_TOLERANCE_DEG;
    extern const double STUCK_ALIGN_TIMEOUT_S;
    extern const int MAX_LEG_RETRIES;
    extern const double NONLOS_RETRY_BACKOFF_S;
    extern const double MISSION_TIME_BUDGET_S;
    extern const double MISSION_TIME_WARN_REMAINING_S;
    extern const double RTK_FIX_MAX_2D_ACCURACY_M;
    extern const bool NAV_COMPASS_VALID_WHEN_STATIONARY;
    extern const double ASTRONAUT_GOAL_NAV_MASK_RADIUS_M;
    extern const double DEFAULT_MAX_PITCH_SLOPE_DEG;
    extern const double DEFAULT_MAX_ROLL_SLOPE_DEG;
    extern const double DEFAULT_MAX_STEP_HEIGHT_M;
    extern const double DEFAULT_MAX_TILT_STOP_DEG;
    extern const double GESTURE_MIN_CONFIDENCE;
    extern const double STAY_SEPARATION_HYSTERESIS_M;
    extern const double FETCH_BACKUP_DISTANCE_M;
    extern const double DROP_SETTLE_TIME_S;
    extern const double IDLE_DRIFT_STOP_M;
    extern const double DIFF_DRIVE_TRACK_WIDTH_M;
    extern const double DIFF_DRIVE_MAX_SPEED_MPS;
    extern const double ASTRONAUT_STANDOFF_TARGET_MIN_M;
    extern const double ASTRONAUT_STANDOFF_TARGET_MAX_M;
    extern const double ASTRONAUT_STANDOFF_HARD_BRAKE_M;
    extern const double COME_GNSS_BLIND_STOP_M;
    extern const double FOLLOW_MAX_EFFORT;
    extern const double FOLLOW_MIN_MOTION_M;
    extern const double FOLLOW_MIN_TRACKING_S;
    extern const int MAX_FETCH_ATTEMPTS;
    extern const double FETCH_ALIGN_TIMEOUT_S;
    extern const double FETCH_SERVO_KX;
    extern const double FETCH_SERVO_KY;
    extern const double FETCH_ALIGN_MAX_VEL_MPS;
    extern const double FETCH_ALIGN_TOLERANCE_MM;
    extern const float WINCH_LOWER_EFFORT;
    extern const float WINCH_RAISE_EFFORT;
    extern const float WINCH_MAX_DEPTH_M;
    extern const double WINCH_STALL_TIMEOUT_S;
    extern const double DROP_CONFIRM_TIMEOUT_S;
    extern const double DROP_INJECT_TIMEOUT_S;
    extern const double LED_FLASH_HOLD_SECONDS;
    extern const double ZED_IMU_STALE_TIMEOUT_SEC;
    extern const double IMU_OUTAGE_SPEED_CAP;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Algorithm Constants.
    ///////////////////////////////////////////////////////////////////////////

    // Stanley Controller config.
    extern const double STANLEY_CROSSTRACK_CONTROL_GAIN;
    extern const double STANLEY_WHEELBASE;
    extern const double STANLEY_ANGULAR_VELOCITY_LIMIT;
    extern const int STANLEY_PREDICTION_HORIZON;
    extern const double STANLEY_PREDICTION_TIME_STEP;
    extern const double STANLEY_MIN_STABLE_SPEED;

    // Pure Pursuit Controller config.
    extern const double CLOSE_RANGE_PENALTY;

    // ASTAR config.
    extern const double ASTAR_AVOIDANCE_MULTIPLIER;
    extern const double ASTAR_MAX_SEARCH_GRID;
    extern const double ASTAR_MAX_SEARCH_TIME;
    extern const double ASTAR_NODE_SIZE;

    ///////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////
    //// Driver Constants.
    ///////////////////////////////////////////////////////////////////////////

    // NavBoard.
    extern const double NAVBOARD_MAX_GPS_DATA_AGE;
    extern const double NAVBOARD_MAX_COMPASS_DATA_AGE;
    extern const double NAVBOARD_EASTING_OFFSET;
    extern const double NAVBOARD_NORTHING_OFFSET;
    extern const double NAVBOARD_ALTITUDE_OFFSET;

    ///////////////////////////////////////////////////////////////////////////

}    // namespace constants

#endif    // AUTONOMY_CONSTANTS_H
