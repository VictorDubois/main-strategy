#include "core.h"
#include <chrono>
#include <stdexcept>

#define MAX_ALLOWED_ANGULAR_SPEED 5.f // rad/s
// Time without strat_movement before cutting pre-match motion
#define PRE_MATCH_MOTION_TIMEOUT std::chrono::seconds(1)

#include "lidarStrat.h"
#define UPDATE_RATE 10

#include <krabi_msgs/msg/motors_cmd.h>
#include <krabi_msgs/msg/motors_parameters.h>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

#ifdef PLOT_NEURONS
#include "matplotlib-cpp/matplotlibcpp.h"
namespace plt = matplotlibcpp;
#endif

void Core::updateCurrentPose()
{
    try
    {

        auto base_link_id = "base_link"; // tf::resolve(ros::this_node::getNamespace(),
                                         // "base_link");
        const auto& transform
          = m_tf_buffer_->lookupTransform("map", base_link_id, tf2::TimePointZero).transform;
        m_baselink_to_map = transformFromMsg(transform);
        m_map_to_baselink = transformFromMsg(
          m_tf_buffer_->lookupTransform(base_link_id, "map", tf2::TimePointZero).transform);
        m_current_pose = Pose(transform);
        m_transform_found = true;
    }
    catch (tf2::TransformException& ex)
    {
        RCLCPP_WARN(this->get_logger(), "%s", ex.what());
        m_transform_found = false;
    }

    // std::cout << "updateCurrentPose: " << m_current_pose << std::endl;//Raspi4 doesn't like
    // <<transform std::cout << "Transform matrix [baselink to map]: " << m_baselink_to_map;//Raspi4
    // doesn't like <<transform
}

Angle Core::getAngleToGoal()
{
    return (m_goal_pose.getPosition() - m_current_pose.getPosition()).getAngle();
}

void Core::updateGoal(geometry_msgs::msg::PoseStamped /*goal_pose*/)
{
    // m_goal_pose = Pose(goal_pose.pose);
    // RCLCPP_DEBUG_STREAM(this->get_logger(), "New goal: " << m_goal_pose);
}

void Core::updateTirette(std_msgs::msg::Bool starting)
{
    // The robot may boot without the tirette: "not inserted" alone must never start the match
    m_tirette_inserted = m_tirette_inserted || !starting.data;
    if (starting.data && m_tirette_inserted && (m_state == State::WAIT_TIRETTE || m_state == State::INIT_ODOM_TODO))
    {
        m_pre_match_motion = false;
        RCLCPP_INFO_STREAM(this->get_logger(), "Go for launch!");

        // Start counting the time
        m_begin_match = this->now();

        m_state = State::NORMAL;
    }
}

void Core::updateLidar(std::shared_ptr<geometry_msgs::msg::PoseStamped const> closest_obstacle,
                       bool front)
{
    if (front == !reverseGear())
    {
        addObstacle(Position(closest_obstacle->pose.position));
    }
}

void Core::addObstacle(PolarPosition obstacle)
{
    unsigned int closest_obstacle_id = angle_to_neuron_id(obstacle.getAngle());

    // When reversing, flip the obstacle bearing so inhibition is still applied to the direction of
    // travel
    Angle normalized_angle = !reverseGear()
                               ? obstacle.getAngle()
                               : AngleTools::wrapAngle(Angle(obstacle.getAngle() + M_PI));

    // speed_inhibition returns a value in [0, 1]: 1 = full speed, 0 = stop
    m_speed_inhibition_from_obstacle
      = LidarStrat::speed_inhibition(obstacle.getDistance(), normalized_angle, 1);

    // Treat very small inhibitions as a full stop to avoid creeping toward obstacles
    if (m_speed_inhibition_from_obstacle < 0.2f)
    {
        m_speed_inhibition_from_obstacle = 0.f;
        m_stopped_by_obstacle = true;
    }
    else
    {
        m_stopped_by_obstacle = false;
    }

    /*RCLCPP_INFO_STREAM(this->get_logger(), "Speed inhib from obstacle = " <<
       m_speed_inhibition_from_obstacle
                                                   << ". Obstacle @" << obstacle << std::endl);*/

    float obstacle_distance_clean = obstacle.getDistance();
    if (obstacle_distance_clean < 0.01f)
    {
        obstacle_distance_clean = 0.01f;
    }

    // Build a repulsive Gaussian bump in the neural field centred on the obstacle bearing.
    // Exponential smoothing (factor 0.8) prevents jitter from noisy lidar readings.
    // The repulsion grows stronger as the obstacle gets closer (strength ∝ 1/distance).
    float averaving_factor = 0.8f;
    for (int j = 0; j < NB_NEURONS; j += 1)
    {
        float l_sigma = 30; // spread of the repulsive bump in degrees
        float l_strength = 10.0 / obstacle_distance_clean;

        m_lidar_output[j]
          = averaving_factor * m_lidar_output[j]
            - (1 - averaving_factor) * gaussian(l_sigma, l_strength, closest_obstacle_id, j);
    }
}

void Core::updateGear(std_msgs::msg::Bool a_reverse_gear_activated)
{
    m_reverse_gear_activated = a_reverse_gear_activated.data == 1;
}

void Core::updateStratMovement(krabi_msgs::msg::StratMovement move)
{
    m_strat_movement_parameters = move;
    m_goal_pose = Pose(move.goal_pose.pose);
    m_goal_pose_stamped = move.goal_pose;
    m_last_strat_movement = std::chrono::steady_clock::now();
}

/**
 * @brief Forget the last movement order (ex: RECALAGE_BORDURE, which forces a PWM), so that
 * it is not applied again when the motors are re-enabled.
 */
void Core::neutralizeStratMovement()
{
    m_strat_movement_parameters.orient = krabi_msgs::msg::StratMovement::GO_TO_GOALPOSE_POSITION;
    m_goal_pose = m_current_pose;
    m_linear_speed_cmd = 0;
    m_angular_speed_cmd = 0;
}

Core::Core()
  : Node("main_strat")
{
    m_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    m_tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*m_tf_buffer_);
    m_tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    m_goal_pose = Pose();
    m_distance_to_goal = 0;

    m_speed_inhibition_from_obstacle = 1;
    m_reverse_gear_activated = false;

    this->declare_parameter("isBlue", true);
    m_is_blue = this->get_parameter("isBlue").as_bool();

    this->declare_parameter("maxAccel", 0.1f);
    m_maxAccel = this->get_parameter("maxAccel").as_double();

    this->declare_parameter("maxAngularAccel", 30.0);
    m_maxAngularAccel = AccelerationAngulaire(this->get_parameter("maxAngularAccel").as_double());
    this->declare_parameter("maxAngularJerk", 3000.0);
    m_maxAngularJerk = JerkAngulaire(this->get_parameter("maxAngularJerk").as_double());

    this->declare_parameter("tuningSpread", 207.f);
    m_tuning_spread = this->get_parameter("tuningSpread").as_double();

    this->declare_parameter("tuningOffset", 1.1f);
    m_tuning_offset = this->get_parameter("tuningOffset").as_double();

    this->declare_parameter("maxCurrent", 1.7f);
    m_max_current = this->get_parameter("maxCurrent").as_double();

    m_recalage_cmd_vel = this->declare_parameter("recalageCmdVel", 0.0);

    RCLCPP_INFO(this->get_logger(), m_is_blue ? "Is Blue !" : "Not Blue :'(");

    create_publishers();
    // m_goal_sub = m_nh.subscribe("goal_pose", 1000, &Core::updateGoal, this);
    create_subscribers();
    m_running = std::thread(&Core::plotAll, this);

    // m_reverse_gear_sub = m_nh.subscribe("reverseGear", 1000, &Core::updateGear, this);

    create_aruco_subscribers();

    for (int i = 0; i < NB_NEURONS; i++)
    {
        m_goal_output[i] = 0.;
        m_lidar_output[i] = 0.;
        m_angular_speed_vector[i] = 0.;
        m_angular_landscape[i] = 0.;
    }

    RCLCPP_INFO_STREAM(this->get_logger(), "Init done! Proceeding.\nStarting IA.\n");

    /**************************************
     *      Variable initialization       *
     **************************************/
    m_linear_speed = 0;
    m_angular_speed = 0;
    m_linear_speed_cmd = 0;
    m_angular_speed_cmd = 0;

    m_end_init_odo = this->now() + rclcpp::Duration(0, 500 * 1e6);

    // Allows goal_strategy to move the robot before the match (recalage, go to start pose)
    m_pre_match_motion_srv = this->create_service<std_srvs::srv::SetBool>(
      "enable_pre_match_motion",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
             std::shared_ptr<std_srvs::srv::SetBool::Response> res)
      {
          m_last_strat_movement = std::chrono::steady_clock::now(); // (re)start the watchdog
          if (!req->data && m_state == State::WAIT_TIRETTE)
          {
              neutralizeStratMovement();
          }
          m_pre_match_motion = req->data;
          res->success = true;
          res->message = req->data ? "pre-match motion enabled" : "pre-match motion disabled";
          RCLCPP_INFO(this->get_logger(), "%s", res->message.c_str());
      });

    timer_
      = this->create_wall_timer(std::chrono::milliseconds{ 100 }, std::bind(&Core::Loop, this));
}

void Core::updateOdom(const nav_msgs::msg::Odometry& odometry)
{
    m_linear_speed
      = tf2::Vector3(odometry.twist.twist.linear.x, odometry.twist.twist.linear.y, 0).length();
    m_angular_speed = odometry.twist.twist.angular.z;
    // Loop();
}

bool Core::isOver()
{
    return m_state == Core::State::EXIT;
}

void Core::stopMotors()
{
    setMotorsSpeed(Vitesse(0), VitesseAngulaire(0), false, false);
}
void Core::brake()
{
    m_motion_debug_msg.braking = true;
    setMotorsSpeed(Vitesse(0), VitesseAngulaire(0), true, false);
}

void Core::setMotorsSpeed(Vitesse linearSpeed, VitesseAngulaire angularSpeed)
{
    setMotorsSpeed(linearSpeed, angularSpeed, true, false);
}

// Reach of the actuator (if any)
double Core::getReach(const std::string& end_point_frame_id)
{
    if (end_point_frame_id == "")
    {
        m_reach_transform_found = true;
        return Distance(0);
    }
    try
    {
        auto base_link_id = "base_link"; // tf::resolve(ros::this_node::getNamespace(),
        // "base_link");
        m_reach_transform_found = false;
        const geometry_msgs::msg::Transform& transform
          = m_tf_buffer_->lookupTransform(end_point_frame_id, base_link_id, tf2::TimePointZero)
              .transform;
        m_reach_transform_found = true;

        return static_cast<double>(sqrt(transform.translation.x * transform.translation.x
                                        + transform.translation.y * transform.translation.y
                                        //+ transform.translation.z * transform.translation.z
                                        // we probably should not take the height into account
                                        ));
    }
    catch (tf2::TransformException& ex)
    {
        RCLCPP_WARN(this->get_logger(), "Error while getting reach: %s", ex.what());
        m_reach_transform_found = false;
        return Distance(0);
    }
}

void Core::setMotorsSpeed(Vitesse linearSpeed,
                          VitesseAngulaire angularSpeed,
                          bool enable,
                          bool resetEncoders)
{
    if (m_strat_movement_parameters.reset_odometry)
    {
        linearSpeed = Vitesse(0);
        angularSpeed = VitesseAngulaire(0);
        resetEncoders = true;
    }

    geometry_msgs::msg::Twist new_motor_cmd;
    new_motor_cmd.linear.x = reverseGear() ? -linearSpeed : linearSpeed;
    new_motor_cmd.angular.z = angularSpeed;

    m_motors_cmd_pub->publish(new_motor_cmd);
    m_motors_cmd_slash_pub->publish(new_motor_cmd);
    std_msgs::msg::Bool new_enable_cmd;
    new_enable_cmd.data = enable;
    m_motors_enable_pub->publish(new_enable_cmd);

    geometry_msgs::msg::PoseStamped l_target_orientation_msg;
    // l_target_orientation_msg.header.stamp = this->now();
    l_target_orientation_msg.header.frame_id = "/map";
    l_target_orientation_msg.pose = m_current_pose;
    // l_distance_asserv_msg.goal_pose.pose;
    tf2::Quaternion myQuaternion;
    myQuaternion.setRPY(0, 0, m_target_orientation);
    myQuaternion.normalize();
    // tf2::convert(l_target_orientation_msg.pose.orientation, myQuaternion);
    l_target_orientation_msg.pose.orientation = tf2::toMsg(myQuaternion);
    l_target_orientation_msg.header.stamp = this->now();
    m_target_orientation_pub->publish(l_target_orientation_msg);

    krabi_msgs::msg::MotorsCmd new_motors_pwm_cmd;
    krabi_msgs::msg::MotorsParameters new_parameters;
    new_parameters.max_current = m_max_current;
    new_parameters.max_current_left = m_max_current * 2;
    new_parameters.max_current_right = m_max_current * 2;
    new_motors_pwm_cmd.enable_motors = enable;
    new_motors_pwm_cmd.reset_encoders = resetEncoders;

    new_motors_pwm_cmd.override_pwm = false;
    new_motors_pwm_cmd.pwm_override_left = 0;
    new_motors_pwm_cmd.pwm_override_right = 0;

    // "asserv pétée" = broken PID (French slang). Quick manual PWM override used during
    // competitions when the speed-PID misbehaves. Hardcoded false in normal operation.
    bool asserv_petee = false;
    if (asserv_petee)
    {
        new_motors_pwm_cmd.override_pwm = true;
        if (new_motor_cmd.linear.x > 0.1)
        {
            new_motors_pwm_cmd.pwm_override_left = 20;
            new_motors_pwm_cmd.pwm_override_right = 20;
        }
        else if (new_motor_cmd.linear.x < -0.1)
        {
            new_motors_pwm_cmd.pwm_override_left = 20;
            new_motors_pwm_cmd.pwm_override_right = 20;
        }

        if (new_motor_cmd.angular.z > 0.1)
        {

            new_motors_pwm_cmd.pwm_override_left = -20;
            new_motors_pwm_cmd.pwm_override_right = 20;
        }
        else if (new_motor_cmd.angular.z < -0.1)
        {

            new_motors_pwm_cmd.pwm_override_left = 20;
            new_motors_pwm_cmd.pwm_override_right = -20;
        }

        if (reverseGear())
        {
            new_motors_pwm_cmd.pwm_override_left = -new_motors_pwm_cmd.pwm_override_left;
            new_motors_pwm_cmd.pwm_override_right = -new_motors_pwm_cmd.pwm_override_right;
        }
    }

    if (recalage_bordure())
    {
        // "Recalage bordure" = border recalibration. The robot presses against a wall at a
        // fixed low PWM to mechanically reset its position. Current is capped so it does not
        // stall the motors. The speed PID is bypassed (override_pwm = true).
        new_parameters.max_current = 2.5f;
        new_parameters.max_current_left = 0.4f;
        new_parameters.max_current_right = 0.4f;
        new_motors_pwm_cmd.enable_motors = enable;
        new_motors_pwm_cmd.override_pwm = true;
        new_motors_pwm_cmd.pwm_override_left = 20;
        new_motors_pwm_cmd.pwm_override_right = 20;
        if (reverseGear())
        {
            new_motors_pwm_cmd.pwm_override_left = -new_motors_pwm_cmd.pwm_override_left;
            new_motors_pwm_cmd.pwm_override_right = -new_motors_pwm_cmd.pwm_override_right;
        }
    }

    if (clamp_mode())
    {
        // Higher current allowance so the robot stays still when pushing
        // used in 2020/2021 for pushing the manche à air
        new_parameters.max_current = 2.1f;
        new_parameters.max_current_left = 3;
        new_parameters.max_current_right = 3;
    }

    m_motors_parameters_pub->publish(new_parameters);

    m_motors_pwm_pub->publish(new_motors_pwm_cmd);
}

bool Core::reverseGear()
{
    return m_reverse_gear == krabi_msgs::msg::StratMovement::REVERSE;
}

void Core::chooseReverseGear(Angle orientation_diff)
{
    if (m_strat_movement_parameters.reverse_gear
        != krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE)
    {
        m_reverse_gear = m_strat_movement_parameters.reverse_gear;
        return;
    }

    // FORWARD_OR_REVERSE: pick whichever direction requires less turning.
    // If the goal is more than 90° behind the robot, it's shorter to back up than to spin around.
    if (AngleTools::wrapAngle(orientation_diff) > M_PI / 2
        || AngleTools::wrapAngle(orientation_diff) < -M_PI / 2)
    {
        m_reverse_gear = krabi_msgs::msg::StratMovement::REVERSE;
    }
    else
    {
        m_reverse_gear = krabi_msgs::msg::StratMovement::FORWARD;
    }
}

bool Core::orienting()
{
    return (
      m_strat_movement_parameters.orient
        == krabi_msgs::msg::StratMovement::ORIENT_TOWARD_GOALPOSE_ORIENTATION
      || m_strat_movement_parameters.orient
           == krabi_msgs::msg::StratMovement::ORIENT_TOWARD_GOALPOSE_ORIENTATION_AND_FINE_TUNE);
}

bool Core::allowFineTuningLinear()
{
    const Distance l_reach_goal_dist = Distance(0.02f);
    return m_strat_movement_parameters.orient
             == krabi_msgs::msg::StratMovement::ORIENT_TOWARD_GOALPOSE_ORIENTATION_AND_FINE_TUNE
           && (m_distance_to_goal < l_reach_goal_dist);
}

bool Core::stop_angular()
{
    return (!orienting() && m_fine_tuning_linear)
           || m_strat_movement_parameters.orient == krabi_msgs::msg::StratMovement::STOP_ANGULAR;
}

bool Core::recalage_bordure()
{
    return m_strat_movement_parameters.orient == krabi_msgs::msg::StratMovement::RECALAGE_BORDURE;
}

bool Core::clamp_mode()
{
    return m_strat_movement_parameters.orient == krabi_msgs::msg::StratMovement::CLAMP_MODE;
}

int Core::Setup()
{
    // Take time before entering the loop
    usleep(10000); // So the next now-last won't return 0

    stopMotors();

    return 0;
}

Core::~Core()
{
    // Signal plotAll() to exit its loop, then wait for it to finish.
    // plotAll() sleeps 100 ms per iteration, so this join takes at most ~100 ms.
    // Without this join, destroying a joinable std::thread calls std::terminate().
    m_state = State::EXIT;
    if (m_running.joinable())
        m_running.join();

    stopMotors();
    RCLCPP_INFO_STREAM(this->get_logger(), "Got out of the main loop, stopped everything.\n");
}

// Do not translate when turning
void Core::plotAll()
{
    while (m_state != State::EXIT)
    {
        usleep(100000);
        std::vector<float> l_angular_landscape;
        std::vector<float> l_goal_output;
        std::vector<float> l_lidar_output;
        for (int i = 0; i < NB_NEURONS; i += 1)
        {
            l_angular_landscape.push_back(m_angular_landscape[i]);
            l_goal_output.push_back(m_goal_output[i]);
            l_lidar_output.push_back(m_lidar_output[i]);
        }

#ifdef PLOT_NEURONS
        plt::clf();
        plt::plot(l_angular_landscape);
        plt::plot(l_goal_output);
        plt::plot(l_lidar_output);
        plt::draw();
        plt::pause(0.1);
#endif
    }
#ifdef PLOT_NEURONS
    plt::close();
#endif
}

Core::State Core::Loop()
{
    publishRemainingTime();
    updateCurrentPose();

    m_motion_debug_msg.braking = false;

    if ((m_state != State::WAIT_TIRETTE && m_state != State::INIT_ODOM_TODO) && isTimeToStop())
    {
        stopMotors();
        RCLCPP_INFO_STREAM(this->get_logger(), "Time's up !");
        return m_state;
    }

    // goal_strat crashed or froze while moving the robot before the match: stop everything
    if (m_pre_match_motion
        && std::chrono::steady_clock::now() - m_last_strat_movement > PRE_MATCH_MOTION_TIMEOUT)
    {
        RCLCPP_ERROR(this->get_logger(), "Pre-match motion: no strat_movement, stopping motors");
        m_pre_match_motion = false;
        if (m_state == State::WAIT_TIRETTE)
        {
            neutralizeStratMovement();
        }
    }

    if (m_state == State::INIT_ODOM_TODO)
    {
        // Pulse a single encoder reset so that the ICP/EKF localisation node can get
        // a clean initial odometry reading before the match starts (~500 ms window).
        setMotorsSpeed(Vitesse(0), VitesseAngulaire(0), false, true);
        if (m_end_init_odo < this->now())
        {
            m_state = State::WAIT_TIRETTE;
        }
    }
    else if (m_state == State::WAIT_TIRETTE && !m_pre_match_motion)
    {
        setMotorsSpeed(Vitesse(0), VitesseAngulaire(0), false, false);
    }
    // Before the match, with pre-match motion enabled, run the same motion control as during
    // the match. The chrono only starts with the tirette (updateTirette), and isTimeToStop()
    // is not checked in WAIT_TIRETTE.
    else if (m_state == State::NORMAL || m_state == State::WAIT_TIRETTE)
    {
        m_distance_to_goal = (m_goal_pose.getPosition() - m_current_pose.getPosition()).getNorme();

        if (!orienting())
        {
            // orient towards the goal's position
            m_target_orientation = getAngleToGoal();

            // update the goal to 0 when reaching a goal => doesn't do much, is overridden quickly
            // :/ Remaining issue: 90° turns => more than 90° margin? => ça a l'air de marcher :) =>
            // en fait, il reste des sauts de moins de 3/4 PI => done mais désactivé
            // @todo, check if very close to target + orientation jump (from the previous iteration)
            // => done, mais juste en arrêtant le robot. Pas compatible avec un asserv en position
            // reacting to a goal update? => reserve the new strat_mvnt for the next iteration +
            // limit speed right away. Currently it is possible to lack the synchronisation with
            // reverse gear, for instance. Done

            // Manage position overshoots: do not turn around if the position has been overshoot by
            // 5mm!
            [[maybe_unused]] Distance l_too_close_threshold = Distance(0.1f);
            Distance l_reach_goal_dist = Distance(0.02f);
            /*auto l_delta_orientation = AngleTools::diffAngle(m_target_orientation,
            m_current_pose.getAngle());

            if (m_distance_to_goal < l_too_close_threshold && ((abs(l_delta_orientation)
            > 3.f*M_PI/4.f) != reverseGear()))
            {
                m_target_orientation = AngleTools::wrapAngle(Angle(m_target_orientation + M_PI));
            }*/

            if (m_distance_to_goal < l_reach_goal_dist)
            {
                m_target_orientation = m_current_pose.getAngle();
                if (!m_fine_tuning_linear)
                {
                    RCLCPP_INFO_STREAM(this->get_logger(),
                                       "Arrived at destination, fine-tuning position");
                    m_pid_position_integral = 0.0f;
                    m_pid_position_prev_error = 0.0f;
                }
                m_fine_tuning_linear = true;
            }
            else
            {
                m_fine_tuning_linear = false;
            }

        }
        else
        {
            m_fine_tuning_linear = false;

            // respect the goal's own orientation
            m_target_orientation = m_goal_pose.getAngle();

            RCLCPP_DEBUG_STREAM(this->get_logger(),
                                "########################################"
                                  << std::endl
                                  << "Positionned, m_orienting to " << m_goal_pose.getAngle()
                                  << std::endl
                                  << "########################################" << std::endl);
        }

        // Default orientation
        auto delta_orientation
          = AngleTools::diffAngle(m_target_orientation, m_current_pose.getAngle());

        // Choose whether the robot should reverse (when it has the choice)
        chooseReverseGear(AngleTools::wrapAngle(Angle(delta_orientation)));

        // Apply the choosen gear
        if (reverseGear())
        {
            m_target_orientation = AngleTools::wrapAngle(Angle(m_target_orientation + M_PI));
        }

        // Orientation taking reversing into account
        delta_orientation = AngleTools::diffAngle(m_target_orientation, m_current_pose.getAngle());
        m_motion_debug_msg.delta_orientation = static_cast<float>(delta_orientation);

        // Inhibit linear speed if there are obstacles

        // --- DNF pipeline ---
        // Step 1: build the attractive potential centred on the target heading delta_orientation.
        // target() returns a log-cosh hill; tuningSpread controls its width (wider = smoother
        // turns).
        for (int i = 0; i < NB_NEURONS; i += 1)
        {
            m_goal_output[i]
              = target(m_tuning_spread, m_tuning_offset, angle_to_neuron_id(delta_orientation), i);
        }

        // Step 2: sum attractive (goal) and repulsive (lidar) potentials into m_angular_landscape.
        // Lidar contribution is commented out for now; re-enable by adding m_lidar_output[i].
        for (int i = 0; i < NB_NEURONS; i += 1)
        {
            m_angular_landscape[i] = m_goal_output[i];
            //+m_lidar_output[i];
        }

        // Step 3: differentiate to get the gradient; evaluate at neuron 0 (robot's heading).
        // Positive gradient → field is higher to the left → angular_speed_cmd > 0 → turn left.
        differentiate(m_angular_landscape, m_angular_speed_vector, NB_NEURONS, 3000.);
        m_angular_speed_cmd = VitesseAngulaire(m_angular_speed_vector[angle_to_neuron_id(
          Angle(0))]); // Angle(0) corresponds to the robot's current heading
        // RCLCPP_DEBUG_STREAM(this->get_logger(), ",m_angular_speed_cmd = " <<
        // m_angular_speed_cmd << std::endl);

        if (m_fine_tuning_linear)
        {
            fineTunePositionPID();
        }
        else
        {
            limitLinearSpeedCmdByGoal();
        }

        {
            double l_cap
              = static_cast<double>(m_default_linear_speed) * m_speed_inhibition_from_obstacle;
            m_linear_speed_cmd
              = Vitesse(std::clamp(static_cast<double>(m_linear_speed_cmd), -l_cap, l_cap));
        }

        limitAngularSpeedCmd(m_angular_speed_cmd);

        limitAcceleration();

        if (DISABLE_LINEAR_SPEED || (orienting() && !allowFineTuningLinear()))
        {
            m_linear_speed_cmd = 0;
            RCLCPP_DEBUG_STREAM(this->get_logger(), "linear speed disabled");
        }

        if (DISABLE_ANGULAR_SPEED || stop_angular())
        {
            m_angular_speed_cmd = 0;
            m_angular_accel = AccelerationAngulaire(0.0);
            RCLCPP_DEBUG_STREAM(this->get_logger(), "angular speed disabled");
        }

        // Modulate linear speed by angular speed: stop going forward when you want to turn
        limitLinearSpeedByAngularSpeed(m_angular_speed_cmd);

        RCLCPP_DEBUG_STREAM(this->get_logger(),
                            "linear speed = "
                              << m_linear_speed << ", m_orienting = " << orienting()
                              << ", speed inihib from obstacles = "
                              << m_speed_inhibition_from_obstacle << " * " << m_default_linear_speed
                              << ", angular_speed_cmd = " << m_angular_speed_cmd
                              << ", linear_speed_cmd = " << m_linear_speed_cmd << std::endl);

        m_motion_debug_msg.header.stamp = this->now();
        m_motion_debug_msg.linear_speed = static_cast<float>(m_linear_speed);
        m_motion_debug_msg.linear_speed_cmd = static_cast<float>(m_linear_speed_cmd);
        m_motion_debug_msg.angular_speed = static_cast<float>(m_angular_speed);
        m_motion_debug_msg.angular_speed_cmd = static_cast<float>(m_angular_speed_cmd);
        m_motion_debug_msg.speed_inhibition_from_obstacle = m_speed_inhibition_from_obstacle;
        m_motion_debug_msg.default_linear_speed = static_cast<float>(m_default_linear_speed);
        m_motion_debug_msg.orienting = orienting();
        m_motion_debug_msg.linear_speed_disabled = (DISABLE_LINEAR_SPEED || orienting());
        m_motion_debug_msg.angular_speed_disabled = (DISABLE_ANGULAR_SPEED || stop_angular());
        m_motion_debug_msg.reverse_gear = m_reverse_gear;
        m_motion_debug_msg.stopped_by_obstacle = m_stopped_by_obstacle;
        m_motion_debug_msg.stopped_by_goalstrat = m_stopped_by_goalstrat;
        m_motion_debug_msg.distance_to_goal = static_cast<float>(m_distance_to_goal);
        m_motion_debug_msg.fine_tuning_linear = m_fine_tuning_linear;
        m_motion_debug_msg.pid_position_error = m_pid_position_prev_error;
        m_motion_debug_msg.pid_position_integral = m_pid_position_integral;
        m_motion_debug_pub->publish(m_motion_debug_msg);
        publishDnfDebug();

        // Simulation only (recalageCmdVel > 0): Gazebo ignores the PWM override of
        // setMotorsSpeed, so push with a small constant cmd_vel (sign handled by reverseGear()).
        if (recalage_bordure() && m_recalage_cmd_vel > 0.)
        {
            m_linear_speed_cmd = Vitesse(m_recalage_cmd_vel);
            m_angular_speed_cmd = VitesseAngulaire(0);
        }

        // Set motors speed according to values computed before
        setMotorsSpeed(m_linear_speed_cmd, m_angular_speed_cmd, true, false);

    } // End of m_state == State::NORMAL (or pre-match motion)
    if (m_state == State::EXIT)
    {
        stopMotors();
    }

    return m_state;
}

void Core::publishRemainingTime()
{
    builtin_interfaces::msg::Duration remaining_time_msg;
    remaining_time_msg = rclcpp::Duration(TIMEOUT_END_MATCH / 1000, 0);

    if (m_state == State::NORMAL)
    {
        auto remaining_time
          = rclcpp::Duration(TIMEOUT_END_MATCH / 1000, 0) - (this->now() - m_begin_match);
        remaining_time_msg = remaining_time;
    }

    m_chrono_pub->publish(remaining_time_msg);
}

// Lazily publish the three DNF neuron arrays so a tool like Foxglove can plot them
// in real-time on the "Plot" panel.  Skipped when no subscriber is connected, so
// there is zero overhead during competition runs.
void Core::publishDnfDebug()
{
    const bool any_subscribed = (m_dnf_goal_pub->get_subscription_count() > 0)
                                || (m_dnf_lidar_pub->get_subscription_count() > 0)
                                || (m_dnf_landscape_pub->get_subscription_count() > 0);
    if (!any_subscribed)
        return;

    std_msgs::msg::Float32MultiArray msg;
    msg.data.resize(NB_NEURONS);

    if (m_dnf_goal_pub->get_subscription_count() > 0)
    {
        std::copy(m_goal_output, m_goal_output + NB_NEURONS, msg.data.begin());
        m_dnf_goal_pub->publish(msg);
    }
    if (m_dnf_lidar_pub->get_subscription_count() > 0)
    {
        std::copy(m_lidar_output, m_lidar_output + NB_NEURONS, msg.data.begin());
        m_dnf_lidar_pub->publish(msg);
    }
    if (m_dnf_landscape_pub->get_subscription_count() > 0)
    {
        std::copy(m_angular_landscape, m_angular_landscape + NB_NEURONS, msg.data.begin());
        m_dnf_landscape_pub->publish(msg);
    }
}

bool Core::isTimeToStop()
{
    // State::EXIT and stop robot if we reached the end of the match
    if (ENABLE_TIMEOUT_END_MATCH == TRUE
        && (this->now() - m_begin_match).seconds() * 1000 > TIMEOUT_END_MATCH)
    {
        m_state = State::EXIT;
        m_match_ended = true;
        return true;
    }
    return false;
}

// Maps an angle in [-π, π] to a neuron index in [0, NB_NEURONS).
// Example: 0 rad → index NB_NEURONS/2 = 180, π rad → index 0.
unsigned int angle_to_neuron_id(Angle a)
{
    return (unsigned int)(((AngleTools::wrapAngle(a) + M_PI) / (2 * M_PI)) * NB_NEURONS);
}

void Core::publishTf(const geometry_msgs::msg::Pose& pose,
                     const std::string& frame_id,
                     const std::string& child_frame_id)
{
    // first, we'll publish the transform over tf
    geometry_msgs::msg::TransformStamped odom_trans;
    odom_trans.header.stamp = this->now();
    odom_trans.header.frame_id = frame_id;
    odom_trans.child_frame_id = child_frame_id;

    odom_trans.transform.translation.x = pose.position.x;
    odom_trans.transform.translation.y = pose.position.y;
    odom_trans.transform.translation.z = pose.position.z;
    odom_trans.transform.rotation = pose.orientation;

    // send the transform
    m_tf_broadcaster->sendTransform(odom_trans);
}

void Core::updateAruco(std::shared_ptr<geometry_msgs::msg::PoseStamped const> arucoPose, int id)
{
    m_arucos[id] = *arucoPose;

    publishTf(arucoPose->pose, "/aruco", "/aruco_raw_pose");
    auto base_link_id = "base_link"; // tf::resolve(ros::this_node::getNamespace(), "base_link");
    auto deltaOdom = m_tf_buffer_->lookupTransform(base_link_id,
                                                   arucoPose->header.stamp,
                                                   base_link_id,
                                                   this->now(),
                                                   "map",
                                                   rclcpp::Duration(1, 0));

    RCLCPP_INFO_STREAM(this->get_logger(),
                       "ego_aruco_received. Movement since: x = "
                         << deltaOdom.transform.translation.x
                         << ", y = " << deltaOdom.transform.translation.y
                         << ", QuatW = " << deltaOdom.transform.rotation.w
                         << ", QuatX = " << deltaOdom.transform.rotation.x
                         << ", QuatY = " << deltaOdom.transform.rotation.y
                         << ", QuatZ = " << deltaOdom.transform.rotation.z << std::endl);
    auto corrected_pose = arucoPose->pose;
    tf2::Quaternion quat_tf_odom;
    tf2::fromMsg(deltaOdom.transform.rotation, quat_tf_odom);
    double roll, pitch, yaw_odom;
    tf2::Matrix3x3(quat_tf_odom).getRPY(roll, pitch, yaw_odom);

    corrected_pose.position.x = arucoPose->pose.position.x
                                + deltaOdom.transform.translation.x * cos(yaw_odom)
                                - deltaOdom.transform.translation.y * sin(yaw_odom);
    corrected_pose.position.y = arucoPose->pose.position.y
                                + deltaOdom.transform.translation.x * sin(yaw_odom)
                                + deltaOdom.transform.translation.y * cos(yaw_odom);

    tf2::Quaternion quat_tf_aruco;
    tf2::fromMsg(arucoPose->pose.orientation, quat_tf_aruco);

    tf2::Quaternion quat_tf_corrected;

    quat_tf_corrected = quat_tf_odom * quat_tf_aruco;
    quat_tf_corrected.normalize();
    corrected_pose.orientation = tf2::toMsg(quat_tf_corrected);

    RCLCPP_INFO_STREAM(this->get_logger(),
                       "corrected position: x = " << corrected_pose.position.x << ", y = "
                                                  << corrected_pose.position.y << std::endl);

    publishTf(corrected_pose, "/aruco", "/corrected_odom");
}

void Core::produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat)
{
    bool l_message_sent = false;
    // stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "MainStrat started");
    if (!m_transform_found)
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                     "Unable to find a transform from map to odom");
        l_message_sent = true;
    }
    if (!m_reach_transform_found)
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                     "Unable to find a transform for reach");
        l_message_sent = true;
    }
    if (m_stopped_by_obstacle)
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Stopped by obstacle");
        l_message_sent = true;
    }
    if (m_stopped_by_goalstrat) // Not used yet
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Stopped by GoalStrat");
        l_message_sent = true;
    }
    if (m_match_ended)
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Match ended");
        l_message_sent = true;
    }

    if (!l_message_sent)
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "MainStrat running");
    }
}
