/**
 * Unit tests for the Core ROS 2 node.
 *
 * These tests exercise the Core class through its public interface without
 * running a Gazebo simulation.  They are intentionally coarse — detailed
 * control-loop behaviour is covered by the functional tests in
 * test_goal_reach.py.  The purpose here is to catch:
 *   - Constructor / destructor crashes (missing parameter declarations, etc.)
 *   - Wrong initial state (should be INIT_ODOM_TODO, not EXIT)
 *   - State machine transitions that can be triggered without real hardware
 *     (INIT_ODOM_TODO → WAIT_TIRETTE, then WAIT_TIRETTE → NORMAL via tirette)
 *   - Publisher / subscriber presence (regression guard)
 */

#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include <krabi_msgs/msg/motors_cmd.hpp>
#include <krabi_msgs/msg/strat_movement.hpp>

#include "core.h"

// ---------------------------------------------------------------------------
// Fixture: initialise / shutdown rclcpp around every test
// ---------------------------------------------------------------------------

class CoreNodeTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // rclcpp is initialised once for the whole process in main().
        // Each test gets a fresh Core node.
        node_ = std::make_shared<Core>();
    }

    void TearDown() override
    {
        // Destroying the node will signal plotAll() to stop and join its thread
        // (see Core::~Core()).  The join takes at most ~100 ms (plotAll sleep interval).
        node_.reset();
    }

    // Spin the node for up to `timeout_ms` milliseconds, stopping early if
    // `condition` becomes true.  Returns whether the condition was met.
    bool spin_until(std::function<bool()> condition, int timeout_ms = 2000)
    {
        rclcpp::executors::SingleThreadedExecutor exec;
        exec.add_node(node_);
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline)
        {
            exec.spin_some(std::chrono::milliseconds(50));
            if (condition())
                return true;
        }
        return false;
    }

    std::shared_ptr<Core> node_;
};

// ---------------------------------------------------------------------------
// Basic construction / destruction
// ---------------------------------------------------------------------------

TEST_F(CoreNodeTest, ConstructsWithoutError)
{
    EXPECT_NE(node_, nullptr);
}

TEST_F(CoreNodeTest, IsNotOverAfterConstruction)
{
    // Robot must not be in EXIT state right after construction
    EXPECT_FALSE(node_->isOver());
}

TEST_F(CoreNodeTest, SetupSucceeds)
{
    EXPECT_EQ(node_->Setup(), 0);
}

// ---------------------------------------------------------------------------
// Publisher / subscriber wiring
//
// Regression test: if a topic name or QoS changes, these fail immediately
// without needing the full simulation.
// ---------------------------------------------------------------------------

TEST_F(CoreNodeTest, PublishesCmdVel)
{
    node_->Setup();
    EXPECT_GT(node_->count_publishers("cmd_vel"), 0u)
      << "main_strategy must advertise cmd_vel (motor speed commands)";
}

TEST_F(CoreNodeTest, PublishesMotionDebug)
{
    node_->Setup();
    EXPECT_GT(node_->count_publishers("motion_debug"), 0u)
      << "main_strategy must advertise motion_debug (diagnostic feedback)";
}

TEST_F(CoreNodeTest, SubscribesToStratMovement)
{
    node_->Setup();
    EXPECT_GT(node_->count_subscribers("strat_movement"), 0u)
      << "main_strategy must subscribe to strat_movement (goal commands)";
}

TEST_F(CoreNodeTest, SubscribesToObstaclePoseStamped)
{
    node_->Setup();
    EXPECT_GT(node_->count_subscribers("obstacle_pose_stamped"), 0u)
      << "main_strategy must subscribe to the front-obstacle topic";
}

TEST_F(CoreNodeTest, SubscribesToObstacleBehindPoseStamped)
{
    node_->Setup();
    EXPECT_GT(node_->count_subscribers("obstacle_behind_pose_stamped"), 0u)
      << "main_strategy must subscribe to the rear-obstacle topic";
}

TEST_F(CoreNodeTest, SubscribesToTirette)
{
    node_->Setup();
    EXPECT_GT(node_->count_subscribers("tirette"), 0u)
      << "main_strategy must subscribe to tirette (match-start signal)";
}

// ---------------------------------------------------------------------------
// State-machine transitions (no hardware, no simulation clock)
// ---------------------------------------------------------------------------

TEST_F(CoreNodeTest, TransitionsFromInitOdomToWaitTirette)
{
    node_->Setup();
    // INIT_ODOM_TODO lasts for a short fixed duration (~500 ms by default).
    // After that the node transitions to WAIT_TIRETTE automatically.
    // We check that the robot is not yet in the EXIT state after 3 s.
    bool still_alive = spin_until([this]() { return node_->isOver(); }, /*ms=*/3000);
    EXPECT_FALSE(still_alive)
      << "Node must not enter EXIT state within 3 s of startup (match timer not started)";
}

namespace
{
void publish_tirette(rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub,
                     rclcpp::executors::SingleThreadedExecutor& exec,
                     bool a_removed)
{
    std_msgs::msg::Bool msg;
    msg.data = a_removed; // true = tirette absent / removed
    for (int i = 0; i < 5; ++i)
    {
        pub->publish(msg);
        exec.spin_some(std::chrono::milliseconds(50));
    }
}
} // namespace

// Before the match, motors stay off until goal_strat gives a first order (default goal is (0, 0))
TEST_F(CoreNodeTest, MotorsDisabledInWaitTiretteWithoutOrder)
{
    node_->Setup();
    std::vector<bool> enables;
    auto sub = node_->create_subscription<std_msgs::msg::Bool>(
      "enable_motor", 10, [&](std_msgs::msg::Bool::SharedPtr msg) { enables.push_back(msg->data); });

    spin_until([this]() { return node_->getState() == Core::State::WAIT_TIRETTE; }, 3000);
    enables.clear();
    spin_until([&]() { return enables.size() >= 3; }, 3000);

    ASSERT_GE(enables.size(), 3u);
    for (bool enabled : enables)
    {
        EXPECT_FALSE(enabled);
    }
}

// ROS boots without the tirette: "absent" must not start the match
TEST_F(CoreNodeTest, AbsentTiretteDoesNotStartMatch)
{
    node_->Setup();
    auto tirette_pub = node_->create_publisher<std_msgs::msg::Bool>("tirette", 1);

    ASSERT_TRUE(spin_until([this]() { return node_->getState() == Core::State::WAIT_TIRETTE; }, 3000));
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_);

    publish_tirette(tirette_pub, exec, true);
    EXPECT_EQ(node_->getState(), Core::State::WAIT_TIRETTE);
}

// Inserted, then removed: the match starts
TEST_F(CoreNodeTest, TiretteInsertedThenRemovedStartsMatch)
{
    node_->Setup();
    auto tirette_pub = node_->create_publisher<std_msgs::msg::Bool>("tirette", 1);

    ASSERT_TRUE(spin_until([this]() { return node_->getState() == Core::State::WAIT_TIRETTE; }, 3000));
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_);

    publish_tirette(tirette_pub, exec, false);
    EXPECT_EQ(node_->getState(), Core::State::WAIT_TIRETTE);
    publish_tirette(tirette_pub, exec, true);
    EXPECT_EQ(node_->getState(), Core::State::NORMAL);
}

// ---------------------------------------------------------------------------
// Movement orders before the match (recalage bordure)
// ---------------------------------------------------------------------------

namespace
{
krabi_msgs::msg::StratMovement makeOrder(uint32_t a_orient, uint32_t a_reverse_gear)
{
    krabi_msgs::msg::StratMovement l_order;
    l_order.orient = a_orient;
    l_order.reverse_gear = a_reverse_gear;
    l_order.header.frame_id = "map";
    l_order.goal_pose.header.frame_id = "map";
    l_order.goal_pose.pose.orientation.w = 1.;
    l_order.max_speed.linear.x = 0.5;
    return l_order;
}
} // namespace

class CoreOrdersTest : public CoreNodeTest
{
protected:
    // Send the order every 50 ms for up to a_timeout_ms, until a motors_cmd of the order arrives
    // (the order is only known by Core once the subscription is matched)
    krabi_msgs::msg::MotorsCmd sendOrderAndGetMotorsCmd(
      const krabi_msgs::msg::StratMovement& a_order,
      const std::function<bool(const krabi_msgs::msg::MotorsCmd&)>& a_wanted)
    {
        node_->Setup();
        auto l_order_pub = node_->create_publisher<krabi_msgs::msg::StratMovement>("strat_movement", 5);
        krabi_msgs::msg::MotorsCmd l_last;
        bool l_found = false;
        auto l_sub = node_->create_subscription<krabi_msgs::msg::MotorsCmd>(
          "motors_cmd",
          10,
          [&](krabi_msgs::msg::MotorsCmd::SharedPtr a_msg)
          {
              if (a_wanted(*a_msg))
              {
                  l_last = *a_msg;
                  l_found = true;
              }
          });

        EXPECT_TRUE(spin_until([this]() { return node_->getState() == Core::State::WAIT_TIRETTE; }, 3000));
        EXPECT_TRUE(spin_until(
          [&]()
          {
              l_order_pub->publish(a_order);
              return l_found;
          },
          3000));
        return l_last;
    }
};

// The robot pushes against the wall with a fixed PWM (the speed PID is bypassed), backwards when
// the back is against the wall. 400 is for the brushless motors (20 for DC motors).
TEST_F(CoreOrdersTest, RecalageBordureBackwardsOverridesThePwmNegatively)
{
    const auto l_cmd = sendOrderAndGetMotorsCmd(
      makeOrder(krabi_msgs::msg::StratMovement::RECALAGE_BORDURE,
                krabi_msgs::msg::StratMovement::REVERSE),
      [](const krabi_msgs::msg::MotorsCmd& m) { return m.override_pwm; });

    EXPECT_TRUE(l_cmd.override_pwm);
    EXPECT_TRUE(l_cmd.enable_motors);
    EXPECT_EQ(l_cmd.pwm_override_left, -400);
    EXPECT_EQ(l_cmd.pwm_override_right, -400);
}

TEST_F(CoreOrdersTest, RecalageBordureForwardsOverridesThePwmPositively)
{
    const auto l_cmd = sendOrderAndGetMotorsCmd(
      makeOrder(krabi_msgs::msg::StratMovement::RECALAGE_BORDURE,
                krabi_msgs::msg::StratMovement::FORWARD),
      [](const krabi_msgs::msg::MotorsCmd& m) { return m.override_pwm; });

    EXPECT_TRUE(l_cmd.override_pwm);
    EXPECT_EQ(l_cmd.pwm_override_left, 400);
    EXPECT_EQ(l_cmd.pwm_override_right, 400);
}

// Any other order uses the speed PID, never the PWM override
TEST_F(CoreOrdersTest, OtherOrdersDoNotOverrideThePwm)
{
    const auto l_cmd = sendOrderAndGetMotorsCmd(
      makeOrder(krabi_msgs::msg::StratMovement::GO_TO_GOALPOSE_POSITION,
                krabi_msgs::msg::StratMovement::FORWARD),
      [](const krabi_msgs::msg::MotorsCmd& m) { return m.enable_motors; });

    EXPECT_TRUE(l_cmd.enable_motors);
    EXPECT_FALSE(l_cmd.override_pwm);
}

// The robot is ordered to move before the match (recalage): the match has not started for all that
TEST_F(CoreOrdersTest, AnOrderBeforeTheMatchDoesNotStartTheMatch)
{
    sendOrderAndGetMotorsCmd(makeOrder(krabi_msgs::msg::StratMovement::GO_TO_GOALPOSE_POSITION,
                                       krabi_msgs::msg::StratMovement::FORWARD),
                             [](const krabi_msgs::msg::MotorsCmd& m) { return m.enable_motors; });
    EXPECT_EQ(node_->getState(), Core::State::WAIT_TIRETTE);
    EXPECT_FALSE(node_->isOver());
}

// ---------------------------------------------------------------------------

int main(int argc, char** argv)
{
    // Initialise rclcpp once for the whole process.
    // The fixture does NOT call init/shutdown per-test; doing so between tests
    // causes undefined behaviour in some rclcpp versions.
    rclcpp::init(argc, argv);
    testing::InitGoogleTest(&argc, argv);
    int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
