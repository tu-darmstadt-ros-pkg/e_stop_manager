#include <chrono>
#include <filesystem>
#include <gtest/gtest.h>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <e_stop_manager/e_stop_manager.h>
#include <e_stop_manager_msgs/srv/set_e_stop.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

using namespace std::chrono_literals;
using e_stop_manager_msgs::srv::SetEStop;
using std_msgs::msg::Bool;

namespace
{
const auto LATCHED_QOS = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable().transient_local();
} // namespace

// A respawned e_stop_manager must not release what an operator engaged
class EStopPersistenceTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init( 0, nullptr ); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    state_file_ = testing::TempDir() + "e_stop_persistence_" + testing::UnitTest::GetInstance()->current_test_info()->name();
    std::filesystem::remove( state_file_ );
  }

  void TearDown() override
  {
    stop();
    std::filesystem::remove( state_file_ );
  }

  void start()
  {
    const std::vector<rclcpp::Parameter> parameters = {
        rclcpp::Parameter( "e_stop_names", std::vector<std::string>{ "ui" } ),
        rclcpp::Parameter( "e_stop_config.ui.aggregated_topic", "emergency_stop_software" ),
        rclcpp::Parameter( "e_stop_config.ui.tracked_topic", false ),
        rclcpp::Parameter( "managed_state_file", state_file_ ),
    };
    manager_ = std::make_unique<e_stop_manager::EStopManager>( rclcpp::NodeOptions().parameter_overrides( parameters ) );
    client_node_ = std::make_shared<rclcpp::Node>( "persistence_test_client" );
    {
      std::lock_guard<std::mutex> lock( mutex_ );
      software_engaged_.reset();
    }
    software_sub_ = client_node_->create_subscription<Bool>( "/e_stop_manager/aggregated_state/emergency_stop_software", LATCHED_QOS,
                                                             [this]( const Bool &msg ) {
                                                               std::lock_guard<std::mutex> lock( mutex_ );
                                                               software_engaged_ = msg.data;
                                                             } );
    client_ = client_node_->create_client<SetEStop>( "/e_stop_manager/set_e_stop" );
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node( manager_->get_node_base_interface() );
    executor_->add_node( client_node_ );
    spin_thread_ = std::thread( [this] { executor_->spin(); } );
  }

  void stop()
  {
    if ( !spin_thread_.joinable() ) {
      return;
    }
    // spin() sets the spinning flag again when it starts, so a cancel() before that is lost.
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while ( !executor_->is_spinning() && std::chrono::steady_clock::now() < deadline ) { std::this_thread::sleep_for( 1ms ); }
    executor_->cancel();
    spin_thread_.join();
    executor_.reset();
    client_.reset();
    software_sub_.reset();
    client_node_.reset();
    manager_.reset();
  }

  void setUi( const bool engaged )
  {
    ASSERT_TRUE( client_->wait_for_service( 2s ) );
    auto request = std::make_shared<SetEStop::Request>();
    request->name = "ui";
    request->value = engaged;
    auto future = client_->async_send_request( request );
    ASSERT_EQ( future.wait_for( 2s ), std::future_status::ready );
    ASSERT_EQ( future.get()->result, SetEStop::Response::SUCCESS );
  }

  std::optional<bool> softwareEngaged( const std::chrono::milliseconds timeout = 2s )
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while ( std::chrono::steady_clock::now() < end ) {
      {
        std::lock_guard<std::mutex> lock( mutex_ );
        if ( software_engaged_.has_value() ) {
          return software_engaged_;
        }
      }
      std::this_thread::sleep_for( 10ms );
    }
    return std::nullopt;
  }

  std::string state_file_;
  std::unique_ptr<e_stop_manager::EStopManager> manager_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Subscription<Bool>::SharedPtr software_sub_;
  rclcpp::Client<SetEStop>::SharedPtr client_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::mutex mutex_;
  std::optional<bool> software_engaged_;
};

TEST_F( EStopPersistenceTest, ColdStartIsReleased )
{
  start();
  EXPECT_EQ( softwareEngaged(), false );
}

TEST_F( EStopPersistenceTest, RestartKeepsAnEngagedManagedEStop )
{
  start();
  setUi( true );
  stop();

  start();
  EXPECT_EQ( softwareEngaged(), true ) << "the restart released an engaged e-stop";
}

TEST_F( EStopPersistenceTest, RestartKeepsAReleasedManagedEStop )
{
  start();
  setUi( true );
  setUi( false );
  stop();

  start();
  EXPECT_EQ( softwareEngaged(), false );
}

TEST_F( EStopPersistenceTest, UnreadableStateFileEngages )
{
  std::filesystem::create_directory( state_file_ );
  start();
  EXPECT_EQ( softwareEngaged(), true ) << "a state that cannot be read must fail safe";
  stop();
  std::filesystem::remove( state_file_ );
}
