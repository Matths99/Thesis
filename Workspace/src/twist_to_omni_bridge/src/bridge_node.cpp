// #include <rclcpp/rclcpp.hpp>
// #include <geometry_msgs/msg/twist.hpp>
// #include <pi3hat_moteus_int_msgs/msg/omni_mulinex_command.hpp>
// #include <std_msgs/msg/header.hpp>
// #include <std_srvs/srv/set_bool.hpp>

// #include <thread>
// #include <termios.h>
// #include <unistd.h>

// using rclcpp::QoS;

// class TwistToOmniBridge : public rclcpp::Node {
// public:
//   TwistToOmniBridge() : Node("twist_to_omni_bridge_node")
//   {
//     // =====================
//     // QoS identico al joystick
//     // =====================
//     QoS qos_pub(rclcpp::KeepLast(1));
//     qos_pub.best_effort();
//     qos_pub.durability_volatile();
//     qos_pub.deadline(rclcpp::Duration(0, 105000000));  // 105 ms
//     qos_pub.liveliness(RMW_QOS_POLICY_LIVELINESS_AUTOMATIC);
//     qos_pub.liveliness_lease_duration(rclcpp::Duration::from_seconds(0.0));

//     QoS qos_sub(rclcpp::KeepLast(10));
//     qos_sub.best_effort();
//     qos_sub.durability_volatile();

//     // Publisher verso omni_control
//     pub_ = this->create_publisher<pi3hat_moteus_int_msgs::msg::OmniMulinexCommand>(
//         "/omni_control/command", qos_pub);

//     // Subscriber IBVS
//     sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
//         "/controlled_vel", qos_sub,
//         std::bind(&TwistToOmniBridge::ibvs_callback, this, std::placeholders::_1));

//     // Timer (20Hz)
//     timer_ = this->create_wall_timer(
//         std::chrono::milliseconds(50),
//         std::bind(&TwistToOmniBridge::timer_publish, this));

//     // ==========================
//     // Service client ENABLE/STOP
//     // ==========================
//     homing_cli_ = this->create_client<std_srvs::srv::SetBool>("/omni_control/homing_srv");
//     emergency_cli_ = this->create_client<std_srvs::srv::SetBool>("/omni_control/emergency_srv");

//     // ==========================
//     // Thread input tastiera
//     // ==========================
//     keyboard_thread_ = std::thread(&TwistToOmniBridge::keyboard_loop, this);

//     RCLCPP_INFO(this->get_logger(),
//         "Bridge active. Press 'a' to ENABLE (homing), 's' for EMERGENCY STOP.");
//   }

//   ~TwistToOmniBridge()
//   {
//     keyboard_thread_.detach();
//   }

// private:

//   // ========= LETTURA TASTIERA ==========
//   char getch()
//   {
//     char buf = 0;
//     struct termios old_t, new_t;

//     tcgetattr(STDIN_FILENO, &old_t);
//     new_t = old_t;
//     new_t.c_lflag &= ~(ICANON | ECHO);
//     tcsetattr(STDIN_FILENO, TCSANOW, &new_t);

//     read(STDIN_FILENO, &buf, 1);

//     tcsetattr(STDIN_FILENO, TCSANOW, &old_t);

//     return buf;
//   }

//   void keyboard_loop()
//   {
//     while (rclcpp::ok()) {
//       char c = getch();

//       if (c == 'a') {
//         call_homing();
//       } 
//       else if (c == 's') {
//         call_emergency();
//       }
//     }
//   }

//   void call_homing()
//   {
//     auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
//     req->data = true;

//     if (!homing_cli_->wait_for_service(std::chrono::seconds(1))) {
//       RCLCPP_WARN(this->get_logger(), "homing_srv not available");
//       return;
//     }

//     homing_cli_->async_send_request(req);
//     RCLCPP_INFO(this->get_logger(), "[A] ENABLE (homing) sent.");
//   }

//   void call_emergency()
//   {
//     auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
//     req->data = true;

//     if (!emergency_cli_->wait_for_service(std::chrono::seconds(1))) {
//       RCLCPP_WARN(this->get_logger(), "emergency_srv not available");
//       return;
//     }

//     emergency_cli_->async_send_request(req);
//     RCLCPP_INFO(this->get_logger(), "[S] EMERGENCY STOP sent.");
//   }

//   // ============================================
//   // ========  CALLBACK IBVS  ====================
//   // ============================================
//   void ibvs_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
//   {
//     last_cmd_ = *msg;
//     has_cmd_ = true;
//   }

//   // ============================================
//   // ========  PUBBLICAZIONE PERIODICA ==========
//   // ============================================
//   void timer_publish()
//   {
//     if (!has_cmd_) return;

//     pi3hat_moteus_int_msgs::msg::OmniMulinexCommand cmd;
//     cmd.header.stamp = this->now();

//     cmd.v_x = last_cmd_.linear.x;
//     cmd.v_y = last_cmd_.linear.y;
//     cmd.omega = last_cmd_.angular.z;
//     cmd.height_rate = 0.0;

//     if (log_counter_++ % 10 == 0) {
//       RCLCPP_INFO(this->get_logger(),
//           "Publishing -> vx:% .3f vy:% .3f omega:% .3f",
//           cmd.v_x, cmd.v_y, cmd.omega);
//     }

//     pub_->publish(cmd);
//   }

//   // ============================================
//   // =============== VARIABILI ===================
//   // ============================================
//   geometry_msgs::msg::Twist last_cmd_;
//   bool has_cmd_ = false;

//   int log_counter_ = 0;

//   rclcpp::Publisher<pi3hat_moteus_int_msgs::msg::OmniMulinexCommand>::SharedPtr pub_;
//   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
//   rclcpp::TimerBase::SharedPtr timer_;

//   // service clients (SetBool)
//   rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr homing_cli_;
//   rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr emergency_cli_;

//   // thread tastiera
//   std::thread keyboard_thread_;
// };


// // =================== MAIN ===================
// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv);

//   auto node = std::make_shared<TwistToOmniBridge>();

//   rclcpp::executors::MultiThreadedExecutor exec;
//   exec.add_node(node);
//   exec.spin();

//   rclcpp::shutdown();
//   return 0;
// }

// DOVREBBE NON DARE PROBLEMI CON LA SHELL 
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <pi3hat_moteus_int_msgs/msg/omni_mulinex_command.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <thread>
#include <atomic>
#include <termios.h>
#include <unistd.h>

using rclcpp::QoS;

class TwistToOmniBridge : public rclcpp::Node {
public:
  TwistToOmniBridge() : Node("twist_to_omni_bridge_node")
  {
    // =====================
    // QoS identico al joystick
    // =====================
    QoS qos_pub(rclcpp::KeepLast(1));
    qos_pub.best_effort();
    qos_pub.durability_volatile();
    qos_pub.deadline(rclcpp::Duration(0, 105000000));  // 105 ms
    qos_pub.liveliness(RMW_QOS_POLICY_LIVELINESS_AUTOMATIC);
    qos_pub.liveliness_lease_duration(rclcpp::Duration::from_seconds(0.0));

    QoS qos_sub(rclcpp::KeepLast(10));
    qos_sub.best_effort();
    qos_sub.durability_volatile();

    // Publisher verso omni_control
    pub_ = this->create_publisher<pi3hat_moteus_int_msgs::msg::OmniMulinexCommand>(
        "/omni_control/command", qos_pub);

    // Subscriber IBVS
    sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/controlled_vel", qos_sub,
        std::bind(&TwistToOmniBridge::ibvs_callback, this, std::placeholders::_1));

    // Timer (20Hz)
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&TwistToOmniBridge::timer_publish, this));

    // Service client ENABLE/STOP
    homing_cli_ = this->create_client<std_srvs::srv::SetBool>("/omni_control/homing_srv");
    emergency_cli_ = this->create_client<std_srvs::srv::SetBool>("/omni_control/emergency_srv");

    // Thread tastiera
    keyboard_thread_ = std::thread(&TwistToOmniBridge::keyboard_loop, this);

    RCLCPP_INFO(this->get_logger(),
        "Bridge active. Press 'a' to ENABLE (homing), 's' for EMERGENCY STOP.");
  }

  ~TwistToOmniBridge()
  {
    running_ = false;
    if (keyboard_thread_.joinable()) {
      keyboard_thread_.join();
    }
  }

private:

  // ========= LETTURA TASTIERA NON-BLOCCANTE ==========
  char getch_nonblock()
  {
    char buf = 0;
    struct termios old_t, new_t;

    tcgetattr(STDIN_FILENO, &old_t);
    new_t = old_t;
    new_t.c_lflag &= ~(ICANON | ECHO);
    new_t.c_cc[VMIN] = 0;   // non-blocking
    new_t.c_cc[VTIME] = 1;  // timeout 100 ms
    tcsetattr(STDIN_FILENO, TCSANOW, &new_t);

    int n = read(STDIN_FILENO, &buf, 1);

    tcsetattr(STDIN_FILENO, TCSANOW, &old_t);

    return (n > 0) ? buf : 0;
  }

  void keyboard_loop()
  {
    while (running_ && rclcpp::ok()) {
      char c = getch_nonblock();
      if (c == 'a') {
        call_homing();
      } 
      else if (c == 's') {
        call_emergency();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
  }

  void call_homing()
  {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = true;

    if (!homing_cli_->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_WARN(this->get_logger(), "homing_srv not available");
      return;
    }

    homing_cli_->async_send_request(req);
    RCLCPP_INFO(this->get_logger(), "[A] ENABLE (homing) sent.");
  }

  void call_emergency()
  {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = true;

    if (!emergency_cli_->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_WARN(this->get_logger(), "emergency_srv not available");
      return;
    }

    emergency_cli_->async_send_request(req);
    RCLCPP_INFO(this->get_logger(), "[S] EMERGENCY STOP sent.");
  }

  // ============================================
  // ========  CALLBACK IBVS  ====================
  // ============================================
  void ibvs_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_ = *msg;
    has_cmd_ = true;
  }

  // ============================================
  // ========  PUBBLICAZIONE PERIODICA ==========
  // ============================================
  void timer_publish()
  {
    if (!has_cmd_) return;

    pi3hat_moteus_int_msgs::msg::OmniMulinexCommand cmd;
    cmd.header.stamp = this->now();

    cmd.v_x = last_cmd_.linear.x;
    cmd.v_y = last_cmd_.linear.y;
    cmd.omega = last_cmd_.angular.z;
    cmd.height_rate = 0.0;

    if (log_counter_++ % 10 == 0) {
      RCLCPP_INFO(this->get_logger(),
          "Publishing -> vx:% .3f vy:% .3f omega:% .3f",
          cmd.v_x, cmd.v_y, cmd.omega);
    }

    pub_->publish(cmd);
  }

  // ============================================
  // =============== VARIABILI ===================
  // ============================================
  geometry_msgs::msg::Twist last_cmd_;
  bool has_cmd_ = false;

  int log_counter_ = 0;

  std::atomic<bool> running_{true};

  rclcpp::Publisher<pi3hat_moteus_int_msgs::msg::OmniMulinexCommand>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr homing_cli_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr emergency_cli_;

  std::thread keyboard_thread_;
};


// =================== MAIN ===================
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<TwistToOmniBridge>();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}
