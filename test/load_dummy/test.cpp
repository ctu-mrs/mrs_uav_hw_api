#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>

#include <cstdlib>
#include <mutex>
#include <optional>
#include <string>

#include <mrs_msgs/msg/errorgraph_element_array.hpp>
#include <mrs_uav_testing/test_generic.h>

using namespace std::chrono_literals;

class Tester : public mrs_uav_testing::TestGeneric {

public:
  Tester();

  bool test(void);

  void waitForResultSubscriber(void);

private:
  rclcpp::Subscription<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr sub_errors_;

  std::mutex                                      mtx_;
  std::optional<mrs_msgs::msg::ErrorgraphElement> hw_api_main_;
};

Tester::Tester() : mrs_uav_testing::TestGeneric() {

  // the same namespace as dummy_api.launch.py
  const char       *uav_name_env = std::getenv("UAV_NAME");
  const std::string uav_name     = uav_name_env ? uav_name_env : "uav1";

  sub_errors_ = node_->create_subscription<mrs_msgs::msg::ErrorgraphElementArray>(
      "/" + uav_name + "/errors", 100, [this](const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg) {
        for (const auto &element : msg->elements) {
          if (element.source_node.node == "HwApiManager" && element.source_node.component == "main") {
            std::scoped_lock lock(mtx_);
            hw_api_main_ = element;
          }
        }
      });
}

// the dummy API is never connected
bool Tester::test(void) {

  const double timeout = 10.0;
  double       elapsed = 0.0;

  while (rclcpp::ok() && elapsed < timeout) {

    sleep(0.2);
    elapsed += 0.2;

    std::optional<mrs_msgs::msg::ErrorgraphElement> element;
    {
      std::scoped_lock lock(mtx_);
      element = hw_api_main_;
    }

    if (!element || element->errors.empty()) {
      continue;
    }

    for (const auto &error : element->errors) {
      RCLCPP_INFO(node_->get_logger(), "HwApiManager.main error: '%s'", error.description.c_str());
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL && error.description == "FCU is not connected") {
        return true;
      }
    }

    RCLCPP_ERROR(node_->get_logger(), "HwApiManager.main reports errors, but not 'FCU is not connected'");
    return false;
  }

  RCLCPP_ERROR(node_->get_logger(), "no 'FCU is not connected' from HwApiManager.main within %.1f s", timeout);
  return false;
}

// the result is published only once, test.py has to listen by then
void Tester::waitForResultSubscriber(void) {

  while (rclcpp::ok() && node_->count_subscribers("/test_result") == 0) {
    sleep(0.1);
  }
}

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);

  bool test_result = true;

  Tester tester;

  test_result &= tester.test();

  tester.waitForResultSubscriber();

  tester.reportTestResult(test_result);

  tester.join();
}
