#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

class StereoProcessing : public rclcpp::Node
{
public:
    StereoProcessing() : Node("stereo_processing")
    {
        const rclcpp::QoS qos = rclcpp::QoS(5).reliable();

        camera0_sub.subscribe(this, "/camera0", qos.get_rmw_qos_profile());
        camera1_sub.subscribe(this, "/camera1", qos.get_rmw_qos_profile());

        message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image> policy(10);

        policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.05));

        image_sync = std::make_shared<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image>>>(policy);

        image_sync->connectInput(camera0_sub, camera1_sub);

        image_sync->registerCallback(
            std::bind(
                &StereoProcessing::image_sync_callback,
                this,
                std::placeholders::_1,
                std::placeholders::_2));
    }

private:
    message_filters::Subscriber<sensor_msgs::msg::Image> camera0_sub;
    message_filters::Subscriber<sensor_msgs::msg::Image> camera1_sub;
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image>>> image_sync;

    void image_sync_callback(const sensor_msgs::msg::Image::ConstSharedPtr& camera0_msg, const sensor_msgs::msg::Image::ConstSharedPtr& camera1_msg)
    {
        RCLCPP_INFO(get_logger(), "Received image pair: %u x %u and %u x %u",
            camera0_msg->width, camera0_msg->height, camera1_msg->width, camera1_msg->height);

        
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<StereoProcessing>());
    rclcpp::shutdown();
    return 0;
}
