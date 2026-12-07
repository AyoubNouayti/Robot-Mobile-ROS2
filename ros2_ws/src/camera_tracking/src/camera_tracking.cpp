// [RPI] Camera + colour tracking node
//
// Publishes:
//   /camera/src_frame        sensor_msgs/Image  raw webcam image (bgr8, 320x240)
//   /camera/processed_frame  sensor_msgs/Image  mask of the tracked colour + barycentre (bgr8)
//   /camera/src_xy           std_msgs/String    "cx,cy" barycentre in pixels, "0,0" if nothing detected
// Subscribes:
//   /command/tracking_color  std_msgs/String    preset colour name (Rouge, Vert, Bleu, Jaune, Magenta, Cyan)
//   /command/hsv             std_msgs/String    custom range "hmin,smin,vmin,hmax,smax,vmax" (OpenCV HSV: H 0-179)
//
// Images are only encoded/published when someone subscribes, and use a BEST_EFFORT / depth 1 QoS
// so a slow WiFi link drops old frames instead of queueing them.

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include "cv_bridge/cv_bridge.h"
#include "opencv2/opencv.hpp"

#include <cstdio>
#include <map>
#include <string>

// MUST match w_cam / h_cam in the STM32 firmware (main.c)
static constexpr int FRAME_W = 320;
static constexpr int FRAME_H = 240;
// Minimum number of mask pixels to consider the colour detected
static constexpr double MIN_AREA_PX = 300.0;
// Must match CAM_DEADZONE in the STM32 firmware (drawn on the processed image)
static constexpr int CAM_DEADZONE = 40;

struct ColorRange {
    cv::Scalar lower;
    cv::Scalar upper;
};

class CameraTrackingNode : public rclcpp::Node
{
public:
    CameraTrackingNode() : Node("camera_tracking_node"), current_color_("Bleu")
    {
        this->declare_parameter<int>("device", 0);
        this->declare_parameter<int>("period_ms", 50);
        const int device = this->get_parameter("device").as_int();
        const int period_ms = this->get_parameter("period_ms").as_int();

        initColorRanges();

        auto image_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

        image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/camera/src_frame", image_qos);
        processed_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/camera/processed_frame", image_qos);
        xy_pub_ = this->create_publisher<std_msgs::msg::String>("/camera/src_xy", 10);

        color_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/command/tracking_color", 10,
            std::bind(&CameraTrackingNode::color_callback, this, std::placeholders::_1));
        hsv_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/command/hsv", 10,
            std::bind(&CameraTrackingNode::hsv_callback, this, std::placeholders::_1));

        cap_.open(device);
        if (!cap_.isOpened()) {
            RCLCPP_FATAL(this->get_logger(), "Impossible d'ouvrir la caméra /dev/video%d", device);
            throw std::runtime_error("camera open failed");
        }
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, FRAME_W);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, FRAME_H);
        cap_.set(cv::CAP_PROP_FPS, 20);
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(period_ms),
            std::bind(&CameraTrackingNode::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "Caméra /dev/video%d ouverte, images %dx%d, couleur par défaut : %s",
                    device, FRAME_W, FRAME_H, current_color_.c_str());
    }

private:
    void initColorRanges()
    {
        color_ranges_["Rouge"]   = {cv::Scalar(0, 120, 70),   cv::Scalar(10, 255, 255)};
        color_ranges_["Rouge2"]  = {cv::Scalar(170, 120, 70), cv::Scalar(179, 255, 255)};  // red wraps around H=0
        color_ranges_["Vert"]    = {cv::Scalar(40, 50, 50),   cv::Scalar(80, 255, 255)};
        color_ranges_["Bleu"]    = {cv::Scalar(100, 150, 50), cv::Scalar(130, 255, 255)};
        color_ranges_["Jaune"]   = {cv::Scalar(20, 100, 100), cv::Scalar(30, 255, 255)};
        color_ranges_["Magenta"] = {cv::Scalar(140, 100, 100), cv::Scalar(170, 255, 255)};
        color_ranges_["Cyan"]    = {cv::Scalar(80, 100, 100), cv::Scalar(100, 255, 255)};
        color_ranges_["Perso"]   = color_ranges_["Bleu"];
    }

    void color_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        if (color_ranges_.count(msg->data) && msg->data != "Rouge2") {
            current_color_ = msg->data;
            RCLCPP_INFO(this->get_logger(), "Couleur de tracking : %s", current_color_.c_str());
        } else {
            RCLCPP_WARN(this->get_logger(), "Couleur non reconnue : %s", msg->data.c_str());
        }
    }

    void hsv_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        int v[6];
        if (std::sscanf(msg->data.c_str(), "%d,%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) {
            RCLCPP_WARN(this->get_logger(), "Format HSV invalide (attendu hmin,smin,vmin,hmax,smax,vmax) : %s",
                        msg->data.c_str());
            return;
        }
        color_ranges_["Perso"] = {cv::Scalar(v[0], v[1], v[2]), cv::Scalar(v[3], v[4], v[5])};
        current_color_ = "Perso";
        RCLCPP_INFO(this->get_logger(), "Plage HSV perso : H[%d-%d] S[%d-%d] V[%d-%d]",
                    v[0], v[3], v[1], v[4], v[2], v[5]);
    }

    cv::Mat createColorMask(const cv::Mat& hsv)
    {
        cv::Mat mask;
        if (current_color_ == "Rouge") {
            cv::Mat mask1, mask2;
            cv::inRange(hsv, color_ranges_["Rouge"].lower, color_ranges_["Rouge"].upper, mask1);
            cv::inRange(hsv, color_ranges_["Rouge2"].lower, color_ranges_["Rouge2"].upper, mask2);
            mask = mask1 | mask2;
        } else {
            const ColorRange& r = color_ranges_[current_color_];
            cv::inRange(hsv, r.lower, r.upper, mask);
        }
        // Remove noise and fill small holes
        static const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
        return mask;
    }

    void timer_callback()
    {
        cv::Mat frame;
        if (!cap_.read(frame) || frame.empty()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Image vide capturée !");
            return;
        }
        // The camera may ignore the requested resolution: force it so coordinates match the STM32
        if (frame.cols != FRAME_W || frame.rows != FRAME_H) {
            cv::resize(frame, frame, cv::Size(FRAME_W, FRAME_H));
        }

        std_msgs::msg::Header header;
        header.stamp = this->now();
        header.frame_id = "camera";

        if (image_pub_->get_subscription_count() > 0) {
            image_pub_->publish(*cv_bridge::CvImage(header, "bgr8", frame).toImageMsg());
        }

        // --- Image processing: barycentre of the selected colour ---
        cv::Mat hsv;
        cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
        cv::Mat mask = createColorMask(hsv);
        cv::Moments m = cv::moments(mask, true);   // m00 = number of white pixels

        std_msgs::msg::String xy_msg;
        bool detected = m.m00 > MIN_AREA_PX;
        int cx = 0, cy = 0;
        if (detected) {
            cx = static_cast<int>(m.m10 / m.m00);
            cy = static_cast<int>(m.m01 / m.m00);
            // (0,0) is reserved for "no detection"
            if (cx == 0 && cy == 0) cx = 1;
            xy_msg.data = std::to_string(cx) + "," + std::to_string(cy);
        } else {
            xy_msg.data = "0,0";
        }
        xy_pub_->publish(xy_msg);

        if (processed_pub_->get_subscription_count() > 0) {
            cv::Mat processed;
            frame.copyTo(processed, mask);   // keep only the detected colour
            // Dead zone used by the STM32 to decide "go forward"
            cv::line(processed, {FRAME_W / 2 - CAM_DEADZONE, 0}, {FRAME_W / 2 - CAM_DEADZONE, FRAME_H},
                     cv::Scalar(255, 255, 255), 1);
            cv::line(processed, {FRAME_W / 2 + CAM_DEADZONE, 0}, {FRAME_W / 2 + CAM_DEADZONE, FRAME_H},
                     cv::Scalar(255, 255, 255), 1);
            if (detected) {
                cv::circle(processed, {cx, cy}, 12, cv::Scalar(0, 0, 255), 2);
                cv::drawMarker(processed, {cx, cy}, cv::Scalar(0, 255, 0), cv::MARKER_CROSS, 20, 2);
            }
            cv::putText(processed, current_color_ + (detected ? " (" + xy_msg.data + ")" : " : rien"),
                        {5, 15}, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 255, 255), 1);
            processed_pub_->publish(*cv_bridge::CvImage(header, "bgr8", processed).toImageMsg());
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Tracking %s : %s",
                             current_color_.c_str(), detected ? xy_msg.data.c_str() : "pas de détection");
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr processed_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr xy_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr color_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr hsv_sub_;
    cv::VideoCapture cap_;

    std::string current_color_;
    std::map<std::string, ColorRange> color_ranges_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<CameraTrackingNode>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("camera_tracking"), "%s", e.what());
    }
    rclcpp::shutdown();
    return 0;
}
