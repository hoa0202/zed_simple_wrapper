#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include <sl/Camera.hpp>
#include <opencv2/opencv.hpp>

class ZedSimpleNode : public rclcpp::Node
{
public:
    ZedSimpleNode() : Node("zed_simple_node")
    {
        // Parameters
        this->declare_parameter("resolution", "HD720");
        this->declare_parameter("fps", 30);
        this->declare_parameter("depth_mode", "NEURAL");
        this->declare_parameter("camera_name", "zed");

        std::string resolution = this->get_parameter("resolution").as_string();
        int fps = this->get_parameter("fps").as_int();
        std::string depth_mode = this->get_parameter("depth_mode").as_string();
        camera_name_ = this->get_parameter("camera_name").as_string();

        // Frame IDs
        frame_camera_link_ = camera_name_ + "_camera_link";
        frame_camera_center_ = camera_name_ + "_camera_center";
        frame_left_camera_ = camera_name_ + "_left_camera_frame";
        frame_left_optical_ = camera_name_ + "_left_camera_optical_frame";

        // Initialize ZED camera
        sl::InitParameters init_params;
        init_params.camera_resolution = parseResolution(resolution);
        init_params.camera_fps = fps;
        init_params.depth_mode = parseDepthMode(depth_mode);
        init_params.coordinate_units = sl::UNIT::METER;
        init_params.depth_minimum_distance = 0.3f;
        init_params.depth_maximum_distance = 20.0f;
        init_params.camera_disable_self_calib = false;
        init_params.enable_image_enhancement = true;

        sl::ERROR_CODE err = zed_.open(init_params);
        if (err != sl::ERROR_CODE::SUCCESS) {
            RCLCPP_FATAL(this->get_logger(), "Failed to open ZED camera: %s", sl::toString(err).c_str());
            rclcpp::shutdown();
            return;
        }

        // Get camera info
        auto cam_info = zed_.getCameraInformation();
        auto left_cam = cam_info.camera_configuration.calibration_parameters.left_cam;
        
        img_width_ = cam_info.camera_configuration.resolution.width;
        img_height_ = cam_info.camera_configuration.resolution.height;

        // Setup camera info message (optical frame)
        camera_info_msg_.header.frame_id = frame_left_optical_;
        camera_info_msg_.width = img_width_;
        camera_info_msg_.height = img_height_;
        camera_info_msg_.distortion_model = "plumb_bob";
        
        camera_info_msg_.d = {
            left_cam.disto[0], left_cam.disto[1], 
            left_cam.disto[2], left_cam.disto[3], 
            left_cam.disto[4]
        };
        
        camera_info_msg_.k = {
            left_cam.fx, 0.0, left_cam.cx,
            0.0, left_cam.fy, left_cam.cy,
            0.0, 0.0, 1.0
        };
        
        camera_info_msg_.r = {
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        };
        
        camera_info_msg_.p = {
            left_cam.fx, 0.0, left_cam.cx, 0.0,
            0.0, left_cam.fy, left_cam.cy, 0.0,
            0.0, 0.0, 1.0, 0.0
        };

        // Publishers
        rgb_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/zed/zed_node/rgb/image_rect_color", 10);
        depth_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/zed/zed_node/depth/depth_registered", 10);
        camera_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/zed/zed_node/rgb/camera_info", 10);

        // Static TF broadcaster
        static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        publishStaticTransforms();

        // Allocate ZED mats
        rgb_mat_.alloc(img_width_, img_height_, sl::MAT_TYPE::U8_C4, sl::MEM::CPU);
        depth_mat_.alloc(img_width_, img_height_, sl::MAT_TYPE::F32_C1, sl::MEM::CPU);

        // Timer for grab loop
        double period_ms = 1000.0 / fps;
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(period_ms)),
            std::bind(&ZedSimpleNode::grabCallback, this)
        );

        RCLCPP_INFO(this->get_logger(), "ZED Simple Node started - %dx%d @ %d fps", 
                    img_width_, img_height_, fps);
    }

    ~ZedSimpleNode()
    {
        zed_.close();
    }

private:
    void publishStaticTransforms()
    {
        auto now = this->get_clock()->now();
        std::vector<geometry_msgs::msg::TransformStamped> transforms;

        // Transform 1: camera_link -> camera_center
        geometry_msgs::msg::TransformStamped t1;
        t1.header.stamp = now;
        t1.header.frame_id = frame_camera_link_;
        t1.child_frame_id = frame_camera_center_;
        t1.transform.translation.x = 0.0;
        t1.transform.translation.y = 0.0;
        t1.transform.translation.z = 0.015;
        t1.transform.rotation.x = 0.0;
        t1.transform.rotation.y = 0.0;
        t1.transform.rotation.z = 0.0;
        t1.transform.rotation.w = 1.0;
        transforms.push_back(t1);

        // Transform 2: camera_center -> left_camera_frame
        geometry_msgs::msg::TransformStamped t2;
        t2.header.stamp = now;
        t2.header.frame_id = frame_camera_center_;
        t2.child_frame_id = frame_left_camera_;
        t2.transform.translation.x = -0.01;
        t2.transform.translation.y = 0.06;
        t2.transform.translation.z = 0.0;
        t2.transform.rotation.x = 0.0;
        t2.transform.rotation.y = 0.0;
        t2.transform.rotation.z = 0.0;
        t2.transform.rotation.w = 1.0;
        transforms.push_back(t2);

        // Transform 3: left_camera_frame -> left_camera_optical_frame
        // Rotation: 90° around Z then -90° around X (camera optical convention)
        geometry_msgs::msg::TransformStamped t3;
        t3.header.stamp = now;
        t3.header.frame_id = frame_left_camera_;
        t3.child_frame_id = frame_left_optical_;
        t3.transform.translation.x = 0.0;
        t3.transform.translation.y = 0.0;
        t3.transform.translation.z = 0.0;
        t3.transform.rotation.x = 0.5;
        t3.transform.rotation.y = -0.5;
        t3.transform.rotation.z = 0.5;
        t3.transform.rotation.w = -0.5;
        transforms.push_back(t3);

        static_tf_broadcaster_->sendTransform(transforms);
        RCLCPP_INFO(this->get_logger(), "Published static transforms");
    }

    void grabCallback()
    {
        if (zed_.grab() != sl::ERROR_CODE::SUCCESS) {
            return;
        }

        auto now = this->get_clock()->now();

        // Get RGB image (BGRA from ZED)
        zed_.retrieveImage(rgb_mat_, sl::VIEW::LEFT, sl::MEM::CPU);
        
        // Get depth map
        zed_.retrieveMeasure(depth_mat_, sl::MEASURE::DEPTH, sl::MEM::CPU);

        // Convert and publish RGB
        cv::Mat bgra(img_height_, img_width_, CV_8UC4, rgb_mat_.getPtr<sl::uchar1>(sl::MEM::CPU));
        cv::Mat bgr;
        cv::cvtColor(bgra, bgr, cv::COLOR_BGRA2BGR);
        
        auto rgb_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", bgr).toImageMsg();
        rgb_msg->header.stamp = now;
        rgb_msg->header.frame_id = frame_left_optical_;
        rgb_pub_->publish(*rgb_msg);

        // Publish depth (32FC1 in meters)
        cv::Mat depth(img_height_, img_width_, CV_32FC1, depth_mat_.getPtr<sl::float1>(sl::MEM::CPU));
        
        auto depth_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "32FC1", depth).toImageMsg();
        depth_msg->header.stamp = now;
        depth_msg->header.frame_id = frame_left_optical_;
        depth_pub_->publish(*depth_msg);

        // Publish camera info
        camera_info_msg_.header.stamp = now;
        camera_info_pub_->publish(camera_info_msg_);
    }

    sl::RESOLUTION parseResolution(const std::string& res)
    {
        if (res == "HD2K") return sl::RESOLUTION::HD2K;
        if (res == "HD1080") return sl::RESOLUTION::HD1080;
        if (res == "HD720") return sl::RESOLUTION::HD720;
        if (res == "VGA") return sl::RESOLUTION::VGA;
        return sl::RESOLUTION::HD720;
    }

    sl::DEPTH_MODE parseDepthMode(const std::string& mode)
    {
        if (mode == "NONE") return sl::DEPTH_MODE::NONE;
        if (mode == "PERFORMANCE") return sl::DEPTH_MODE::PERFORMANCE;
        if (mode == "QUALITY") return sl::DEPTH_MODE::QUALITY;
        if (mode == "ULTRA") return sl::DEPTH_MODE::ULTRA;
        if (mode == "NEURAL") return sl::DEPTH_MODE::NEURAL;
        return sl::DEPTH_MODE::NEURAL;
    }

    sl::Camera zed_;
    sl::Mat rgb_mat_;
    sl::Mat depth_mat_;
    
    int img_width_;
    int img_height_;
    std::string camera_name_;
    std::string frame_camera_link_;
    std::string frame_camera_center_;
    std::string frame_left_camera_;
    std::string frame_left_optical_;
    
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ZedSimpleNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
