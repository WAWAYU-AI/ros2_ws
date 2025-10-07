/**
 * @file hik_camera_node.cpp
 * @brief An industrial-grade, high-performance, and robust ROS 2 driver for Hikvision cameras with FPS monitoring.
 * @version 2.2 (Enhanced with real-time FPS output)
 */

#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <camera_info_manager/camera_info_manager.hpp>
#include "MvCameraControl.h" // Hikvision SDK Header

#include <string>
#include <atomic>
#include <vector>
#include <mutex>
#include <stdexcept>
#include <filesystem>
#include <ament_index_cpp/get_package_share_directory.hpp>

void PrintCameraError(rclcpp::Logger logger, int error_code, const std::string& operation) {
    if (error_code != MV_OK) {
        RCLCPP_ERROR(logger, "%s failed with error code: [0x%x]", operation.c_str(), error_code);
    }
}

class HikCameraNode : public rclcpp::Node
{
public:
    HikCameraNode() : Node("hik_camera_node")
    {
        RCLCPP_INFO(this->get_logger(), "Starting Hikvision Camera Node (v2.2 with FPS monitor)...");

        this->declare_parameter<int>("width", 640);
        this->declare_parameter<int>("height", 480);
        this->declare_parameter<std::string>("camera_topic_name", "image_raw");
        this->declare_parameter<double>("exposure_time", 8000.0);
        this->declare_parameter<double>("gain", 5.0);
        this->declare_parameter<std::string>("pixel_format", "BayerRG8");
        this->declare_parameter<std::string>("frame_id", "camera_link");
        this->declare_parameter<std::string>("camera_info_url", "");
        this->declare_parameter<int>("sdk_buffer_count", 8);
        this->declare_parameter<bool>("frame_rate_enable", true);
        this->declare_parameter<double>("frame_rate", 180.0);

        last_image_timestamp_.store(this->get_clock()->now().nanoseconds());

        // --- Resolve camera_info_url ---
        std::string camera_info_url = this->get_parameter("camera_info_url").as_string();

        if (camera_info_url.empty()) {
            try {
                const std::string pkg_share = ament_index_cpp::get_package_share_directory("my_hik_camera");
                const std::filesystem::path candidate = std::filesystem::path(pkg_share) / "config" / "hik_camera.yaml";
                if (std::filesystem::exists(candidate)) {
                    camera_info_url = std::string("file://") + candidate.string();
                    RCLCPP_INFO(this->get_logger(), "No camera_info_url param provided — using package config: %s", camera_info_url.c_str());
                } else {
                    RCLCPP_WARN(this->get_logger(), "No camera_info_url param provided and package config/hik_camera.yaml not found.");
                }
            } catch (const std::exception &ex) {
                RCLCPP_WARN(this->get_logger(), "Failed to query package share directory: %s", ex.what());
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "Using camera_info_url param: %s", camera_info_url.c_str());
        }

        if (!connectAndConfigureCamera(camera_info_url)) {
            is_initialized_successfully_ = false;
            return;
        }

        std::string topic_name = this->get_parameter("camera_topic_name").as_string();
        image_pub_ = image_transport::create_publisher(this, topic_name);
        info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(topic_name + "/camera_info", 10);
        cinfo_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(this, "hik_camera", camera_info_url);

        parameters_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&HikCameraNode::parameters_callback, this, std::placeholders::_1));
        health_check_timer_ = this->create_wall_timer(
            std::chrono::seconds(2), std::bind(&HikCameraNode::health_check_callback, this));

        is_initialized_successfully_ = true;
    }

    ~HikCameraNode() {
        disconnectCamera();
    }

    bool isOK() const { return is_initialized_successfully_; }

private:
    static void __stdcall ImageCallback(unsigned char * pData, MV_FRAME_OUT_INFO_EX* pFrameInfo, void* pUser) {
        if (pFrameInfo && pUser) {
            HikCameraNode* node = static_cast<HikCameraNode*>(pUser);
            if (node->is_connected_ && !node->is_reconfiguring_) {
                node->publish_image(pData, pFrameInfo);
            }
        }
    }

    void publish_image(unsigned char* pData, MV_FRAME_OUT_INFO_EX* pFrameInfo) {
        last_image_timestamp_.store(this->get_clock()->now().nanoseconds());
        
        std_msgs::msg::Header header;
        header.stamp = rclcpp::Time(last_image_timestamp_.load());
        header.frame_id = this->get_parameter("frame_id").as_string();
        
        std::string encoding = "mono8";
        int type = CV_8UC1;
        if (pFrameInfo->enPixelType == PixelType_Gvsp_BayerRG8) {
            encoding = "bayer_rggb8";
        } else if (pFrameInfo->enPixelType == PixelType_Gvsp_Mono8) {
            encoding = "mono8";
        } else if (pFrameInfo->enPixelType == PixelType_Gvsp_BGR8_Packed) {
            encoding = "bgr8"; type = CV_8UC3;
        } else {
            RCLCPP_WARN_ONCE(this->get_logger(), "Received unsupported pixel format: 0x%lx", pFrameInfo->enPixelType);
            return;
        }
        
        cv::Mat image(pFrameInfo->nHeight, pFrameInfo->nWidth, type, pData);
        auto img_msg = cv_bridge::CvImage(header, encoding, image).toImageMsg();
        image_pub_.publish(std::move(img_msg));

        if (cinfo_manager_->isCalibrated()) {
            auto ci_msg = std::make_unique<sensor_msgs::msg::CameraInfo>(cinfo_manager_->getCameraInfo());
            ci_msg->header = header;
            info_pub_->publish(std::move(*ci_msg));
        }
    }

    bool connectAndConfigureCamera(const std::string & camera_info_url) {
        std::lock_guard<std::mutex> lock(reconfig_mutex_);
        memset(&device_list_, 0, sizeof(device_list_));
        if (MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list_) != MV_OK || device_list_.nDeviceNum == 0) {
            RCLCPP_ERROR(this->get_logger(), "No Hikvision camera found!");
            return false;
        }
        if (MV_CC_CreateHandle(&handle_, device_list_.pDeviceInfo[0]) != MV_OK) return false;
        if (MV_CC_OpenDevice(handle_) != MV_OK) { MV_CC_DestroyHandle(handle_); handle_ = nullptr; return false; }
        
        RCLCPP_INFO(this->get_logger(), "--- Starting Camera Configuration ---");
        int width = this->get_parameter("width").as_int();
        int height = this->get_parameter("height").as_int();
        PrintCameraError(this->get_logger(), MV_CC_SetIntValue(handle_, "Width", width), "Set Width");
        PrintCameraError(this->get_logger(), MV_CC_SetIntValue(handle_, "Height", height), "Set Height");
        RCLCPP_INFO(this->get_logger(), "Resolution set to %dx%d", width, height);

        applyAllParameters();
        if (device_list_.pDeviceInfo[0]->nTLayerType == MV_GIGE_DEVICE) {
            int nPacketSize = MV_CC_GetOptimalPacketSize(handle_);
            if (nPacketSize > 0) MV_CC_SetIntValue(handle_, "GevSCPSPacketSize", nPacketSize);
            MV_CC_SetIntValue(handle_, "GevSCPD", 0);
        }
        MV_CC_SetImageNodeNum(handle_, this->get_parameter("sdk_buffer_count").as_int());
        if (MV_CC_RegisterImageCallBackEx(handle_, ImageCallback, this) != MV_OK) return false;
        if (MV_CC_StartGrabbing(handle_) != MV_OK) return false;
        
        is_connected_ = true;
        last_image_timestamp_.store(this->get_clock()->now().nanoseconds());
        RCLCPP_INFO(this->get_logger(), "Camera connected and grabbing (callback mode).");

        if (!camera_info_url.empty()) {
            RCLCPP_INFO(this->get_logger(), "camera calibration URL: %s", camera_info_url.c_str());
        } else {
            RCLCPP_INFO(this->get_logger(), "using default calibration URL");
        }

        // --- 启动 FPS 输出定时器 ---
        fps_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&HikCameraNode::printCameraFPS, this)
        );

        return true;
    }

    void disconnectCamera() {
        std::lock_guard<std::mutex> lock(reconfig_mutex_);
        is_connected_ = false;
        if (handle_) {
            MV_CC_StopGrabbing(handle_);
            MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
        }
    }

    // [V3] Heartbeat watchdog
    void health_check_callback() {
        if (is_connected_) {
            rcl_time_point_value_t now_ns = this->get_clock()->now().nanoseconds();
            rcl_time_point_value_t last_image_ns = last_image_timestamp_.load();
            rcl_duration_value_t diff_ns = now_ns - last_image_ns;

            if (diff_ns > 3'000'000'000L) {
                RCLCPP_ERROR(this->get_logger(), "Did not receive an image for %.1f seconds. Assuming disconnection.", diff_ns / 1e9);
                is_connected_ = false;
            }
        } else if (rclcpp::ok()) {
            RCLCPP_WARN(this->get_logger(), "Camera is marked as disconnected. Attempting to reconnect...");
            disconnectCamera();
            if (connectAndConfigureCamera("")) {
                RCLCPP_INFO(this->get_logger(), "Camera reconnected successfully!");
                fps_timer_ = this->create_wall_timer(
                    std::chrono::seconds(1),
                    std::bind(&HikCameraNode::printCameraFPS, this)
                );
            }
        }
    }

    void applyAllParameters() {
        MV_CC_SetFloatValue(handle_, "ExposureTime", this->get_parameter("exposure_time").as_double());
        MV_CC_SetFloatValue(handle_, "Gain", this->get_parameter("gain").as_double());
        MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", this->get_parameter("frame_rate_enable").as_bool());
        MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", this->get_parameter("frame_rate").as_double());
        setPixelFormat(this->get_parameter("pixel_format").as_string());
        RCLCPP_INFO(this->get_logger(), "All initial parameters applied.");
    }
    
    bool setPixelFormat(const std::string& format) {
        int nRet = MV_CC_SetEnumValueByString(handle_, "PixelFormat", format.c_str());
        PrintCameraError(this->get_logger(), nRet, "Set PixelFormat to " + format);
        return nRet == MV_OK;
    }

    // --- 实时帧率输出函数 ---
    void printCameraFPS() {
        if (!handle_ || !is_connected_) return;

        MVCC_FLOATVALUE frameRateValue = {0};
        int nRet = MV_CC_GetFrameRate(handle_, &frameRateValue);
        if (nRet == MV_OK) {
            RCLCPP_INFO(this->get_logger(), "📸 Current Camera FPS: %.2f", frameRateValue.fCurValue);
        } else {
            RCLCPP_WARN(this->get_logger(), "⚠️ Failed to read camera FPS (error=0x%x)", nRet);
        }
    }

    rcl_interfaces::msg::SetParametersResult parameters_callback(
        const std::vector<rclcpp::Parameter> &parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        std::lock_guard<std::mutex> lock(reconfig_mutex_);
        is_reconfiguring_ = true;
        for (const auto &param : parameters) {
            std::string name = param.get_name();
            if (name == "pixel_format") {
                MV_CC_StopGrabbing(handle_);
                if (!setPixelFormat(param.as_string())) { result.successful = false; result.reason = "Failed to set pixel format"; }
                MV_CC_StartGrabbing(handle_);
            } else if (name == "exposure_time") { MV_CC_SetFloatValue(handle_, "ExposureTime", param.as_double());
            } else if (name == "gain") { MV_CC_SetFloatValue(handle_, "Gain", param.as_double());
            } else if (name == "frame_rate_enable") { MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", param.as_bool());
            } else if (name == "frame_rate") { MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", param.as_double());
            } else if (name == "width" || name == "height") {
                RCLCPP_WARN(this->get_logger(), "Resolution cannot be changed at runtime. Please restart the node.");
                result.successful = false; result.reason = "Resolution is a startup parameter only.";
            }
        }
        is_reconfiguring_ = false;
        return result;
    }

private:
    image_transport::Publisher image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
    std::shared_ptr<camera_info_manager::CameraInfoManager> cinfo_manager_;
    OnSetParametersCallbackHandle::SharedPtr parameters_callback_handle_;
    rclcpp::TimerBase::SharedPtr health_check_timer_;
    rclcpp::TimerBase::SharedPtr fps_timer_; // <--- 新增定时器

    bool is_initialized_successfully_ = false;
    std::atomic<bool> is_connected_{false};
    std::atomic<bool> is_reconfiguring_{false};
    std::mutex reconfig_mutex_;
    void* handle_ = nullptr;
    MV_CC_DEVICE_INFO_LIST device_list_;
    std::atomic<rcl_time_point_value_t> last_image_timestamp_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<HikCameraNode>();
    if (node->isOK()) { rclcpp::spin(node); } 
    else { RCLCPP_ERROR(node->get_logger(), "Initialization failed, node will not spin."); }
    rclcpp::shutdown();
    return 0;
}

