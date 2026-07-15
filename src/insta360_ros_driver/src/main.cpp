#include <iostream>
#include <thread>
#include <string>
#include <vector>
#include <atomic>
#include <cstdint>
#include <chrono>
#include <unordered_map>

#include <camera/camera.h>
#include <camera/photography_settings.h>
#include <camera/device_discovery.h>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace {
enum class StreamMode {
    Preview,
    CameraSdkLive,
};

bool ParseStreamMode(const std::string& name, StreamMode& mode) {
    if (name == "preview") {
        mode = StreamMode::Preview;
        return true;
    }
    if (name == "camera_sdk_live") {
        mode = StreamMode::CameraSdkLive;
        return true;
    }
    return false;
}

bool ParseExposureMode(const std::string& name, ins_camera::PhotographyOptions_ExposureMode& mode) {
    static const std::unordered_map<std::string, ins_camera::PhotographyOptions_ExposureMode> kModes = {
        {"AUTO", ins_camera::AUTO},
        {"ISO_PRIORITY", ins_camera::ISO_PRIORITY},
        {"SHUTTER_PRIORITY", ins_camera::SHUTTER_PRIORITY},
        {"MANUAL", ins_camera::MANUAL},
        {"ADAPTIVE", ins_camera::ADAPTIVE},
        {"FULL_AUTO", ins_camera::FULL_AUTO},
    };
    const auto match = kModes.find(name);
    if (match == kModes.end()) {
        return false;
    }
    mode = match->second;
    return true;
}

bool ParseWhiteBalance(const std::string& name, ins_camera::PhotographyOptions_WhiteBalance& wb) {
    static const std::unordered_map<std::string, ins_camera::PhotographyOptions_WhiteBalance> kModes = {
        {"WB_AUTO", ins_camera::WB_AUTO},
        {"AUTO", ins_camera::WB_AUTO},
        {"WB_2700K", ins_camera::WB_2700K},
        {"2700K", ins_camera::WB_2700K},
        {"WB_4000K", ins_camera::WB_4000K},
        {"4000K", ins_camera::WB_4000K},
        {"WB_5000K", ins_camera::WB_5000K},
        {"5000K", ins_camera::WB_5000K},
        {"WB_6500K", ins_camera::WB_6500K},
        {"6500K", ins_camera::WB_6500K},
        {"WB_7500K", ins_camera::WB_7500K},
        {"7500K", ins_camera::WB_7500K},
    };
    const auto match = kModes.find(name);
    if (match == kModes.end()) {
        return false;
    }
    wb = match->second;
    return true;
}

bool ParseVideoResolution(const std::string& name, ins_camera::VideoResolution& resolution) {
    static const std::unordered_map<std::string, ins_camera::VideoResolution> kResolutions = {
        {"RES_3840_1920P30", ins_camera::VideoResolution::RES_3840_1920P30},
        {"RES_2560_1280P30", ins_camera::VideoResolution::RES_2560_1280P30},
        {"RES_1152_1152P30", ins_camera::VideoResolution::RES_1152_1152P30},
        {"RES_1920_960P30", ins_camera::VideoResolution::RES_1920_960P30},
        {"RES_1440_720P30", ins_camera::VideoResolution::RES_1440_720P30},

        // Experimental SDK modes. Whether these work for live streaming is
        // enforced by the camera firmware and SDK at StartLiveStreaming().
        {"RES_3840_3840P30", ins_camera::VideoResolution::RES_3840_3840P30},
        {"RES_3840_3840P25", ins_camera::VideoResolution::RES_3840_3840P25},
        {"RES_3840_3840P24", ins_camera::VideoResolution::RES_3840_3840P24},
        {"RES_2880_2880P60", ins_camera::VideoResolution::RES_2880_2880P60},
        {"RES_2880_2880P50", ins_camera::VideoResolution::RES_2880_2880P50},
        {"RES_2880_2880P30", ins_camera::VideoResolution::RES_2880_2880P30},
        {"RES_2880_2880P60_PLUS", ins_camera::VideoResolution::RES_2880_2880P60_PLUS},
        {"RES_2880_2880P50_PLUS", ins_camera::VideoResolution::RES_2880_2880P50_PLUS},
        {"RES_2880_2880P30_PLUS", ins_camera::VideoResolution::RES_2880_2880P30_PLUS},
        {"RES_3840_1920P120", ins_camera::VideoResolution::RES_3840_1920P120},
        {"RES_3840_1920P100", ins_camera::VideoResolution::RES_3840_1920P100},
        {"RES_3840_1920P60", ins_camera::VideoResolution::RES_3840_1920P60},
        {"RES_3840_1920P50", ins_camera::VideoResolution::RES_3840_1920P50},
        {"RES_3840_1920P48", ins_camera::VideoResolution::RES_3840_1920P48},
        {"RES_3040_760P240", ins_camera::VideoResolution::RES_3040_760P240},
        {"RES_5760_1440P120", ins_camera::VideoResolution::RES_5760_1440P120},
        {"RES_8KP30", ins_camera::VideoResolution::RES_8KP30},
        {"RES_8KP25", ins_camera::VideoResolution::RES_8KP25},
        {"RES_8KP24", ins_camera::VideoResolution::RES_8KP24},
        {"RES_57K_PLUSP30", ins_camera::VideoResolution::RES_57K_PLUSP30},
        {"RES_57KP60", ins_camera::VideoResolution::RES_57KP60},
        {"RES_57KP50", ins_camera::VideoResolution::RES_57KP50},
        {"RES_57KP48", ins_camera::VideoResolution::RES_57KP48},
        {"RES_57KP30", ins_camera::VideoResolution::RES_57KP30},
        {"RES_4KP120", ins_camera::VideoResolution::RES_3840_1920P120},
        {"RES_4KP100", ins_camera::VideoResolution::RES_4KP100},
        {"RES_4KP60", ins_camera::VideoResolution::RES_4KP60},
        {"RES_4KP50", ins_camera::VideoResolution::RES_4KP50},
        {"RES_4KP48", ins_camera::VideoResolution::RES_4KP48},
        {"RES_4KP30", ins_camera::VideoResolution::RES_4KP30},
    };

    const auto match = kResolutions.find(name);
    if (match == kResolutions.end()) {
        return false;
    }

    resolution = match->second;
    return true;
}

uint32_t MbpsToBitsPerSecond(double mbps) {
    if (mbps <= 0.0) {
        return 0;
    }
    return static_cast<uint32_t>(mbps * 1024.0 * 1024.0);
}

const char* VideoEncodeTypeName(ins_camera::VideoEncodeType type) {
    switch (type) {
        case ins_camera::VideoEncodeType::H264:
            return "H264";
        case ins_camera::VideoEncodeType::H265:
            return "H265";
        default:
            return "Unknown";
    }
}

const char* StreamModeName(StreamMode mode) {
    switch (mode) {
        case StreamMode::Preview:
            return "SDK preview stream";
        case StreamMode::CameraSdkLive:
            return "Camera SDK live stream";
        default:
            return "Unknown stream";
    }
}
} // namespace

class TestStreamDelegate : public ins_camera::StreamDelegate {
private:
    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    std::unordered_map<int, int> stream_log_counts_;
    int selected_stream_index_ = 0;

public:
    TestStreamDelegate(const std::shared_ptr<rclcpp::Node>& node, int selected_stream_index) 
        : node_(node), selected_stream_index_(selected_stream_index) {
        // Publisher for the compressed H.264 video stream
        compressed_pub_ = node_->create_publisher<sensor_msgs::msg::CompressedImage>(
            "/dual_fisheye/image/compressed", 
            rclcpp::QoS(200)
        );

        // Publisher for IMU data (remains the same)
        imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", rclcpp::SensorDataQoS());
        RCLCPP_INFO(node_->get_logger(), "Publisher for compressed images and IMU created.");
        RCLCPP_INFO(node_->get_logger(), "Publishing video stream_index=%d", selected_stream_index_);
    }

    virtual ~TestStreamDelegate() {}

    size_t compressed_subscription_count() const {
        if (!compressed_pub_) {
            return 0;
        }
        return compressed_pub_->get_subscription_count() + compressed_pub_->get_intra_process_subscription_count();
    }

    void OnAudioData(const uint8_t* data, size_t size, int64_t timestamp) override {
        (void)data;
        (void)size;
        (void)timestamp;
    }

    void OnVideoData(const uint8_t* data, size_t size, int64_t timestamp, uint8_t streamType, int stream_index) override {
        (void)timestamp;

        auto& log_count = stream_log_counts_[stream_index];
        if (log_count < 5) {
            RCLCPP_INFO(
                node_->get_logger(),
                "Video callback: stream_index=%d streamType=%u packet_size=%zu",
                stream_index,
                static_cast<unsigned int>(streamType),
                size);
            ++log_count;
        }

        if (stream_index == selected_stream_index_ && size > 0 && compressed_pub_) {
            auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();

            // Set the header
            msg->header.stamp = node_->get_clock()->now();
            msg->header.frame_id = "camera_frame";

            // Set the format to H.264
            // The subscriber will need to know this to select the correct decoder.
            msg->format = "h264";

            // Copy the compressed video data directly into the message
            msg->data.assign(data, data + size);

            compressed_pub_->publish(std::move(msg));
        }
    }

    void OnGyroData(const std::vector<ins_camera::GyroData>& data) override {
        for (const auto& gyro : data) {
            auto msg = std::make_unique<sensor_msgs::msg::Imu>();
            msg->header.stamp = node_->get_clock()->now();
            msg->header.frame_id = "imu_frame";
            msg->angular_velocity.x = gyro.gx;
            msg->angular_velocity.y = gyro.gy;
            msg->angular_velocity.z = gyro.gz;
            
            msg->linear_acceleration.x = gyro.ax * 9.80665;
            msg->linear_acceleration.y = gyro.ay * 9.80665;
            msg->linear_acceleration.z = gyro.az * 9.80665;

            msg->orientation.x = 0.0;
            msg->orientation.y = 0.0;
            msg->orientation.z = 0.0;
            msg->orientation.w = 1.0; // Neutral orientation
            msg->orientation_covariance[0] = -1.0; // No orientation data available

            for (int i = 0; i < 9; i++)
            {
                msg->angular_velocity_covariance[i] = 0;
                msg->linear_acceleration_covariance[i] = 0;
            }
            imu_pub_->publish(std::move(msg));
        }
    }

    void OnExposureData(const ins_camera::ExposureData& data) override {
        (void)data;
    }
};

class CameraWrapper {
private:
    std::shared_ptr<ins_camera::Camera> cam;
    std::shared_ptr<rclcpp::Node> node_;
    ins_camera::CameraType camera_type_ = ins_camera::CameraType::Unknown;

public:
    CameraWrapper(const std::shared_ptr<rclcpp::Node>& node) : node_(node) {
        node_->declare_parameter<std::string>("stream_mode", "camera_sdk_live");
        node_->declare_parameter<std::string>("video_resolution", "RES_2560_1280P30");
        node_->declare_parameter<double>("video_bitrate_mbps", 12.0);
        node_->declare_parameter<double>("sdk_live_capture_bitrate_mbps", 0.0);
        node_->declare_parameter<std::string>("lrv_video_resolution", "RES_1440_720P30");
        node_->declare_parameter<double>("lrv_video_bitrate_mbps", 1.0);
        node_->declare_parameter<bool>("using_lrv", false);
        node_->declare_parameter<bool>("enable_audio", false);
        node_->declare_parameter<bool>("enable_gyro", true);
        node_->declare_parameter<int>("video_stream_index", 0);
        node_->declare_parameter<int>("camera_service_port", 18080);
        node_->declare_parameter<bool>("wait_for_video_subscribers", true);
        node_->declare_parameter<double>("wait_for_video_subscribers_timeout_sec", 8.0);
        node_->declare_parameter<std::string>("camera_white_balance", "");
        node_->declare_parameter<std::string>("camera_exposure_mode", "");
        node_->declare_parameter<int>("camera_iso", 0);
        node_->declare_parameter<double>("camera_shutter_speed", 0.0);
        node_->declare_parameter<int>("camera_ev_bias", 0);
        node_->declare_parameter<int>("camera_video_iso_top_limit", 0);
        node_->declare_parameter<bool>("dump_camera_offset", false);
    }

    ~CameraWrapper() {
        if (cam) {
            cam->Close();
        }
    }

    int run_camera() {
        ins_camera::DeviceDiscovery discovery;
        auto list = discovery.GetAvailableDevices();
        if (list.empty()) {
            RCLCPP_ERROR(node_->get_logger(), "No available camera devices found.");
            return -1;
        }

        camera_type_ = list[0].camera_type;
        cam = std::make_shared<ins_camera::Camera>(list[0].info);
        const int service_port = node_->get_parameter("camera_service_port").as_int();
        if (service_port > 0) {
            RCLCPP_INFO(node_->get_logger(), "Setting Camera SDK service port: %d", service_port);
            cam->SetServicePort(service_port);
        }
        if (!cam->Open()) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to open camera.");
            return -1;
        }
        RCLCPP_INFO(node_->get_logger(), "Camera opened successfully.");
        discovery.FreeDeviceDescriptors(list);

        auto start = time(NULL);

        uint64_t utc_time = static_cast<uint64_t>(start);
        uint32_t offset_time = 0; //no offset from UTC

        cam->SyncLocalTimeToCamera(utc_time,offset_time);

        const std::string stream_mode_name = node_->get_parameter("stream_mode").as_string();
        StreamMode stream_mode;
        if (!ParseStreamMode(stream_mode_name, stream_mode)) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Unsupported stream_mode parameter: %s. Expected 'preview' or 'camera_sdk_live'.",
                stream_mode_name.c_str());
            return -1;
        }

        if (stream_mode == StreamMode::CameraSdkLive && !configure_camera_sdk_live_mode()) {
            return -1;
        }

        return start_live_stream(stream_mode);
    }

private:
    bool configure_camera_sdk_live_mode() {
        if (camera_type_ < ins_camera::CameraType::Insta360X4) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "stream_mode=camera_sdk_live requires VIDEO_LIVEVIEW, which the SDK example marks for X4/X5. "
                "Detected camera type enum=%d.",
                static_cast<int>(camera_type_));
            return false;
        }

        const std::string video_resolution_name = node_->get_parameter("video_resolution").as_string();
        const double capture_bitrate_mbps = node_->get_parameter("sdk_live_capture_bitrate_mbps").as_double();

        ins_camera::VideoResolution video_resolution;
        if (!ParseVideoResolution(video_resolution_name, video_resolution)) {
            RCLCPP_ERROR(node_->get_logger(), "Unsupported video_resolution parameter: %s", video_resolution_name.c_str());
            return false;
        }

        RCLCPP_INFO(node_->get_logger(), "Switching camera to VIDEO_LIVEVIEW mode.");
        if (!cam->SetVideoSubMode(ins_camera::SubVideoMode::VIDEO_LIVEVIEW)) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to switch camera to VIDEO_LIVEVIEW mode.");
            return false;
        }

        apply_camera_image_settings(ins_camera::CameraFunctionMode::FUNCTION_MODE_LIVE_STREAM);

        ins_camera::RecordParams record_params;
        record_params.resolution = video_resolution;
        record_params.bitrate = static_cast<int32_t>(MbpsToBitsPerSecond(capture_bitrate_mbps));

        RCLCPP_INFO(
            node_->get_logger(),
            "Setting Camera SDK live capture params: resolution=%s bitrate=%.2f Mbps",
            video_resolution_name.c_str(),
            capture_bitrate_mbps);
        if (!cam->SetVideoCaptureParams(record_params, ins_camera::CameraFunctionMode::FUNCTION_MODE_LIVE_STREAM)) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to set Camera SDK live capture params.");
            return false;
        }

        return true;
    }

    void apply_camera_image_settings(ins_camera::CameraFunctionMode mode) {
        const std::string wb_name = node_->get_parameter("camera_white_balance").as_string();
        if (!wb_name.empty()) {
            ins_camera::PhotographyOptions_WhiteBalance wb;
            if (!ParseWhiteBalance(wb_name, wb)) {
                RCLCPP_WARN(node_->get_logger(), "Unsupported camera_white_balance=%s; keeping camera default.", wb_name.c_str());
            } else {
                auto settings = std::make_shared<ins_camera::CaptureSettings>();
                settings->SetWhiteBalance(wb);
                if (cam->SetCaptureSettings(mode, settings)) {
                    RCLCPP_INFO(node_->get_logger(), "Camera white balance set for live stream: %s", wb_name.c_str());
                } else {
                    RCLCPP_WARN(node_->get_logger(), "Camera rejected white balance setting for live stream: %s", wb_name.c_str());
                }
            }
        }

        const std::string exposure_mode_name = node_->get_parameter("camera_exposure_mode").as_string();
        const int iso = node_->get_parameter("camera_iso").as_int();
        const double shutter_speed = node_->get_parameter("camera_shutter_speed").as_double();
        const int ev_bias = node_->get_parameter("camera_ev_bias").as_int();
        const int iso_top_limit = node_->get_parameter("camera_video_iso_top_limit").as_int();
        if (exposure_mode_name.empty() && iso <= 0 && shutter_speed <= 0.0 && ev_bias == 0 && iso_top_limit <= 0) {
            return;
        }

        auto settings = std::make_shared<ins_camera::ExposureSettings>();
        if (!exposure_mode_name.empty()) {
            ins_camera::PhotographyOptions_ExposureMode exposure_mode;
            if (!ParseExposureMode(exposure_mode_name, exposure_mode)) {
                RCLCPP_WARN(node_->get_logger(), "Unsupported camera_exposure_mode=%s; keeping camera default.", exposure_mode_name.c_str());
                return;
            }
            settings->SetExposureMode(exposure_mode);
        }
        if (iso > 0) {
            settings->SetIso(iso);
        }
        if (shutter_speed > 0.0) {
            settings->SetShutterSpeed(shutter_speed);
        }
        if (ev_bias != 0) {
            settings->SetEVBias(ev_bias);
        }
        if (iso_top_limit > 0) {
            settings->SetVideoISOTopLimit(iso_top_limit);
        }

        if (cam->SetExposureSettings(mode, settings)) {
            RCLCPP_INFO(
                node_->get_logger(),
                "Camera exposure settings applied for live stream: mode=%s iso=%d shutter=%.6f ev=%d iso_top=%d",
                exposure_mode_name.empty() ? "<unchanged>" : exposure_mode_name.c_str(),
                iso, shutter_speed, ev_bias, iso_top_limit);
        } else {
            RCLCPP_WARN(
                node_->get_logger(),
                "Camera rejected exposure settings for live stream: mode=%s iso=%d shutter=%.6f ev=%d iso_top=%d",
                exposure_mode_name.empty() ? "<unchanged>" : exposure_mode_name.c_str(),
                iso, shutter_speed, ev_bias, iso_top_limit);
        }
    }

    int start_live_stream(StreamMode stream_mode) {
        const int video_stream_index = node_->get_parameter("video_stream_index").as_int();
        auto typed_delegate = std::make_shared<TestStreamDelegate>(node_, video_stream_index);
        std::shared_ptr<ins_camera::StreamDelegate> delegate = typed_delegate;
        cam->SetStreamDelegate(delegate);

        const std::string video_resolution_name = node_->get_parameter("video_resolution").as_string();
        const std::string lrv_resolution_name = node_->get_parameter("lrv_video_resolution").as_string();
        const double video_bitrate_mbps = node_->get_parameter("video_bitrate_mbps").as_double();
        const double lrv_bitrate_mbps = node_->get_parameter("lrv_video_bitrate_mbps").as_double();

        ins_camera::VideoResolution video_resolution;
        if (!ParseVideoResolution(video_resolution_name, video_resolution)) {
            RCLCPP_ERROR(node_->get_logger(), "Unsupported video_resolution parameter: %s", video_resolution_name.c_str());
            return -1;
        }

        ins_camera::VideoResolution lrv_resolution;
        if (!ParseVideoResolution(lrv_resolution_name, lrv_resolution)) {
            RCLCPP_ERROR(node_->get_logger(), "Unsupported lrv_video_resolution parameter: %s", lrv_resolution_name.c_str());
            return -1;
        }

        ins_camera::LiveStreamParam param;
        param.video_resolution = video_resolution;
        param.lrv_video_resulution = lrv_resolution;
        param.video_bitrate = MbpsToBitsPerSecond(video_bitrate_mbps);
        param.lrv_video_bitrate = MbpsToBitsPerSecond(lrv_bitrate_mbps);
        param.enable_audio = node_->get_parameter("enable_audio").as_bool();
        param.enable_gyro = node_->get_parameter("enable_gyro").as_bool();
        param.using_lrv = node_->get_parameter("using_lrv").as_bool();

        const bool wait_for_video_subscribers = node_->get_parameter("wait_for_video_subscribers").as_bool();
        const double wait_timeout_sec = node_->get_parameter("wait_for_video_subscribers_timeout_sec").as_double();
        if (wait_for_video_subscribers) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_timeout_sec);
            RCLCPP_INFO(
                node_->get_logger(),
                "Waiting for /dual_fisheye/image/compressed subscribers before starting stream (timeout %.1fs).",
                wait_timeout_sec);
            while (rclcpp::ok() && typed_delegate->compressed_subscription_count() == 0 &&
                   std::chrono::steady_clock::now() < deadline) {
                rclcpp::sleep_for(std::chrono::milliseconds(100));
            }

            const size_t subscribers = typed_delegate->compressed_subscription_count();
            if (subscribers == 0) {
                RCLCPP_WARN(
                    node_->get_logger(),
                    "No /dual_fisheye/image/compressed subscribers matched before timeout; starting stream anyway.");
            } else {
                RCLCPP_INFO(
                    node_->get_logger(),
                    "Detected %zu /dual_fisheye/image/compressed subscriber(s); starting stream.",
                    subscribers);
            }
        }

        RCLCPP_INFO(
            node_->get_logger(),
            "Starting %s: resolution=%s bitrate=%.2f Mbps using_lrv=%s audio=%s gyro=%s",
            StreamModeName(stream_mode),
            video_resolution_name.c_str(),
            video_bitrate_mbps,
            param.using_lrv ? "true" : "false",
            param.enable_audio ? "true" : "false",
            param.enable_gyro ? "true" : "false");

        if (!cam->StartLiveStreaming(param)) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to start %s.", StreamModeName(stream_mode));
            return -1;
        }
        
        RCLCPP_INFO(node_->get_logger(), "%s started.", StreamModeName(stream_mode));

        const auto preview_param = cam->GetPreviewParam();
        RCLCPP_INFO(
            node_->get_logger(),
            "SDK preview param: camera=%s encode=%s src=%ux%u dst=%ux%u crop_offset=(%d,%d)",
            preview_param.camera_name.c_str(),
            VideoEncodeTypeName(preview_param.encode_type),
            preview_param.crop_info.src_width,
            preview_param.crop_info.src_height,
            preview_param.crop_info.dst_width,
            preview_param.crop_info.dst_height,
            preview_param.crop_info.crop_offset_x,
            preview_param.crop_info.crop_offset_y);

        if (node_->get_parameter("dump_camera_offset").as_bool()) {
            const auto offsets = preview_param.offset.empty() ? cam->GetCameraOffset() : preview_param.offset;
            RCLCPP_INFO(node_->get_logger(), "CameraSDK returned %zu offset profile(s).", offsets.size());
            for (size_t i = 0; i < offsets.size(); ++i) {
                RCLCPP_INFO(node_->get_logger(), "CAMERA_OFFSET[%zu]=%s", i, offsets[i].c_str());
            }
        }

        return 0;
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("insta_publisher");
    
    CameraWrapper camera(node);
    if (camera.run_camera() != 0) {
        rclcpp::shutdown();
        return -1;
    }
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
