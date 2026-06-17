#include <algorithm>
#include <cctype>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>
#ifdef INSTA360_HAS_OPENCV_CUDA
#include <opencv2/core/cuda.hpp>
#include <opencv2/cudawarping.hpp>
#endif

#include "cv_bridge/cv_bridge.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/distortion_models.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

double DegToRad(double deg) {
    return deg * kPi / 180.0;
}

double WrapPixelX(double x, int width) {
    double wrapped = std::fmod(x, static_cast<double>(width));
    if (wrapped < 0.0) {
        wrapped += width;
    }
    return wrapped;
}

std::string ToLower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

cv::Matx33d RollMatrix(double roll) {
    const double c = std::cos(roll);
    const double s = std::sin(roll);
    return cv::Matx33d(
        c, -s, 0.0,
        s,  c, 0.0,
        0.0, 0.0, 1.0);
}

cv::Matx33d PitchMatrix(double pitch) {
    const double c = std::cos(pitch);
    const double s = std::sin(pitch);
    return cv::Matx33d(
        1.0, 0.0, 0.0,
        0.0, c,   s,
        0.0, -s,  c);
}

cv::Matx33d YawMatrix(double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    return cv::Matx33d(
        c,   0.0, s,
        0.0, 1.0, 0.0,
       -s,   0.0, c);
}

cv::Matx33d BackToFrontRotation(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    const cv::Matx33d rx(
        1.0, 0.0, 0.0,
        0.0, cr, -sr,
        0.0, sr, cr);
    const cv::Matx33d ry(
        cp, 0.0, sp,
        0.0, 1.0, 0.0,
        -sp, 0.0, cp);
    const cv::Matx33d rz(
        cy, -sy, 0.0,
        sy, cy, 0.0,
        0.0, 0.0, 1.0);
    return rz * ry * rx;
}

template<typename T>
std::vector<T> ResizeWithDefault(std::vector<T> values, size_t size, const T& fallback) {
    if (values.size() < size) {
        values.resize(size, fallback);
    }
    if (values.size() > size) {
        values.resize(size);
    }
    return values;
}

}  // namespace

class VirtualCamerasNode : public rclcpp::Node {
public:
    VirtualCamerasNode() : Node("virtual_cameras") {
        input_projection_ = ToLower(declare_parameter<std::string>("input_projection", "dual_fisheye"));
        input_topic_ = declare_parameter<std::string>("input_topic", "/dual_fisheye/image");
        output_namespace_ = declare_parameter<std::string>("output_namespace", "/virtual_camera");
        frame_id_prefix_ = declare_parameter<std::string>("frame_id_prefix", "virtual_camera");
        output_width_ = declare_parameter<int>("output_width", 960);
        output_height_ = declare_parameter<int>("output_height", 960);
        max_output_fps_ = declare_parameter<double>("max_output_fps", 0.0);
        default_fov_deg_ = declare_parameter<double>("fov_deg", 90.0);
        interpolation_ = ToLower(declare_parameter<std::string>("interpolation", "linear"));
        use_cuda_remap_ = declare_parameter<bool>("use_cuda_remap", true);

        projection_model_ = ToLower(declare_parameter<std::string>("projection_model", "sdk_polynomial"));
        crop_size_ = declare_parameter<int>("crop_size", 0);
        fisheye_radius_scale_ = declare_parameter<double>("fisheye_radius_scale", 1.0);
        seam_blend_deg_ = declare_parameter<double>("seam_blend_deg", 0.0);
        seam_z_offset_ = declare_parameter<double>("seam_z_offset", 0.0);
        cx_offset_ = declare_parameter<double>("cx_offset", 0.0);
        cy_offset_ = declare_parameter<double>("cy_offset", 0.0);
        front_cx_offset_ = declare_parameter<double>("front_cx_offset", 0.0);
        front_cy_offset_ = declare_parameter<double>("front_cy_offset", 0.0);
        back_cx_offset_ = declare_parameter<double>("back_cx_offset", 0.0);
        back_cy_offset_ = declare_parameter<double>("back_cy_offset", 0.0);
        translation_ = declare_parameter<std::vector<double>>("translation", {-0.001815, 0.000255, -0.032240});
        back_translation_z_offset_ = declare_parameter<double>("back_translation_z_offset", 0.0);
        rotation_deg_back_to_front_ = declare_parameter<std::vector<double>>(
            "rotation_deg_back_to_front", {0.161, 0.345, -0.342});
        exposure_balance_ = declare_parameter<bool>("exposure_balance", true);
        exposure_balance_alpha_ = declare_parameter<double>("exposure_balance_alpha", 0.05);
        exposure_balance_max_gain_ = declare_parameter<double>("exposure_balance_max_gain", 1.35);
        exposure_balance_radius_scale_ = declare_parameter<double>("exposure_balance_radius_scale", 0.70);
        exposure_balance_lock_after_frames_ = declare_parameter<int>("exposure_balance_lock_after_frames", 45);
        sdk_source_width_ = declare_parameter<double>("sdk_source_width", 10752.0);
        sdk_source_height_ = declare_parameter<double>("sdk_source_height", 5376.0);
        front_lens_center_ = declare_parameter<std::vector<double>>("front_lens_center", {8064.150, 2695.390});
        front_lens_radius_ = declare_parameter<double>("front_lens_radius", 2653.695);
        front_lens_coeff4_ = declare_parameter<std::vector<double>>(
            "front_lens_coeff4", {1.0, -0.18789330, 0.26976317, -0.08840336});
        back_lens_center_ = declare_parameter<std::vector<double>>("back_lens_center", {2695.070, 2685.860});
        back_lens_radius_ = declare_parameter<double>("back_lens_radius", 2659.246);
        back_lens_coeff4_ = declare_parameter<std::vector<double>>(
            "back_lens_coeff4", {1.0, -0.18826792, 0.27027416, -0.08805816});

        camera_names_ = declare_parameter<std::vector<std::string>>(
            "camera_names", {"front", "right", "back", "left", "up", "down"});
        yaw_deg_ = declare_parameter<std::vector<double>>(
            "yaw_deg", {0.0, 90.0, 180.0, -90.0, 0.0, 0.0});
        pitch_deg_ = declare_parameter<std::vector<double>>(
            "pitch_deg", {0.0, 0.0, 0.0, 0.0, 90.0, -90.0});
        roll_deg_ = declare_parameter<std::vector<double>>(
            "roll_deg", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        fov_deg_ = declare_parameter<std::vector<double>>("fov_deg_per_camera", std::vector<double>{});

        normalizeParameters();
        initializeCudaRemap();
        updateCalibration();
        createPublishers();

        parameter_callback_handle_ = add_on_set_parameters_callback(
            std::bind(&VirtualCamerasNode::parametersCallback, this, std::placeholders::_1));

        auto qos = rclcpp::QoS(1).best_effort();
        subscription_ = create_subscription<sensor_msgs::msg::Image>(
            input_topic_, qos, std::bind(&VirtualCamerasNode::imageCallback, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "Virtual cameras subscribed to %s projection=%s",
                    input_topic_.c_str(), input_projection_.c_str());
        for (size_t i = 0; i < camera_names_.size(); ++i) {
            RCLCPP_INFO(
                get_logger(),
                "  %s: yaw=%.1f pitch=%.1f roll=%.1f fov=%.1f output=%dx%d",
                camera_names_[i].c_str(), yaw_deg_[i], pitch_deg_[i], roll_deg_[i], fov_deg_[i],
                output_width_, output_height_);
        }
    }

private:
    struct CameraMap {
        std::string name;
        cv::Mat map_x;
        cv::Mat map_y;
        cv::Mat front_map_x;
        cv::Mat front_map_y;
        cv::Mat back_map_x;
        cv::Mat back_map_y;
        cv::Mat front_weight;
#ifdef INSTA360_HAS_OPENCV_CUDA
        cv::cuda::GpuMat d_map_x;
        cv::cuda::GpuMat d_map_y;
        cv::cuda::GpuMat d_front_map_x;
        cv::cuda::GpuMat d_front_map_y;
        cv::cuda::GpuMat d_back_map_x;
        cv::cuda::GpuMat d_back_map_y;
#endif
    };

    struct SplitLayout {
        int input_width{0};
        int input_height{0};
        int half_width{0};
        int crop_size{0};
        int crop_x{0};
        int crop_y{0};
    };

    struct LensProjection {
        cv::Point2d center;
        double radius{1.0};
        std::vector<double> coeff4{1.0, 0.0, 0.0, 0.0};
    };

    void normalizeParameters() {
        if (input_projection_ != "dual_fisheye" && input_projection_ != "equirectangular") {
            RCLCPP_WARN(get_logger(), "Unknown input_projection=%s, using dual_fisheye", input_projection_.c_str());
            input_projection_ = "dual_fisheye";
        }
        if (projection_model_ != "equidistant" && projection_model_ != "sdk_polynomial") {
            RCLCPP_WARN(get_logger(), "Unknown projection_model=%s, using sdk_polynomial", projection_model_.c_str());
            projection_model_ = "sdk_polynomial";
        }
        if (camera_names_.empty()) {
            camera_names_ = {"front"};
        }
        yaw_deg_ = ResizeWithDefault(yaw_deg_, camera_names_.size(), 0.0);
        pitch_deg_ = ResizeWithDefault(pitch_deg_, camera_names_.size(), 0.0);
        roll_deg_ = ResizeWithDefault(roll_deg_, camera_names_.size(), 0.0);
        fov_deg_ = ResizeWithDefault(fov_deg_, camera_names_.size(), default_fov_deg_);
        translation_ = ResizeWithDefault(translation_, 3, 0.0);
        rotation_deg_back_to_front_ = ResizeWithDefault(rotation_deg_back_to_front_, 3, 0.0);
        front_lens_center_ = ResizeWithDefault(front_lens_center_, 2, 0.0);
        back_lens_center_ = ResizeWithDefault(back_lens_center_, 2, 0.0);
        front_lens_coeff4_ = ResizeWithDefault(front_lens_coeff4_, 4, 0.0);
        back_lens_coeff4_ = ResizeWithDefault(back_lens_coeff4_, 4, 0.0);

        output_width_ = std::max(output_width_, 16);
        output_height_ = std::max(output_height_, 16);
        max_output_fps_ = std::max(max_output_fps_, 0.0);
        crop_size_ = std::max(crop_size_, 0);
        fisheye_radius_scale_ = std::clamp(fisheye_radius_scale_, 0.50, 1.0);
        seam_blend_deg_ = std::clamp(seam_blend_deg_, 0.0, 30.0);
        seam_z_offset_ = std::clamp(seam_z_offset_, -0.35, 0.35);
        exposure_balance_alpha_ = std::clamp(exposure_balance_alpha_, 0.0, 1.0);
        exposure_balance_max_gain_ = std::clamp(exposure_balance_max_gain_, 1.0, 3.0);
        exposure_balance_radius_scale_ = std::clamp(exposure_balance_radius_scale_, 0.20, 0.95);
        exposure_balance_lock_after_frames_ = std::max(exposure_balance_lock_after_frames_, 0);
        sdk_source_width_ = std::max(sdk_source_width_, 1.0);
        sdk_source_height_ = std::max(sdk_source_height_, 1.0);
        front_lens_radius_ = std::max(front_lens_radius_, 1.0);
        back_lens_radius_ = std::max(back_lens_radius_, 1.0);
        for (auto& fov : fov_deg_) {
            fov = std::clamp(fov, 10.0, 170.0);
        }
    }

    rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        bool rebuild_maps = false;
        bool reset_exposure = false;

        for (const auto& param : parameters) {
            const auto& name = param.get_name();
            try {
                if (name == "projection_model") {
                    projection_model_ = ToLower(param.as_string());
                    rebuild_maps = true;
                } else if (name == "use_cuda_remap") {
                    use_cuda_remap_ = param.as_bool();
                    initializeCudaRemap();
                    uploadAllCudaMaps();
                } else if (name == "fisheye_radius_scale") {
                    fisheye_radius_scale_ = param.as_double();
                    rebuild_maps = true;
                    reset_exposure = true;
                } else if (name == "seam_blend_deg") {
                    seam_blend_deg_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "seam_z_offset") {
                    seam_z_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "back_translation_z_offset") {
                    back_translation_z_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "cx_offset") {
                    cx_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "cy_offset") {
                    cy_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "front_cx_offset") {
                    front_cx_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "front_cy_offset") {
                    front_cy_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "back_cx_offset") {
                    back_cx_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "back_cy_offset") {
                    back_cy_offset_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "crop_size") {
                    crop_size_ = param.as_int();
                    rebuild_maps = true;
                    reset_exposure = true;
                } else if (name == "exposure_balance") {
                    exposure_balance_ = param.as_bool();
                    reset_exposure = true;
                } else if (name == "exposure_balance_alpha") {
                    exposure_balance_alpha_ = param.as_double();
                    reset_exposure = true;
                } else if (name == "exposure_balance_max_gain") {
                    exposure_balance_max_gain_ = param.as_double();
                    reset_exposure = true;
                } else if (name == "exposure_balance_radius_scale") {
                    exposure_balance_radius_scale_ = param.as_double();
                    reset_exposure = true;
                } else if (name == "exposure_balance_lock_after_frames") {
                    exposure_balance_lock_after_frames_ = param.as_int();
                    reset_exposure = true;
                } else if (name == "rotation_deg_back_to_front") {
                    rotation_deg_back_to_front_ = param.as_double_array();
                    rebuild_maps = true;
                } else if (name == "translation") {
                    translation_ = param.as_double_array();
                    rebuild_maps = true;
                } else if (name == "sdk_source_width") {
                    sdk_source_width_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "sdk_source_height") {
                    sdk_source_height_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "front_lens_center") {
                    front_lens_center_ = param.as_double_array();
                    rebuild_maps = true;
                } else if (name == "front_lens_radius") {
                    front_lens_radius_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "front_lens_coeff4") {
                    front_lens_coeff4_ = param.as_double_array();
                    rebuild_maps = true;
                } else if (name == "back_lens_center") {
                    back_lens_center_ = param.as_double_array();
                    rebuild_maps = true;
                } else if (name == "back_lens_radius") {
                    back_lens_radius_ = param.as_double();
                    rebuild_maps = true;
                } else if (name == "back_lens_coeff4") {
                    back_lens_coeff4_ = param.as_double_array();
                    rebuild_maps = true;
                } else {
                    continue;
                }
            } catch (const rclcpp::ParameterTypeException& e) {
                result.successful = false;
                result.reason = "Invalid type for parameter " + name + ": " + e.what();
                return result;
            }
        }

        normalizeParameters();
        updateCalibration();
        if (rebuild_maps) {
            maps_.clear();
        }
        if (reset_exposure) {
            exposure_mask_.release();
            exposure_gain_initialized_ = false;
            exposure_balance_locked_ = false;
            exposure_balance_frames_ = 0;
            back_exposure_gain_ = cv::Scalar(1.0, 1.0, 1.0, 1.0);
        }

        if (rebuild_maps || reset_exposure) {
            RCLCPP_INFO(get_logger(),
                        "Updated virtual camera params: model=%s radius=%.3f seam_z=%.3f back_z=%.3f exposure=%s alpha=%.3f max_gain=%.2f lock_after=%d",
                        projection_model_.c_str(), fisheye_radius_scale_, seam_z_offset_, back_translation_z_offset_,
                        exposure_balance_ ? "true" : "false",
                        exposure_balance_alpha_, exposure_balance_max_gain_, exposure_balance_lock_after_frames_);
        }
        return result;
    }

    void initializeCudaRemap() {
#ifdef INSTA360_HAS_OPENCV_CUDA
        cuda_remap_available_ = false;
        if (!use_cuda_remap_) {
            RCLCPP_INFO(get_logger(), "CUDA remap disabled by parameter; using CPU cv::remap.");
            return;
        }
        try {
            const int device_count = cv::cuda::getCudaEnabledDeviceCount();
            if (device_count <= 0) {
                RCLCPP_WARN(get_logger(), "CUDA remap requested, but OpenCV reports no CUDA device; using CPU cv::remap.");
                return;
            }
            cv::cuda::setDevice(0);
            cuda_remap_available_ = true;
            cuda_runtime_warning_logged_ = false;
            RCLCPP_INFO(get_logger(), "CUDA remap enabled with OpenCV cudawarping on device 0 (%d CUDA device(s)).", device_count);
        } catch (const cv::Exception& e) {
            RCLCPP_WARN(get_logger(), "CUDA remap initialization failed: %s; using CPU cv::remap.", e.what());
        }
#else
        cuda_remap_available_ = false;
        if (use_cuda_remap_) {
            RCLCPP_WARN(get_logger(), "OpenCV cudawarping was not linked; using CPU cv::remap.");
        }
#endif
    }

    void uploadCudaMaps(CameraMap& map) {
#ifdef INSTA360_HAS_OPENCV_CUDA
        if (!cuda_remap_available_) {
            return;
        }
        try {
            if (!map.map_x.empty() && !map.map_y.empty()) {
                map.d_map_x.upload(map.map_x);
                map.d_map_y.upload(map.map_y);
            }
            if (!map.front_map_x.empty() && !map.front_map_y.empty()) {
                map.d_front_map_x.upload(map.front_map_x);
                map.d_front_map_y.upload(map.front_map_y);
            }
            if (!map.back_map_x.empty() && !map.back_map_y.empty()) {
                map.d_back_map_x.upload(map.back_map_x);
                map.d_back_map_y.upload(map.back_map_y);
            }
        } catch (const cv::Exception& e) {
            cuda_remap_available_ = false;
            RCLCPP_WARN(get_logger(), "Uploading remap tables to CUDA failed: %s; falling back to CPU cv::remap.", e.what());
        }
#else
        (void)map;
#endif
    }

    void uploadAllCudaMaps() {
        for (auto& map : maps_) {
            uploadCudaMaps(map);
        }
    }

#ifdef INSTA360_HAS_OPENCV_CUDA
    bool cudaRemap(const cv::cuda::GpuMat& src,
                   cv::Mat& dst,
                   const cv::cuda::GpuMat& map_x,
                   const cv::cuda::GpuMat& map_y,
                   int border_mode,
                   const cv::Scalar& border_value) {
        if (!cuda_remap_available_ || src.empty() || map_x.empty() || map_y.empty()) {
            return false;
        }
        try {
            cv::cuda::GpuMat d_dst;
            cv::cuda::remap(src, d_dst, map_x, map_y, interpolation_flag_, border_mode, border_value);
            d_dst.download(dst);
            return true;
        } catch (const cv::Exception& e) {
            if (!cuda_runtime_warning_logged_) {
                RCLCPP_WARN(get_logger(), "CUDA remap failed at runtime: %s; falling back to CPU cv::remap.", e.what());
                cuda_runtime_warning_logged_ = true;
            }
            return false;
        }
    }
#endif

    void updateCalibration() {
        back_to_front_rotation_ = BackToFrontRotation(
            DegToRad(rotation_deg_back_to_front_[0]),
            DegToRad(rotation_deg_back_to_front_[1]),
            DegToRad(rotation_deg_back_to_front_[2]));
        back_to_front_translation_ = cv::Vec3d(
            translation_[0],
            translation_[1],
            translation_[2] + back_translation_z_offset_);
    }

    void createPublishers() {
        publishers_.clear();
        camera_info_publishers_.clear();
        publishers_.reserve(camera_names_.size());
        camera_info_publishers_.reserve(camera_names_.size());
        for (const auto& name : camera_names_) {
            const std::string topic = output_namespace_ + "/" + name + "/image";
            publishers_.push_back(create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::QoS(1).best_effort()));
            const std::string info_topic = output_namespace_ + "/" + name + "/camera_info";
            camera_info_publishers_.push_back(
                create_publisher<sensor_msgs::msg::CameraInfo>(info_topic, rclcpp::QoS(1).best_effort()));
        }
    }

    cv::Vec3d cameraRay(size_t camera_idx, int u, int v) const {
        const double yaw = DegToRad(yaw_deg_[camera_idx]);
        const double pitch = DegToRad(pitch_deg_[camera_idx]);
        const double roll = DegToRad(roll_deg_[camera_idx]);
        const double fov = DegToRad(fov_deg_[camera_idx]);
        const double focal = (output_width_ * 0.5) / std::tan(fov * 0.5);
        const double cx = (output_width_ - 1) * 0.5;
        const double cy = (output_height_ - 1) * 0.5;
        const cv::Matx33d rotation = YawMatrix(yaw) * PitchMatrix(pitch) * RollMatrix(roll);

        const double x = (static_cast<double>(u) - cx) / focal;
        const double y = -(static_cast<double>(v) - cy) / focal;
        cv::Vec3d ray = rotation * cv::Vec3d(x, y, 1.0);
        const double norm = std::sqrt(ray[0] * ray[0] + ray[1] * ray[1] + ray[2] * ray[2]);
        return ray / std::max(norm, 1e-9);
    }

    void initEquirectangularMaps(int input_width, int input_height) {
        input_width_ = input_width;
        input_height_ = input_height;
        crop_width_ = 0;
        maps_.clear();
        maps_.reserve(camera_names_.size());

        interpolation_flag_ = interpolation_ == "nearest" ? cv::INTER_NEAREST : cv::INTER_LINEAR;

        for (size_t camera_idx = 0; camera_idx < camera_names_.size(); ++camera_idx) {
            CameraMap camera_map;
            camera_map.name = camera_names_[camera_idx];
            camera_map.map_x = cv::Mat(output_height_, output_width_, CV_32F);
            camera_map.map_y = cv::Mat(output_height_, output_width_, CV_32F);

            for (int v = 0; v < output_height_; ++v) {
                for (int u = 0; u < output_width_; ++u) {
                    const cv::Vec3d ray = cameraRay(camera_idx, u, v);
                    const double lon = std::atan2(ray[0], ray[2]);
                    const double lat = std::asin(std::clamp(ray[1], -1.0, 1.0));
                    const double src_x = WrapPixelX((lon + kPi) / (2.0 * kPi) * input_width_, input_width_);
                    const double src_y = std::clamp((lat + kPi * 0.5) / kPi * input_height_, 0.0,
                                                    static_cast<double>(input_height_ - 1));
                    camera_map.map_x.at<float>(v, u) = static_cast<float>(src_x);
                    camera_map.map_y.at<float>(v, u) = static_cast<float>(src_y);
                }
            }
            uploadCudaMaps(camera_map);
            maps_.push_back(std::move(camera_map));
        }

        RCLCPP_INFO(get_logger(), "Initialized %zu virtual camera maps from %dx%d equirectangular input",
                    maps_.size(), input_width_, input_height_);
    }

    LensProjection scaledLensProjection(bool front_lens) const {
        const double sx = static_cast<double>(current_layout_.input_width) / sdk_source_width_;
        const double sy = static_cast<double>(current_layout_.input_height) / sdk_source_height_;
        const double scale = (sx + sy) * 0.5;
        const auto& lens_center = front_lens ? front_lens_center_ : back_lens_center_;
        const double lens_radius = front_lens ? front_lens_radius_ : back_lens_radius_;
        const auto& lens_coeff = front_lens ? front_lens_coeff4_ : back_lens_coeff4_;

        const double full_x = lens_center[0] * sx;
        const double full_y = lens_center[1] * sy;
        double rotated_x = 0.0;
        double rotated_y = 0.0;
        if (front_lens) {
            const double half_x = full_x - current_layout_.half_width;
            rotated_x = full_y;
            rotated_y = static_cast<double>(current_layout_.half_width - 1) - half_x;
        } else {
            const double half_x = full_x;
            rotated_x = static_cast<double>(current_layout_.input_height - 1) - full_y;
            rotated_y = half_x;
        }

        LensProjection projection;
        const double lens_cx_offset = front_lens ? front_cx_offset_ : back_cx_offset_;
        const double lens_cy_offset = front_lens ? front_cy_offset_ : back_cy_offset_;
        projection.center = cv::Point2d(
            rotated_x - current_layout_.crop_x + cx_offset_ + lens_cx_offset,
            rotated_y - current_layout_.crop_y + cy_offset_ + lens_cy_offset);
        projection.radius = lens_radius * scale * fisheye_radius_scale_;
        projection.coeff4 = lens_coeff;
        return projection;
    }

    double projectedRadius(double theta, double radius, const std::vector<double>& coeff4) const {
        if (projection_model_ != "sdk_polynomial") {
            return 2.0 * theta / kPi * radius;
        }
        const double x = std::clamp(theta / (kPi * 0.5), 0.0, 1.5);
        const double x2 = x * x;
        const double x3 = x * x2;
        const double x5 = x3 * x2;
        const double x7 = x5 * x2;
        return radius * (coeff4[0] * x + coeff4[1] * x3 + coeff4[2] * x5 + coeff4[3] * x7);
    }

    void mapRayToLens(const cv::Vec3d& ray, const LensProjection& lens, bool front_lens,
                      cv::Mat& map_x, cv::Mat& map_y, int row, int col) const {
        double x = ray[0];
        double y = ray[1];
        const double z = ray[2];
        double r = std::sqrt(x * x + y * y);
        r = std::max(r, 1e-9);
        const double theta = std::atan2(r, std::fabs(z));
        const double rho = projectedRadius(theta, lens.radius, lens.coeff4);

        const double raw_dx = x / r;
        const double raw_dy = y / r;
        double rotated_dx = raw_dx;
        double rotated_dy = raw_dy;

        if (projection_model_ == "sdk_polynomial") {
            if (front_lens) {
                // Source right half is rotated 90 deg counter-clockwise:
                // u_rot = v_raw, v_rot = half_width - 1 - u_raw.
                rotated_dx = -raw_dy;
                rotated_dy = -raw_dx;
            } else {
                // Source left half is rotated 90 deg clockwise:
                // u_rot = height - 1 - v_raw, v_rot = u_raw.
                rotated_dx = raw_dy;
                rotated_dy = raw_dx;
            }
        }

        map_x.at<float>(row, col) = static_cast<float>(lens.center.x + rotated_dx * rho);
        map_y.at<float>(row, col) = static_cast<float>(lens.center.y + rotated_dy * rho);
    }

    void initDualFisheyeMaps(int crop_width, int crop_height) {
        input_width_ = 0;
        input_height_ = 0;
        crop_width_ = crop_width;
        crop_height_ = crop_height;
        maps_.clear();
        maps_.reserve(camera_names_.size());

        interpolation_flag_ = interpolation_ == "nearest" ? cv::INTER_NEAREST : cv::INTER_LINEAR;
        const double cx = (crop_width_ - 1) * 0.5 + cx_offset_;
        const double cy = (crop_height_ - 1) * 0.5 + cy_offset_;
        const double fisheye_radius = std::min(crop_width_, crop_height_) * 0.5 * fisheye_radius_scale_;
        const LensProjection sdk_front = scaledLensProjection(true);
        const LensProjection sdk_back = scaledLensProjection(false);

        for (size_t camera_idx = 0; camera_idx < camera_names_.size(); ++camera_idx) {
            CameraMap camera_map;
            camera_map.name = camera_names_[camera_idx];
            camera_map.front_map_x = cv::Mat(output_height_, output_width_, CV_32F, cv::Scalar(-1.0F));
            camera_map.front_map_y = cv::Mat(output_height_, output_width_, CV_32F, cv::Scalar(-1.0F));
            camera_map.back_map_x = cv::Mat(output_height_, output_width_, CV_32F, cv::Scalar(-1.0F));
            camera_map.back_map_y = cv::Mat(output_height_, output_width_, CV_32F, cv::Scalar(-1.0F));
            camera_map.front_weight = cv::Mat(output_height_, output_width_, CV_32F, cv::Scalar(0.0F));

            for (int v = 0; v < output_height_; ++v) {
                for (int u = 0; u < output_width_; ++u) {
                    cv::Vec3d ray = cameraRay(camera_idx, u, v);
                    const double front_weight = ray[2] >= seam_z_offset_ ? 1.0 : 0.0;
                    camera_map.front_weight.at<float>(v, u) = static_cast<float>(front_weight);

                    double x = ray[0];
                    double y = ray[1];
                    double z = ray[2];

                    if (projection_model_ == "sdk_polynomial") {
                        mapRayToLens(ray, sdk_front, true, camera_map.front_map_x, camera_map.front_map_y, v, u);
                    } else {
                        double r = std::sqrt(x * x + y * y);
                        r = std::max(r, 1e-9);
                        const double theta = std::atan2(r, std::fabs(z));
                        const double r_fisheye = 2.0 * theta / kPi * fisheye_radius;
                        camera_map.front_map_x.at<float>(v, u) = static_cast<float>(cx + x / r * r_fisheye);
                        camera_map.front_map_y.at<float>(v, u) = static_cast<float>(cy + y / r * r_fisheye);
                    }

                    const cv::Vec3d transformed = back_to_front_rotation_ * ray + back_to_front_translation_;
                    x = -transformed[0];
                    y = transformed[1];
                    z = transformed[2];
                    const cv::Vec3d back_ray(x, y, z);
                    if (projection_model_ == "sdk_polynomial") {
                        mapRayToLens(back_ray, sdk_back, false, camera_map.back_map_x, camera_map.back_map_y, v, u);
                    } else {
                        double r = std::sqrt(x * x + y * y);
                        r = std::max(r, 1e-9);
                        const double back_theta = std::atan2(r, std::fabs(z));
                        const double back_r_fisheye = 2.0 * back_theta / kPi * fisheye_radius;
                        camera_map.back_map_x.at<float>(v, u) = static_cast<float>(cx + x / r * back_r_fisheye);
                        camera_map.back_map_y.at<float>(v, u) = static_cast<float>(cy + y / r * back_r_fisheye);
                    }
                }
            }
            uploadCudaMaps(camera_map);
            maps_.push_back(std::move(camera_map));
        }

        RCLCPP_INFO(get_logger(),
                    "Initialized %zu virtual camera maps directly from %dx%d cropped fisheye images, model=%s radius_scale=%.3f seam_z_offset=%.3f back_z_offset=%.3f",
                    maps_.size(), crop_width_, crop_height_, projection_model_.c_str(),
                    fisheye_radius_scale_, seam_z_offset_, back_translation_z_offset_);
    }

    bool splitDualFisheye(const cv::Mat& input, cv::Mat& front, cv::Mat& back) {
        if (input.cols < 2 || input.rows < 2) {
            return false;
        }

        const int midpoint = input.cols / 2;
        current_layout_.input_width = input.cols;
        current_layout_.input_height = input.rows;
        current_layout_.half_width = midpoint;
        const cv::Mat front_half = input(cv::Rect(midpoint, 0, input.cols - midpoint, input.rows));
        const cv::Mat back_half = input(cv::Rect(0, 0, midpoint, input.rows));
        cv::Mat front_full;
        cv::Mat back_full;
        cv::rotate(front_half, front_full, cv::ROTATE_90_COUNTERCLOCKWISE);
        cv::rotate(back_half, back_full, cv::ROTATE_90_CLOCKWISE);

        const int available = std::min({front_full.cols, front_full.rows, back_full.cols, back_full.rows});
        const int current_crop = crop_size_ > 0 ? std::min(crop_size_, available) : available;
        const cv::Rect crop_rect(
            (front_full.cols - current_crop) / 2,
            (front_full.rows - current_crop) / 2,
            current_crop,
            current_crop);
        current_layout_.crop_size = current_crop;
        current_layout_.crop_x = crop_rect.x;
        current_layout_.crop_y = crop_rect.y;
        front = front_full(crop_rect);
        back = back_full(crop_rect);
        return true;
    }

    cv::Mat exposureMask(const cv::Size& size) {
        if (!exposure_mask_.empty() && exposure_mask_.size() == size) {
            return exposure_mask_;
        }

        exposure_mask_ = cv::Mat::zeros(size, CV_8U);
        const cv::Point center((size.width - 1) / 2, (size.height - 1) / 2);
        const int radius = static_cast<int>(
            std::min(size.width, size.height) * 0.5 * fisheye_radius_scale_ * exposure_balance_radius_scale_);
        cv::circle(exposure_mask_, center, std::max(radius, 1), cv::Scalar(255), cv::FILLED);
        return exposure_mask_;
    }

    void balanceBackExposure(const cv::Mat& front, cv::Mat& back) {
        if (!exposure_balance_ || front.empty() || back.empty() || front.type() != CV_8UC3 || back.type() != CV_8UC3) {
            return;
        }

        const cv::Mat mask = exposureMask(front.size());
        const cv::Scalar front_mean = cv::mean(front, mask);
        const cv::Scalar back_mean = cv::mean(back, mask);

        cv::Scalar target_gain(1.0, 1.0, 1.0, 1.0);
        for (int c = 0; c < 3; ++c) {
            if (back_mean[c] > 1.0 && front_mean[c] > 1.0) {
                target_gain[c] = std::clamp(front_mean[c] / back_mean[c],
                                            1.0 / exposure_balance_max_gain_,
                                            exposure_balance_max_gain_);
            }
        }

        if (!exposure_balance_locked_) {
            if (!exposure_gain_initialized_) {
                back_exposure_gain_ = target_gain;
                exposure_gain_initialized_ = true;
            } else {
                for (int c = 0; c < 3; ++c) {
                    back_exposure_gain_[c] =
                        (1.0 - exposure_balance_alpha_) * back_exposure_gain_[c] +
                        exposure_balance_alpha_ * target_gain[c];
                }
            }

            if (exposure_balance_lock_after_frames_ > 0) {
                ++exposure_balance_frames_;
                if (exposure_balance_frames_ >= exposure_balance_lock_after_frames_) {
                    exposure_balance_locked_ = true;
                    RCLCPP_INFO(
                        get_logger(),
                        "Locked front/back exposure balance after %d frames: BGR gain=(%.3f, %.3f, %.3f)",
                        exposure_balance_frames_,
                        back_exposure_gain_[0], back_exposure_gain_[1], back_exposure_gain_[2]);
                }
            }
        }

        cv::Mat back_float;
        cv::Mat adjusted_float;
        back.convertTo(back_float, CV_32F);
        const cv::Matx33f gain_matrix(
            static_cast<float>(back_exposure_gain_[0]), 0.0F, 0.0F,
            0.0F, static_cast<float>(back_exposure_gain_[1]), 0.0F,
            0.0F, 0.0F, static_cast<float>(back_exposure_gain_[2]));
        cv::transform(back_float, adjusted_float, gain_matrix);
        adjusted_float.convertTo(back, back.type());
    }

    void publishOutputs(const sensor_msgs::msg::Image::SharedPtr& msg, const std::vector<cv::Mat>& outputs) {
        for (size_t i = 0; i < outputs.size(); ++i) {
            std_msgs::msg::Header header = msg->header;
            header.frame_id = frame_id_prefix_ + "_" + maps_[i].name;
            cv_bridge::CvImage out_msg(header, sensor_msgs::image_encodings::BGR8, outputs[i]);
            publishers_[i]->publish(*out_msg.toImageMsg());

            auto info_msg = sensor_msgs::msg::CameraInfo();
            info_msg.header = header;
            info_msg.width = static_cast<uint32_t>(output_width_);
            info_msg.height = static_cast<uint32_t>(output_height_);
            info_msg.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
            info_msg.d = {0.0, 0.0, 0.0, 0.0, 0.0};
            const double fov = DegToRad(fov_deg_[i]);
            const double focal = (output_width_ * 0.5) / std::tan(fov * 0.5);
            const double cx = (output_width_ - 1) * 0.5;
            const double cy = (output_height_ - 1) * 0.5;
            info_msg.k = {
                focal, 0.0, cx,
                0.0, focal, cy,
                0.0, 0.0, 1.0
            };
            info_msg.r = {
                1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0
            };
            info_msg.p = {
                focal, 0.0, cx, 0.0,
                0.0, focal, cy, 0.0,
                0.0, 0.0, 1.0, 0.0
            };
            camera_info_publishers_[i]->publish(info_msg);
        }
    }

    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        if (max_output_fps_ > 0.0) {
            const rclcpp::Time now = get_clock()->now();
            if (last_output_time_.nanoseconds() > 0) {
                const double elapsed_sec = (now - last_output_time_).seconds();
                if (elapsed_sec < 1.0 / max_output_fps_) {
                    return;
                }
            }
            last_output_time_ = now;
        }

        cv_bridge::CvImageConstPtr cv_ptr;
        try {
            if (msg->encoding == sensor_msgs::image_encodings::BGR8) {
                cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
            } else {
                cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            }
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge error: %s", e.what());
            return;
        }

        const cv::Mat& input = cv_ptr->image;
        if (input.empty()) {
            return;
        }

        std::vector<cv::Mat> outputs;
        outputs.reserve(maps_.size());

        if (input_projection_ == "equirectangular") {
            if (input.cols != input_width_ || input.rows != input_height_ || maps_.empty()) {
                initEquirectangularMaps(input.cols, input.rows);
            }
#ifdef INSTA360_HAS_OPENCV_CUDA
            cv::cuda::GpuMat d_input;
            bool input_uploaded_to_cuda = false;
            if (cuda_remap_available_) {
                try {
                    d_input.upload(input);
                    input_uploaded_to_cuda = true;
                } catch (const cv::Exception& e) {
                    if (!cuda_runtime_warning_logged_) {
                        RCLCPP_WARN(get_logger(), "Uploading equirectangular input to CUDA failed: %s; using CPU remap.", e.what());
                        cuda_runtime_warning_logged_ = true;
                    }
                }
            }
#endif
            for (const auto& map : maps_) {
                cv::Mat output;
#ifdef INSTA360_HAS_OPENCV_CUDA
                if (!input_uploaded_to_cuda || !cudaRemap(d_input, output, map.d_map_x, map.d_map_y,
                                                          cv::BORDER_WRAP, cv::Scalar())) {
                    cv::remap(input, output, map.map_x, map.map_y, interpolation_flag_, cv::BORDER_WRAP);
                }
#else
                cv::remap(input, output, map.map_x, map.map_y, interpolation_flag_, cv::BORDER_WRAP);
#endif
                outputs.push_back(std::move(output));
            }
        } else {
            cv::Mat front;
            cv::Mat back;
            if (!splitDualFisheye(input, front, back)) {
                return;
            }
            balanceBackExposure(front, back);
            if (front.cols != crop_width_ || front.rows != crop_height_ || maps_.empty()) {
                initDualFisheyeMaps(front.cols, front.rows);
            }

#ifdef INSTA360_HAS_OPENCV_CUDA
            cv::cuda::GpuMat d_front;
            cv::cuda::GpuMat d_back;
            bool fisheye_uploaded_to_cuda = false;
            if (cuda_remap_available_) {
                try {
                    d_front.upload(front);
                    d_back.upload(back);
                    fisheye_uploaded_to_cuda = true;
                } catch (const cv::Exception& e) {
                    if (!cuda_runtime_warning_logged_) {
                        RCLCPP_WARN(get_logger(), "Uploading dual fisheye images to CUDA failed: %s; using CPU remap.", e.what());
                        cuda_runtime_warning_logged_ = true;
                    }
                }
            }
#endif

            for (const auto& map : maps_) {
                cv::Mat front_output;
                cv::Mat back_output;
                cv::Mat output = cv::Mat::zeros(output_height_, output_width_, input.type());
#ifdef INSTA360_HAS_OPENCV_CUDA
                const bool front_done = fisheye_uploaded_to_cuda &&
                    cudaRemap(d_front, front_output, map.d_front_map_x, map.d_front_map_y,
                              cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
                const bool back_done = fisheye_uploaded_to_cuda &&
                    cudaRemap(d_back, back_output, map.d_back_map_x, map.d_back_map_y,
                              cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
                if (!front_done) {
                    cv::remap(front, front_output, map.front_map_x, map.front_map_y,
                              interpolation_flag_, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
                }
                if (!back_done) {
                    cv::remap(back, back_output, map.back_map_x, map.back_map_y,
                              interpolation_flag_, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
                }
#else
                cv::remap(front, front_output, map.front_map_x, map.front_map_y,
                          interpolation_flag_, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
                cv::remap(back, back_output, map.back_map_x, map.back_map_y,
                          interpolation_flag_, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
#endif
                if (seam_blend_deg_ <= 1e-6) {
                    cv::Mat front_mask;
                    cv::threshold(map.front_weight, front_mask, 0.5, 255.0, cv::THRESH_BINARY);
                    front_mask.convertTo(front_mask, CV_8U);
                    front_output.copyTo(output, front_mask);
                    back_output.copyTo(output, ~front_mask);
                } else {
                    cv::Mat front_float;
                    cv::Mat back_float;
                    cv::Mat weight_channels;
                    cv::Mat blended;
                    std::vector<cv::Mat> weights(3, map.front_weight);
                    cv::merge(weights, weight_channels);
                    front_output.convertTo(front_float, CV_32F);
                    back_output.convertTo(back_float, CV_32F);
                    cv::multiply(front_float, weight_channels, front_float);
                    cv::multiply(back_float, cv::Scalar::all(1.0) - weight_channels, back_float);
                    cv::add(front_float, back_float, blended);
                    blended.convertTo(output, input.type());
                }
                outputs.push_back(std::move(output));
            }
        }

        publishOutputs(msg, outputs);
    }

    std::string input_projection_;
    std::string input_topic_;
    std::string output_namespace_;
    std::string frame_id_prefix_;
    std::string interpolation_;
    std::string projection_model_;
    int output_width_{960};
    int output_height_{960};
    double max_output_fps_{0.0};
    int input_width_{0};
    int input_height_{0};
    int crop_width_{0};
    int crop_height_{0};
    int crop_size_{0};
    int interpolation_flag_{cv::INTER_LINEAR};
    bool use_cuda_remap_{true};
    bool cuda_remap_available_{false};
    bool cuda_runtime_warning_logged_{false};
    double default_fov_deg_{90.0};
    double fisheye_radius_scale_{1.0};
    double seam_blend_deg_{0.0};
    double seam_z_offset_{0.0};
    double cx_offset_{0.0};
    double cy_offset_{0.0};
    double front_cx_offset_{0.0};
    double front_cy_offset_{0.0};
    double back_cx_offset_{0.0};
    double back_cy_offset_{0.0};
    double back_translation_z_offset_{0.0};
    bool exposure_balance_{true};
    double exposure_balance_alpha_{0.05};
    double exposure_balance_max_gain_{1.35};
    double exposure_balance_radius_scale_{0.70};
    int exposure_balance_lock_after_frames_{45};
    int exposure_balance_frames_{0};
    bool exposure_gain_initialized_{false};
    bool exposure_balance_locked_{false};
    cv::Scalar back_exposure_gain_{1.0, 1.0, 1.0, 1.0};
    cv::Mat exposure_mask_;
    std::vector<double> translation_;
    std::vector<double> rotation_deg_back_to_front_;
    double sdk_source_width_{10752.0};
    double sdk_source_height_{5376.0};
    std::vector<double> front_lens_center_;
    double front_lens_radius_{2653.695};
    std::vector<double> front_lens_coeff4_;
    std::vector<double> back_lens_center_;
    double back_lens_radius_{2659.246};
    std::vector<double> back_lens_coeff4_;
    SplitLayout current_layout_;
    cv::Matx33d back_to_front_rotation_{cv::Matx33d::eye()};
    cv::Vec3d back_to_front_translation_{0.0, 0.0, 0.0};
    std::vector<std::string> camera_names_;
    std::vector<double> yaw_deg_;
    std::vector<double> pitch_deg_;
    std::vector<double> roll_deg_;
    std::vector<double> fov_deg_;
    std::vector<CameraMap> maps_;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> publishers_;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr> camera_info_publishers_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
    rclcpp::Time last_output_time_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VirtualCamerasNode>());
    rclcpp::shutdown();
    return 0;
}
