#include <iostream>
#include <thread>
#include <string>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <vector>

#include <opencv2/opencv.hpp>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include "cv_bridge/cv_bridge.h"
#include "sensor_msgs/image_encodings.hpp"

extern "C" {
    #include <libavcodec/avcodec.h>
    #include <libavformat/avformat.h>
    #include <libswscale/swscale.h>
    #include <libavutil/imgutils.h>
}

#include <gst/gst.h>
#include <gst/app/gstappsrc.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video.h>

static enum AVPixelFormat get_hw_format(AVCodecContext *ctx, const enum AVPixelFormat *pix_fmts) {
    (void)ctx;

    const enum AVPixelFormat *p;
    for (p = pix_fmts; *p != AV_PIX_FMT_NONE; p++) {
        if (*p == AV_PIX_FMT_CUDA) {
            return *p;
        }
    }
    return AV_PIX_FMT_NONE;
}

class H264DecoderNode : public rclcpp::Node {
private:
    struct CompressedPacket {
        std_msgs::msg::Header header;
        std::vector<uint8_t> data;
    };

    int current_stream_width_ = 0;
    int current_stream_height_ = 0;
    int current_output_width_ = 0;
    int current_output_height_ = 0;

    AVCodec* codec_ = nullptr;
    AVCodecContext* codec_ctx_ = nullptr;
    AVCodecParserContext* parser_ctx_ = nullptr;
    AVPacket* pkt_ = nullptr;
    AVFrame* hw_frame_ = nullptr;
    AVFrame* sw_frame_ = nullptr;
    SwsContext* sws_ctx_ = nullptr;
    cv::Mat bgr_frame_;
    AVBufferRef *hw_device_ctx_ = nullptr;
    enum AVHWDeviceType hw_type_ = AV_HWDEVICE_TYPE_NONE;
    int sws_src_width_ = 0;
    int sws_src_height_ = 0;
    AVPixelFormat sws_src_format_ = AV_PIX_FMT_NONE;
    int sws_dst_width_ = 0;
    int sws_dst_height_ = 0;

    bool use_gstreamer_decoder_ = true;
    std::string gstreamer_pipeline_desc_;
    bool swap_red_blue_ = false;

    GstElement* gst_pipeline_ = nullptr;
    GstElement* gst_appsrc_ = nullptr;
    GstElement* gst_appsink_ = nullptr;

    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;

    std::thread decoder_thread_;
    std::thread publisher_thread_;
    std::queue<CompressedPacket> compressed_packet_queue_;
    std::queue<cv::Mat> frame_publish_queue_;
    std::mutex compressed_queue_mutex_;
    std::mutex queue_mutex_;
    std::condition_variable compressed_queue_cv_;
    std::condition_variable queue_cv_;
    std::atomic<bool> stop_decoder_thread_{false};
    std::atomic<bool> stop_publisher_thread_{false};
    std::atomic<bool> need_decoder_resync_{false};
    size_t max_queue_size_ = 1;
    size_t max_compressed_queue_size_ = 30;
    size_t dropped_compressed_packets_ = 0;
    size_t dropped_publish_frames_ = 0;
    size_t decoder_resync_count_ = 0;
    bool seen_sps_ = false;
    bool seen_pps_ = false;

    std::string decoder_name_ = "h264_v4l2m2m";
    int decoder_threads_ = 1;
    int skip_frame_ = 0;
    int frame_counter_ = 0;
    bool i_frame_only_ = false;
    bool waiting_for_keyframe_ = true;
    int output_width_ = 640;
    int output_height_ = 320;
    int expected_stream_width_ = 0;
    int expected_stream_height_ = 0;
    size_t unexpected_stream_resolution_count_ = 0;

    static bool ContainsH264NalType(const uint8_t* data, size_t size, uint8_t target_type) {
        if (!data || size < 5) {
            return false;
        }

        for (size_t i = 0; i + 4 < size; ++i) {
            size_t nal_offset = size;

            if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) {
                nal_offset = i + 3;
            } else if (i + 4 < size &&
                       data[i] == 0 && data[i + 1] == 0 &&
                       data[i + 2] == 0 && data[i + 3] == 1) {
                nal_offset = i + 4;
            }

            if (nal_offset < size) {
                const uint8_t nal_type = data[nal_offset] & 0x1f;
                if (nal_type == target_type) {
                    return true;
                }
                i = nal_offset;
            }
        }

        return false;
    }

    bool PacketLooksKeyframe(const AVPacket* packet) const {
        if (!packet || packet->size <= 0 || !packet->data) {
            return false;
        }
        if ((packet->flags & AV_PKT_FLAG_KEY) != 0) {
            return true;
        }
        if (parser_ctx_ && parser_ctx_->key_frame == 1) {
            return true;
        }
        return ContainsH264NalType(packet->data, static_cast<size_t>(packet->size), 5);
    }

    void WaitForKeyframeAfterPacketDrop() {
        waiting_for_keyframe_ = true;
        ++decoder_resync_count_;
        RCLCPP_WARN(
            this->get_logger(),
            "H.264 decoder resync #%zu: dropped queued packets and waiting for next keyframe.",
            decoder_resync_count_);
    }

    void DrainGStreamerBus() {
        if (!gst_pipeline_) {
            return;
        }

        GstBus* bus = gst_element_get_bus(gst_pipeline_);
        if (!bus) {
            return;
        }

        while (true) {
            GstMessage* msg = gst_bus_pop(bus);
            if (!msg) {
                break;
            }

            switch (GST_MESSAGE_TYPE(msg)) {
                case GST_MESSAGE_ERROR: {
                    GError* err = nullptr;
                    gchar* debug = nullptr;
                    gst_message_parse_error(msg, &err, &debug);
                    RCLCPP_ERROR(
                        this->get_logger(),
                        "GStreamer error: %s; debug: %s",
                        err ? err->message : "unknown",
                        debug ? debug : "none");
                    if (err) {
                        g_error_free(err);
                    }
                    if (debug) {
                        g_free(debug);
                    }
                    break;
                }

                case GST_MESSAGE_WARNING: {
                    GError* err = nullptr;
                    gchar* debug = nullptr;
                    gst_message_parse_warning(msg, &err, &debug);
                    RCLCPP_WARN(
                        this->get_logger(),
                        "GStreamer warning: %s; debug: %s",
                        err ? err->message : "unknown",
                        debug ? debug : "none");
                    if (err) {
                        g_error_free(err);
                    }
                    if (debug) {
                        g_free(debug);
                    }
                    break;
                }

                default:
                    break;
            }

            gst_message_unref(msg);
        }

        gst_object_unref(bus);
    }

    bool InitGStreamerDecoder() {
        gst_init(nullptr, nullptr);

        if (gstreamer_pipeline_desc_.empty()) {
            gstreamer_pipeline_desc_ =
                "appsrc name=src is-live=true format=time do-timestamp=true block=false "
                "! h264parse "
                "! nvv4l2decoder "
                "! nvvidconv "
                "! video/x-raw,format=(string)BGRx "
                "! videoconvert "
                "! video/x-raw,format=(string)BGR "
                "! appsink name=sink sync=false max-buffers=1 drop=true";
        }

        GError* error = nullptr;
        gst_pipeline_ = gst_parse_launch(gstreamer_pipeline_desc_.c_str(), &error);

        if (!gst_pipeline_) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to create GStreamer pipeline: %s",
                error ? error->message : "unknown error");
            if (error) {
                g_error_free(error);
            }
            return false;
        }

        if (error) {
            RCLCPP_WARN(this->get_logger(), "GStreamer pipeline warning: %s", error->message);
            g_error_free(error);
        }

        gst_appsrc_ = gst_bin_get_by_name(GST_BIN(gst_pipeline_), "src");
        gst_appsink_ = gst_bin_get_by_name(GST_BIN(gst_pipeline_), "sink");

        if (!gst_appsrc_ || !gst_appsink_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to get appsrc/appsink from GStreamer pipeline");
            CleanupGStreamerDecoder();
            return false;
        }

        g_object_set(
            G_OBJECT(gst_appsrc_),
            "stream-type", GST_APP_STREAM_TYPE_STREAM,
            "format", GST_FORMAT_TIME,
            "is-live", TRUE,
            "do-timestamp", TRUE,
            "block", FALSE,
            nullptr);

        g_object_set(
            G_OBJECT(gst_appsink_),
            "emit-signals", FALSE,
            "sync", FALSE,
            "max-buffers", 1,
            "drop", TRUE,
            nullptr);

        GstStateChangeReturn ret = gst_element_set_state(gst_pipeline_, GST_STATE_PLAYING);
        if (ret == GST_STATE_CHANGE_FAILURE) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set GStreamer pipeline to PLAYING");
            DrainGStreamerBus();
            CleanupGStreamerDecoder();
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "Using Jetson GStreamer H.264 decoder pipeline:");
        RCLCPP_INFO(this->get_logger(), "%s", gstreamer_pipeline_desc_.c_str());

        return true;
    }

    void CleanupGStreamerDecoder() {
        if (gst_pipeline_) {
            gst_element_set_state(gst_pipeline_, GST_STATE_NULL);
        }

        if (gst_appsrc_) {
            gst_object_unref(gst_appsrc_);
            gst_appsrc_ = nullptr;
        }

        if (gst_appsink_) {
            gst_object_unref(gst_appsink_);
            gst_appsink_ = nullptr;
        }

        if (gst_pipeline_) {
            gst_object_unref(gst_pipeline_);
            gst_pipeline_ = nullptr;
        }
    }

    void InitFFmpegDecoder() {
        hw_type_ = AV_HWDEVICE_TYPE_NONE;

        codec_ = avcodec_find_decoder_by_name(decoder_name_.c_str());
        if (!codec_) {
            RCLCPP_WARN(
                this->get_logger(),
                "Named H.264 decoder '%s' not available, falling back to default decoder",
                decoder_name_.c_str());
            hw_type_ = AV_HWDEVICE_TYPE_NONE;
            codec_ = avcodec_find_decoder(AV_CODEC_ID_H264);
            if (!codec_) {
                RCLCPP_ERROR(this->get_logger(), "No H.264 decoder available");
                return;
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "Using H.264 decoder: %s", decoder_name_.c_str());
        }

        if (hw_type_ != AV_HWDEVICE_TYPE_NONE) {
            int err = av_hwdevice_ctx_create(&hw_device_ctx_, hw_type_, nullptr, nullptr, 0);
            if (err < 0) {
                RCLCPP_WARN(this->get_logger(), "Failed to create hardware device context, falling back to software");
                hw_type_ = AV_HWDEVICE_TYPE_NONE;
                codec_ = avcodec_find_decoder(AV_CODEC_ID_H264);
                if (!codec_) {
                    RCLCPP_ERROR(this->get_logger(), "No H.264 decoder available");
                    return;
                }
            }
        }

        parser_ctx_ = av_parser_init(codec_->id);
        if (!parser_ctx_) {
            CleanupFFmpegDecoder();
            return;
        }

        codec_ctx_ = avcodec_alloc_context3(codec_);
        if (!codec_ctx_) {
            CleanupFFmpegDecoder();
            return;
        }

        if (decoder_threads_ > 0) {
            codec_ctx_->thread_count = decoder_threads_;
            codec_ctx_->thread_type = FF_THREAD_FRAME | FF_THREAD_SLICE;
        }

        codec_ctx_->flags2 |= AV_CODEC_FLAG2_FAST;

        if (hw_type_ != AV_HWDEVICE_TYPE_NONE && hw_device_ctx_) {
            codec_ctx_->hw_device_ctx = av_buffer_ref(hw_device_ctx_);
            codec_ctx_->get_format = get_hw_format;
        }

        if (avcodec_open2(codec_ctx_, codec_, nullptr) < 0) {
            RCLCPP_WARN(
                this->get_logger(),
                "Failed to open H.264 decoder '%s', falling back to software h264",
                decoder_name_.c_str());

            if (codec_ctx_) {
                avcodec_free_context(&codec_ctx_);
                codec_ctx_ = nullptr;
            }

            codec_ = avcodec_find_decoder(AV_CODEC_ID_H264);
            if (!codec_) {
                RCLCPP_ERROR(this->get_logger(), "No software H.264 decoder available");
                CleanupFFmpegDecoder();
                return;
            }

            codec_ctx_ = avcodec_alloc_context3(codec_);
            if (!codec_ctx_) {
                CleanupFFmpegDecoder();
                return;
            }

            if (decoder_threads_ > 0) {
                codec_ctx_->thread_count = decoder_threads_;
                codec_ctx_->thread_type = FF_THREAD_FRAME | FF_THREAD_SLICE;
            }

            codec_ctx_->flags2 |= AV_CODEC_FLAG2_FAST;

            if (avcodec_open2(codec_ctx_, codec_, nullptr) < 0) {
                RCLCPP_ERROR(this->get_logger(), "Failed to open software h264 decoder");
                CleanupFFmpegDecoder();
                return;
            }

            RCLCPP_INFO(this->get_logger(), "Using fallback H.264 decoder: h264");
        }

        pkt_ = av_packet_alloc();
        if (!pkt_) {
            CleanupFFmpegDecoder();
            return;
        }

        hw_frame_ = av_frame_alloc();
        if (!hw_frame_) {
            CleanupFFmpegDecoder();
            return;
        }

        if (hw_type_ != AV_HWDEVICE_TYPE_NONE) {
            sw_frame_ = av_frame_alloc();
            if (!sw_frame_) {
                CleanupFFmpegDecoder();
                return;
            }
        }
    }

    void PublisherThreadLoop() {
        while (!stop_publisher_thread_) {
            cv::Mat frame_to_publish;

            {
                std::unique_lock<std::mutex> lock(queue_mutex_);
                queue_cv_.wait(lock, [this] {
                    return !frame_publish_queue_.empty() || stop_publisher_thread_;
                });

                if (stop_publisher_thread_ && frame_publish_queue_.empty()) {
                    break;
                }

                if (frame_publish_queue_.empty()) {
                    continue;
                }

                frame_to_publish = frame_publish_queue_.front();
                frame_publish_queue_.pop();
            }

            if (!frame_to_publish.empty() && publisher_) {
                auto img_msg = std::make_unique<sensor_msgs::msg::Image>();

                std_msgs::msg::Header header;
                header.stamp = this->get_clock()->now();
                header.frame_id = "camera_frame";

                cv_bridge::CvImage cv_image(
                    header,
                    sensor_msgs::image_encodings::BGR8,
                    frame_to_publish);

                cv_image.toImageMsg(*img_msg);
                publisher_->publish(std::move(img_msg));
            }
        }
    }

    void DecoderThreadLoop() {
        while (!stop_decoder_thread_) {
            CompressedPacket packet;

            {
                std::unique_lock<std::mutex> lock(compressed_queue_mutex_);
                compressed_queue_cv_.wait(lock, [this] {
                    return !compressed_packet_queue_.empty() || stop_decoder_thread_;
                });

                if (stop_decoder_thread_ && compressed_packet_queue_.empty()) {
                    break;
                }

                if (compressed_packet_queue_.empty()) {
                    continue;
                }

                packet = std::move(compressed_packet_queue_.front());
                compressed_packet_queue_.pop();
            }

            if (use_gstreamer_decoder_) {
                DecodeCompressedPacketGStreamer(packet);
            } else {
                DecodeCompressedPacketFFmpeg(packet);
            }
        }
    }

    void DecodeAndDisplayPacketFFmpeg(AVPacket* packet) {
        int ret = avcodec_send_packet(codec_ctx_, packet);
        if (ret < 0) {
            return;
        }

        while (ret >= 0) {
            ret = avcodec_receive_frame(codec_ctx_, hw_frame_);
            if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
                return;
            } else if (ret < 0) {
                return;
            }

            AVFrame* frame_to_display = hw_frame_;

            if (hw_frame_->format == AV_PIX_FMT_CUDA || hw_frame_->format == AV_PIX_FMT_VAAPI) {
                if (!sw_frame_) {
                    av_frame_unref(hw_frame_);
                    continue;
                }

                if (av_hwframe_transfer_data(sw_frame_, hw_frame_, 0) < 0) {
                    av_frame_unref(hw_frame_);
                    continue;
                }

                frame_to_display = sw_frame_;
            }

            if (frame_to_display->width != current_stream_width_ ||
                frame_to_display->height != current_stream_height_) {
                current_stream_width_ = frame_to_display->width;
                current_stream_height_ = frame_to_display->height;

                RCLCPP_INFO(
                    this->get_logger(),
                    "[FFmpeg Decoder] Decoded stream resolution: %d x %d",
                    current_stream_width_,
                    current_stream_height_);
            }

            if (expected_stream_width_ > 0 && expected_stream_height_ > 0 &&
                (frame_to_display->width != expected_stream_width_ ||
                 frame_to_display->height != expected_stream_height_)) {
                ++unexpected_stream_resolution_count_;

                if (unexpected_stream_resolution_count_ == 1 ||
                    unexpected_stream_resolution_count_ % 30 == 0) {
                    RCLCPP_ERROR(
                        this->get_logger(),
                        "Dropping unexpected H.264 stream resolution %dx%d; expected %dx%d. "
                        "This usually means another publisher or stale CameraSDK stream is mixed into %s.",
                        frame_to_display->width,
                        frame_to_display->height,
                        expected_stream_width_,
                        expected_stream_height_,
                        subscription_ ? subscription_->get_topic_name() : "/dual_fisheye/image/compressed");
                }

                av_frame_unref(hw_frame_);
                if (frame_to_display == sw_frame_) {
                    av_frame_unref(sw_frame_);
                }
                continue;
            }

            int dst_width = frame_to_display->width;
            int dst_height = frame_to_display->height;

            if (output_width_ > 0 && output_height_ > 0) {
                dst_width = output_width_;
                dst_height = output_height_;
            } else if (output_width_ > 0) {
                dst_width = output_width_;
                dst_height = static_cast<int>(
                    static_cast<double>(frame_to_display->height) *
                    static_cast<double>(dst_width) /
                    static_cast<double>(frame_to_display->width));
            } else if (output_height_ > 0) {
                dst_height = output_height_;
                dst_width = static_cast<int>(
                    static_cast<double>(frame_to_display->width) *
                    static_cast<double>(dst_height) /
                    static_cast<double>(frame_to_display->height));
            }

            const AVPixelFormat src_format = static_cast<AVPixelFormat>(frame_to_display->format);

            const bool sws_needs_recreate =
                !sws_ctx_ ||
                sws_src_width_ != frame_to_display->width ||
                sws_src_height_ != frame_to_display->height ||
                sws_src_format_ != src_format ||
                sws_dst_width_ != dst_width ||
                sws_dst_height_ != dst_height;

            if (sws_needs_recreate &&
                frame_to_display->width > 0 &&
                frame_to_display->height > 0 &&
                dst_width > 0 &&
                dst_height > 0) {
                if (sws_ctx_) {
                    sws_freeContext(sws_ctx_);
                    sws_ctx_ = nullptr;
                }

                sws_ctx_ = sws_getContext(
                    frame_to_display->width,
                    frame_to_display->height,
                    src_format,
                    dst_width,
                    dst_height,
                    AV_PIX_FMT_BGR24,
                    SWS_FAST_BILINEAR,
                    nullptr,
                    nullptr,
                    nullptr);

                if (!sws_ctx_) {
                    av_frame_unref(hw_frame_);
                    if (frame_to_display == sw_frame_) {
                        av_frame_unref(sw_frame_);
                    }
                    return;
                }

                sws_src_width_ = frame_to_display->width;
                sws_src_height_ = frame_to_display->height;
                sws_src_format_ = src_format;
                sws_dst_width_ = dst_width;
                sws_dst_height_ = dst_height;

                bgr_frame_.create(dst_height, dst_width, CV_8UC3);

                if (dst_width != current_output_width_ || dst_height != current_output_height_) {
                    current_output_width_ = dst_width;
                    current_output_height_ = dst_height;
                    RCLCPP_INFO(
                        this->get_logger(),
                        "[FFmpeg Decoder] Publishing image resolution: %d x %d",
                        dst_width,
                        dst_height);
                }
            }

            if (sws_ctx_ && !bgr_frame_.empty()) {
                uint8_t* dst_data[4] = { bgr_frame_.data, nullptr, nullptr, nullptr };
                int dst_linesize[4] = { static_cast<int>(bgr_frame_.step[0]), 0, 0, 0 };

                sws_scale(
                    sws_ctx_,
                    reinterpret_cast<const uint8_t* const*>(frame_to_display->data),
                    frame_to_display->linesize,
                    0,
                    frame_to_display->height,
                    dst_data,
                    dst_linesize);

                bool should_publish = true;

                if (skip_frame_ > 0 && !i_frame_only_) {
                    should_publish = (frame_counter_++ % (skip_frame_ + 1) == 0);
                }

                if (should_publish) {
                    cv::Mat frame_copy = bgr_frame_.clone();

                    {
                        std::lock_guard<std::mutex> lock(queue_mutex_);
                        while (frame_publish_queue_.size() >= max_queue_size_) {
                            frame_publish_queue_.pop();
                            ++dropped_publish_frames_;
                        }
                        frame_publish_queue_.push(frame_copy);
                    }

                    queue_cv_.notify_one();
                }
            }

            av_frame_unref(hw_frame_);
            if (frame_to_display == sw_frame_) {
                av_frame_unref(sw_frame_);
            }
        }
    }

    void DecodeCompressedPacketGStreamer(const CompressedPacket& packet) {
        if (!gst_appsrc_ || !gst_appsink_ || packet.data.empty()) {
            return;
        }

        if (need_decoder_resync_.exchange(false)) {
            WaitForKeyframeAfterPacketDrop();
        }

        const bool packet_has_sps = ContainsH264NalType(packet.data.data(), packet.data.size(), 7);
        const bool packet_has_pps = ContainsH264NalType(packet.data.data(), packet.data.size(), 8);
        const bool packet_has_idr = ContainsH264NalType(packet.data.data(), packet.data.size(), 5);

        seen_sps_ = seen_sps_ || packet_has_sps;
        seen_pps_ = seen_pps_ || packet_has_pps;

        if (!seen_sps_ || !seen_pps_) {
            return;
        }

        if (waiting_for_keyframe_) {
            if (!packet_has_idr) {
                return;
            }

            waiting_for_keyframe_ = false;
            RCLCPP_INFO(this->get_logger(), "H.264 keyframe received; GStreamer decoder output resumed.");
        }

        GstBuffer* in_buffer = gst_buffer_new_allocate(nullptr, packet.data.size(), nullptr);
        if (!in_buffer) {
            return;
        }

        gst_buffer_fill(in_buffer, 0, packet.data.data(), packet.data.size());

        GstFlowReturn push_ret = gst_app_src_push_buffer(GST_APP_SRC(gst_appsrc_), in_buffer);
        if (push_ret != GST_FLOW_OK) {
            RCLCPP_WARN(
                this->get_logger(),
                "Failed to push H.264 buffer to GStreamer appsrc: %d",
                static_cast<int>(push_ret));
            DrainGStreamerBus();
            return;
        }

        DrainGStreamerBus();

        while (true) {
            GstSample* sample = gst_app_sink_try_pull_sample(
                GST_APP_SINK(gst_appsink_),
                2 * GST_MSECOND);

            if (!sample) {
                break;
            }

            GstCaps* caps = gst_sample_get_caps(sample);
            GstBuffer* out_buffer = gst_sample_get_buffer(sample);

            if (!caps || !out_buffer) {
                gst_sample_unref(sample);
                continue;
            }

            GstVideoInfo info;
            if (!gst_video_info_from_caps(&info, caps)) {
                gst_sample_unref(sample);
                continue;
            }

            const int width = GST_VIDEO_INFO_WIDTH(&info);
            const int height = GST_VIDEO_INFO_HEIGHT(&info);
            const int stride = GST_VIDEO_INFO_PLANE_STRIDE(&info, 0);

            if (width <= 0 || height <= 0 || stride <= 0) {
                gst_sample_unref(sample);
                continue;
            }

            if (width != current_stream_width_ || height != current_stream_height_) {
                current_stream_width_ = width;
                current_stream_height_ = height;

                RCLCPP_INFO(
                    this->get_logger(),
                    "[GStreamer Decoder] Decoded stream resolution: %d x %d",
                    width,
                    height);
            }

            if (expected_stream_width_ > 0 && expected_stream_height_ > 0 &&
                (width != expected_stream_width_ || height != expected_stream_height_)) {
                ++unexpected_stream_resolution_count_;

                if (unexpected_stream_resolution_count_ == 1 ||
                    unexpected_stream_resolution_count_ % 30 == 0) {
                    RCLCPP_ERROR(
                        this->get_logger(),
                        "Dropping unexpected H.264 stream resolution %dx%d; expected %dx%d.",
                        width,
                        height,
                        expected_stream_width_,
                        expected_stream_height_);
                }

                gst_sample_unref(sample);
                continue;
            }

            GstMapInfo map;
            if (!gst_buffer_map(out_buffer, &map, GST_MAP_READ)) {
                gst_sample_unref(sample);
                continue;
            }

            cv::Mat bgr_view(
                height,
                width,
                CV_8UC3,
                static_cast<void*>(map.data),
                static_cast<size_t>(stride));

            int dst_width = width;
            int dst_height = height;

            if (output_width_ > 0 && output_height_ > 0) {
                dst_width = output_width_;
                dst_height = output_height_;
            } else if (output_width_ > 0) {
                dst_width = output_width_;
                dst_height = static_cast<int>(
                    static_cast<double>(height) *
                    static_cast<double>(dst_width) /
                    static_cast<double>(width));
            } else if (output_height_ > 0) {
                dst_height = output_height_;
                dst_width = static_cast<int>(
                    static_cast<double>(width) *
                    static_cast<double>(dst_height) /
                    static_cast<double>(height));
            }

            cv::Mat frame_out;

            if (dst_width != width || dst_height != height) {
                cv::resize(
                    bgr_view,
                    frame_out,
                    cv::Size(dst_width, dst_height),
                    0,
                    0,
                    cv::INTER_LINEAR);
            } else {
                frame_out = bgr_view.clone();
            }

            if (swap_red_blue_) {
                cv::cvtColor(frame_out, frame_out, cv::COLOR_BGR2RGB);
            }

            gst_buffer_unmap(out_buffer, &map);
            gst_sample_unref(sample);

            bool should_publish = true;

            if (i_frame_only_) {
                should_publish = packet_has_idr;
            } else if (skip_frame_ > 0) {
                should_publish = (frame_counter_++ % (skip_frame_ + 1) == 0);
            }

            if (should_publish) {
                {
                    std::lock_guard<std::mutex> lock(queue_mutex_);

                    while (frame_publish_queue_.size() >= max_queue_size_) {
                        frame_publish_queue_.pop();
                        ++dropped_publish_frames_;
                    }

                    frame_publish_queue_.push(frame_out);
                }

                queue_cv_.notify_one();
            }

            if (dst_width != current_output_width_ || dst_height != current_output_height_) {
                current_output_width_ = dst_width;
                current_output_height_ = dst_height;

                RCLCPP_INFO(
                    this->get_logger(),
                    "[GStreamer Decoder] Publishing image resolution: %d x %d",
                    dst_width,
                    dst_height);
            }
        }
    }

    void CleanupFFmpegDecoder() {
        if (sws_ctx_) {
            sws_freeContext(sws_ctx_);
            sws_ctx_ = nullptr;
        }

        sws_src_width_ = 0;
        sws_src_height_ = 0;
        sws_src_format_ = AV_PIX_FMT_NONE;
        sws_dst_width_ = 0;
        sws_dst_height_ = 0;

        if (sw_frame_) {
            av_frame_free(&sw_frame_);
            sw_frame_ = nullptr;
        }

        if (hw_frame_) {
            av_frame_free(&hw_frame_);
            hw_frame_ = nullptr;
        }

        if (pkt_) {
            av_packet_free(&pkt_);
            pkt_ = nullptr;
        }

        if (codec_ctx_) {
            avcodec_close(codec_ctx_);
            avcodec_free_context(&codec_ctx_);
            codec_ctx_ = nullptr;
        }

        if (parser_ctx_) {
            av_parser_close(parser_ctx_);
            parser_ctx_ = nullptr;
        }

        if (hw_device_ctx_) {
            av_buffer_unref(&hw_device_ctx_);
            hw_device_ctx_ = nullptr;
        }

        codec_ = nullptr;
    }

    void DecodeCompressedPacketFFmpeg(const CompressedPacket& packet) {
        if (!codec_ctx_ || !parser_ctx_ || !pkt_ || !hw_frame_) {
            return;
        }

        if (need_decoder_resync_.exchange(false)) {
            WaitForKeyframeAfterPacketDrop();
        }

        const bool packet_has_sps = ContainsH264NalType(packet.data.data(), packet.data.size(), 7);
        const bool packet_has_pps = ContainsH264NalType(packet.data.data(), packet.data.size(), 8);

        seen_sps_ = seen_sps_ || packet_has_sps;
        seen_pps_ = seen_pps_ || packet_has_pps;

        if (!seen_sps_ || !seen_pps_) {
            return;
        }

        const uint8_t* cur_data = packet.data.data();
        size_t remaining_size = packet.data.size();

        while (remaining_size > 0) {
            int bytes_parsed = av_parser_parse2(
                parser_ctx_,
                codec_ctx_,
                &pkt_->data,
                &pkt_->size,
                cur_data,
                static_cast<int>(remaining_size),
                AV_NOPTS_VALUE,
                AV_NOPTS_VALUE,
                0);

            if (bytes_parsed < 0) {
                break;
            }

            cur_data += bytes_parsed;
            remaining_size -= bytes_parsed;

            if (pkt_->size > 0) {
                const bool is_keyframe = PacketLooksKeyframe(pkt_);

                if (waiting_for_keyframe_) {
                    if (!is_keyframe) {
                        continue;
                    }

                    waiting_for_keyframe_ = false;
                    RCLCPP_INFO(this->get_logger(), "H.264 keyframe received; decoder output resumed.");
                }

                if (!i_frame_only_ || is_keyframe) {
                    DecodeAndDisplayPacketFFmpeg(pkt_);
                }
            }
        }
    }

    void compressed_image_callback(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
        if (msg->format != "h264" || msg->data.empty()) {
            return;
        }

        CompressedPacket packet;
        packet.header = msg->header;
        packet.data = msg->data;

        {
            std::lock_guard<std::mutex> lock(compressed_queue_mutex_);

            if (compressed_packet_queue_.size() >= max_compressed_queue_size_) {
                while (!compressed_packet_queue_.empty()) {
                    compressed_packet_queue_.pop();
                }

                ++dropped_compressed_packets_;
                need_decoder_resync_ = true;

                if (dropped_compressed_packets_ == 1 ||
                    dropped_compressed_packets_ % 100 == 0) {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "Compressed packet queue full; cleared queue %zu times and requested H.264 keyframe resync.",
                        dropped_compressed_packets_);
                }
            }

            compressed_packet_queue_.push(std::move(packet));
        }

        compressed_queue_cv_.notify_one();
    }

public:
    H264DecoderNode() : Node("h264_decoder_node") {
        this->declare_parameter("compressed_topic", "/dual_fisheye/image/compressed");
        this->declare_parameter("uncompressed_topic", "/dual_fisheye/image");
        this->declare_parameter("skip_frame", 0);
        this->declare_parameter("i_frame_only", false);
        this->declare_parameter("use_gstreamer_decoder", true);
        this->declare_parameter("gstreamer_pipeline", "");
        this->declare_parameter("swap_red_blue", false);
        this->declare_parameter("decoder_name", "h264_v4l2m2m");
        this->declare_parameter("decoder_threads", 1);
        this->declare_parameter("max_queue_size", 1);
        this->declare_parameter("compressed_queue_size", 30);
        this->declare_parameter("output_width", 640);
        this->declare_parameter("output_height", 320);
        // Zero means accept the dimensions reported by the selected CameraSDK stream.
        // This keeps video_resolution as the only user-facing resolution setting.
        this->declare_parameter("expected_stream_width", 0);
        this->declare_parameter("expected_stream_height", 0);

        std::string subscribe_topic = this->get_parameter("compressed_topic").as_string();
        std::string publish_topic = this->get_parameter("uncompressed_topic").as_string();

        skip_frame_ = this->get_parameter("skip_frame").as_int();
        i_frame_only_ = this->get_parameter("i_frame_only").as_bool();
        use_gstreamer_decoder_ = this->get_parameter("use_gstreamer_decoder").as_bool();
        gstreamer_pipeline_desc_ = this->get_parameter("gstreamer_pipeline").as_string();
        swap_red_blue_ = this->get_parameter("swap_red_blue").as_bool();
        decoder_name_ = this->get_parameter("decoder_name").as_string();
        decoder_threads_ = this->get_parameter("decoder_threads").as_int();

        const int max_queue_size = this->get_parameter("max_queue_size").as_int();
        if (max_queue_size > 0) {
            max_queue_size_ = static_cast<size_t>(max_queue_size);
        }

        const int compressed_queue_size = this->get_parameter("compressed_queue_size").as_int();
        if (compressed_queue_size > 0) {
            max_compressed_queue_size_ = static_cast<size_t>(compressed_queue_size);
        }

        output_width_ = this->get_parameter("output_width").as_int();
        output_height_ = this->get_parameter("output_height").as_int();
        expected_stream_width_ = this->get_parameter("expected_stream_width").as_int();
        expected_stream_height_ = this->get_parameter("expected_stream_height").as_int();

        subscription_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            subscribe_topic,
            rclcpp::QoS(200).reliable(),
            std::bind(&H264DecoderNode::compressed_image_callback, this, std::placeholders::_1));

        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
            publish_topic,
            rclcpp::QoS(1).best_effort());

        bool decoder_initialized = false;

        if (use_gstreamer_decoder_) {
            decoder_initialized = InitGStreamerDecoder();

            if (!decoder_initialized) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "GStreamer decoder init failed; falling back to FFmpeg decoder.");

                use_gstreamer_decoder_ = false;
            }
        }

        if (!use_gstreamer_decoder_) {
            InitFFmpegDecoder();
            decoder_initialized = (codec_ctx_ != nullptr);
        }

        if (!decoder_initialized) {
            RCLCPP_ERROR(this->get_logger(), "No usable H.264 decoder initialized.");
        }

        decoder_thread_ = std::thread(&H264DecoderNode::DecoderThreadLoop, this);
        publisher_thread_ = std::thread(&H264DecoderNode::PublisherThreadLoop, this);

        RCLCPP_INFO(this->get_logger(), "H.264 Decoder Node initialized");
        RCLCPP_INFO(this->get_logger(), "Subscribing to: %s", subscribe_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to: %s", publish_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Skip frame: %d, I-frame only: %s",
                    skip_frame_,
                    i_frame_only_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Decoder backend: %s",
                    use_gstreamer_decoder_ ? "GStreamer nvv4l2decoder" : "FFmpeg/libavcodec");
        RCLCPP_INFO(this->get_logger(), "FFmpeg decoder name: %s, threads: %d, compressed queue: %zu, publish queue: %zu",
                    decoder_name_.c_str(),
                    decoder_threads_,
                    max_compressed_queue_size_,
                    max_queue_size_);
        RCLCPP_INFO(this->get_logger(), "Output size: %d x %d (use 0 x 0 for full decoded size)",
                    output_width_,
                    output_height_);
        RCLCPP_INFO(this->get_logger(), "Color correction: swap_red_blue=%s",
                    swap_red_blue_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Expected H.264 stream size: %d x %d (use 0 x 0 to disable guard)",
                    expected_stream_width_,
                    expected_stream_height_);
    }

    ~H264DecoderNode() {
        stop_decoder_thread_ = true;
        compressed_queue_cv_.notify_one();

        if (decoder_thread_.joinable()) {
            decoder_thread_.join();
        }

        stop_publisher_thread_ = true;
        queue_cv_.notify_one();

        if (publisher_thread_.joinable()) {
            publisher_thread_.join();
        }

        if (use_gstreamer_decoder_) {
            CleanupGStreamerDecoder();
        } else {
            CleanupFFmpegDecoder();
        }
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<H264DecoderNode>();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
