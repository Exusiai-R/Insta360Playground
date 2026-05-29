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
#include "cv_bridge/cv_bridge.h"
#include "sensor_msgs/image_encodings.hpp"

extern "C" {
    #include <libavcodec/avcodec.h>
    #include <libavformat/avformat.h>
    #include <libswscale/swscale.h>
    #include <libavutil/imgutils.h>
}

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
    size_t max_queue_size_ = 10;
    size_t max_compressed_queue_size_ = 300;
    size_t dropped_compressed_packets_ = 0;
    
    std::string decoder_name_ = "h264";
    int decoder_threads_ = 1;
    int skip_frame_ = 0;
    int frame_counter_ = 0;
    bool i_frame_only_ = false;
    int output_width_ = 1920;
    int output_height_ = 960;

    void InitFFmpegDecoder() {
        hw_type_ = AV_HWDEVICE_TYPE_NONE;

        codec_ = avcodec_find_decoder_by_name(decoder_name_.c_str());
        if (!codec_) {
            RCLCPP_WARN(this->get_logger(), "Named H.264 decoder '%s' not available, falling back to default decoder", decoder_name_.c_str());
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
            RCLCPP_ERROR(this->get_logger(), "Failed to open codec");
            CleanupFFmpegDecoder();
            return;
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
                cv_bridge::CvImage cv_image(header, sensor_msgs::image_encodings::BGR8, frame_to_publish);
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

            DecodeCompressedPacket(packet);
        }
    }

    void DecodeAndDisplayPacket(AVPacket* packet) {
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
                
                RCLCPP_INFO(this->get_logger(), 
                            "[Decoder] Decoded stream resolution: %d x %d", 
                            current_stream_width_, current_stream_height_);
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

            if (sws_needs_recreate && frame_to_display->width > 0 && frame_to_display->height > 0 && dst_width > 0 && dst_height > 0) {
                if (sws_ctx_) {
                    sws_freeContext(sws_ctx_);
                    sws_ctx_ = nullptr;
                }
                sws_ctx_ = sws_getContext(
                    frame_to_display->width, frame_to_display->height, src_format,
                    dst_width, dst_height, AV_PIX_FMT_BGR24,
                    SWS_FAST_BILINEAR, nullptr, nullptr, nullptr);
                
                if (!sws_ctx_) {
                    av_frame_unref(hw_frame_);
                    if (frame_to_display == sw_frame_) av_frame_unref(sw_frame_);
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
                    RCLCPP_INFO(this->get_logger(), "[Decoder] Publishing image resolution: %d x %d", dst_width, dst_height);
                }
            }

            if (sws_ctx_ && !bgr_frame_.empty()) {
                uint8_t* dst_data[4] = { bgr_frame_.data, nullptr, nullptr, nullptr };
                int dst_linesize[4] = { static_cast<int>(bgr_frame_.step[0]), 0, 0, 0 };

                sws_scale(sws_ctx_,
                            (const uint8_t* const*)frame_to_display->data, frame_to_display->linesize,
                            0, frame_to_display->height,
                            dst_data, dst_linesize);

                // Apply frame skipping after decoding
                bool should_publish = true;
                
                if (skip_frame_ > 0 && !i_frame_only_) {
                    // Skip frame logic (only when not in i_frame_only mode)
                    should_publish = (frame_counter_++ % (skip_frame_ + 1) == 0);
                }
                
                if (should_publish) {
                    cv::Mat frame_copy = bgr_frame_.clone();
                    {
                        std::lock_guard<std::mutex> lock(queue_mutex_);
                        if (frame_publish_queue_.size() < max_queue_size_) {
                            frame_publish_queue_.push(frame_copy);
                        }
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

    void DecodeCompressedPacket(const CompressedPacket& packet) {
        if (!codec_ctx_ || !parser_ctx_ || !pkt_ || !hw_frame_) {
            return;
        }

        const uint8_t* cur_data = packet.data.data();
        size_t remaining_size = packet.data.size();

        while (remaining_size > 0) {
            int bytes_parsed = av_parser_parse2(parser_ctx_, codec_ctx_,
                                                &pkt_->data, &pkt_->size,
                                                cur_data, static_cast<int>(remaining_size),
                                                AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
            if (bytes_parsed < 0) {
                break; 
            }
            cur_data += bytes_parsed;
            remaining_size -= bytes_parsed;

            if (pkt_->size > 0) {
                // Check if this is an I-frame when i_frame_only mode is enabled
                if (i_frame_only_) {
                    // Parse NAL unit type from H.264 stream
                    // The parser sets keyframe flag for I-frames
                    if (parser_ctx_->key_frame == 1) {
                        DecodeAndDisplayPacket(pkt_);
                    }
                } else {
                    DecodeAndDisplayPacket(pkt_);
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
                ++dropped_compressed_packets_;
                if (dropped_compressed_packets_ == 1 || dropped_compressed_packets_ % 100 == 0) {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "Compressed packet queue full; dropped %zu H.264 packets. Reduce output resolution or use a faster decoder.",
                        dropped_compressed_packets_);
                }
                return;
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
        this->declare_parameter("decoder_name", "h264");
        this->declare_parameter("decoder_threads", 1);
        this->declare_parameter("max_queue_size", 10);
        this->declare_parameter("compressed_queue_size", 300);
        this->declare_parameter("output_width", 1920);
        this->declare_parameter("output_height", 960);

        std::string subscribe_topic = this->get_parameter("compressed_topic").as_string();
        std::string publish_topic = this->get_parameter("uncompressed_topic").as_string();
        skip_frame_ = this->get_parameter("skip_frame").as_int();
        i_frame_only_ = this->get_parameter("i_frame_only").as_bool();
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

        subscription_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            subscribe_topic, rclcpp::QoS(200),
            std::bind(&H264DecoderNode::compressed_image_callback, this, std::placeholders::_1));

        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(publish_topic, 10);

        InitFFmpegDecoder();
        decoder_thread_ = std::thread(&H264DecoderNode::DecoderThreadLoop, this);
        publisher_thread_ = std::thread(&H264DecoderNode::PublisherThreadLoop, this);

        RCLCPP_INFO(this->get_logger(), "H.264 Decoder Node initialized");
        RCLCPP_INFO(this->get_logger(), "Subscribing to: %s", subscribe_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to: %s", publish_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Skip frame: %d, I-frame only: %s", skip_frame_, i_frame_only_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Decoder: %s, threads: %d, compressed queue: %zu, publish queue: %zu",
                    decoder_name_.c_str(), decoder_threads_, max_compressed_queue_size_, max_queue_size_);
        RCLCPP_INFO(this->get_logger(), "Output size: %d x %d (use 0 x 0 for full decoded size)", output_width_, output_height_);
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
        CleanupFFmpegDecoder();
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<H264DecoderNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
