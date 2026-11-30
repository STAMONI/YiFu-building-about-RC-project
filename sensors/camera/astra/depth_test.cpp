#include <OpenNI.h>
#include <PS1080.h>
#include <filesystem>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace openni;
using Clock = std::chrono::steady_clock;

void check(Status status, const char* operation) {
    if (status != STATUS_OK) {
        throw std::runtime_error(std::string(operation) + ": " + OpenNI::getExtendedError());
    }
}

void saveDepth(const cv::Mat& depth, VideoStream& stream, double mmPerUnit) {
    for (const char* path : {"depth_raw.png", "depth.png", "pointcloud.ply"}) {
        if (std::filesystem::exists(path)) throw std::runtime_error(std::string("exists: ") + path);
    }
    if (!cv::imwrite("depth_raw.png", depth)) throw std::runtime_error("depth_raw.png");
    cv::Mat valid = depth > 0;
    double low, high;
    cv::minMaxLoc(depth, &low, &high, nullptr, nullptr, valid);
    std::cout << "sample valid=" << cv::countNonZero(valid)
              << "/" << depth.total() << " range_mm=" << low * mmPerUnit
              << ".." << high * mmPerUnit << std::endl;
    if (high == 0) return;
    cv::Mat scaled, color;
    const double scale = 255.0 / std::max(1.0, high - low);
    depth.convertTo(scaled, CV_8U, scale, -low * scale);
    cv::applyColorMap(scaled, color, cv::COLORMAP_TURBO);
    color.setTo(cv::Scalar(0, 0, 0), ~valid);
    if (!cv::imwrite("depth.png", color)) throw std::runtime_error("depth.png");

    std::vector<cv::Vec3f> points;
    for (int y = 0; y < depth.rows; ++y) {
        for (int x = 0; x < depth.cols; ++x) {
            const auto value = depth.at<uint16_t>(y, x);
            if (value == 0) continue;
            cv::Vec3f p;
            const auto status = CoordinateConverter::convertDepthToWorld(
                stream, x, y, value, &p[0], &p[1], &p[2]);
            if (status == STATUS_OK && std::isfinite(p[0]) && std::isfinite(p[1]) &&
                std::isfinite(p[2]) && p[2] > 0) {
                points.push_back(p * 0.001f);
            }
        }
    }
    if (points.empty()) throw std::runtime_error("no valid XYZ vertices");
    std::ofstream ply("pointcloud.ply");
    ply << "ply\nformat ascii 1.0\ncomment XYZ in meters\nelement vertex "
        << points.size() << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
    for (const auto& p : points) ply << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
    if (!ply) throw std::runtime_error("pointcloud.ply");
    std::cout << "pointcloud_vertices=" << points.size() << std::endl;
}

double fps(const std::vector<Clock::time_point>& times) {
    if (times.size() < 2) return 0;
    return (times.size() - 1) /
           std::chrono::duration<double>(times.back() - times.front()).count();
}

void capture(Device& device, SensorType sensor, const std::string& mode, int width) {
    VideoStream stream;
    check(stream.create(device, sensor), "create");
    const auto& modes = stream.getSensorInfo().getSupportedVideoModes();
    for (int i = 0; i < modes.getSize(); ++i) {
        const auto& video = modes[i];
        std::cout << "supported " << video.getResolutionX() << 'x' << video.getResolutionY()
                  << '@' << video.getFps() << " format=" << video.getPixelFormat() << '\n';
        if (video.getResolutionX() == width && video.getResolutionY() == (width == 320 ? 240 : 480) &&
            video.getFps() == 30 && video.getPixelFormat() ==
                (sensor == SENSOR_DEPTH ? PIXEL_FORMAT_DEPTH_1_MM : PIXEL_FORMAT_GRAY16)) {
            check(stream.setVideoMode(video), "setVideoMode");
        }
    }
    check(stream.setMirroringEnabled(false), "disable mirror");
    check(stream.start(), "start");
    if (sensor == SENSOR_DEPTH) {
        uint64_t emitterState = 0;
        const auto status = device.getProperty(XN_MODULE_PROPERTY_EMITTER_STATE, &emitterState);
        std::cout << "emitter_read_status=" << status;
        if (status == STATUS_OK) std::cout << " emitter_state=" << emitterState;
        std::cout << '\n';
    }
    const auto video = stream.getVideoMode();
    std::cout << "stream " << video.getResolutionX() << 'x' << video.getResolutionY()
              << '@' << video.getFps() << " format=" << video.getPixelFormat() << std::endl;

    std::atomic<bool> stop{false};
    std::atomic<bool> ready{false};
    std::atomic<int> rgbErrors{0};
    std::atomic<bool> rgbModeOk{false};
    std::vector<Clock::time_point> rgbTimes, depthTimes;
    std::thread rgb;
    if (mode == "sync") {
        rgb = std::thread([&] {
            try {
                cv::VideoCapture camera("/dev/video0", cv::CAP_V4L2);
                rgbModeOk = camera.isOpened() &&
                            camera.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M','J','P','G')) &&
                            camera.set(cv::CAP_PROP_FRAME_WIDTH, 640) &&
                            camera.set(cv::CAP_PROP_FRAME_HEIGHT, 480) &&
                            camera.set(cv::CAP_PROP_FPS, 30);
                cv::Mat image;
                while (rgbModeOk && !stop) {
                    if (!camera.read(image)) { ++rgbErrors; break; }
                    rgbTimes.push_back(Clock::now());
                    ready = true;
                }
            } catch (const cv::Exception&) { ++rgbErrors; }
            ready = true;
        });
    }

    cv::Mat sample;
    int gaps = 0, failures = 0, lastIndex = -1;
    uint64_t firstTimestamp = 0, lastTimestamp = 0;
    int nonzeroFrames = 0;
    const int expected = mode == "ir" ? 90 : 180;
    if (mode == "sync") {
        const auto deadline = Clock::now() + std::chrono::seconds(3);
        while (!ready && Clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    for (int i = 0; i < expected; ++i) {
        VideoFrameRef frame;
        VideoStream* streams[] = {&stream};
        int active;
        if (OpenNI::waitForAnyStream(streams, 1, &active, 1500) != STATUS_OK ||
            stream.readFrame(&frame) != STATUS_OK || !frame.isValid()) {
            if (++failures == 3) break;
            continue;
        }
        depthTimes.push_back(Clock::now());
        if (depthTimes.size() == 1) firstTimestamp = frame.getTimestamp();
        lastTimestamp = frame.getTimestamp();
        if (lastIndex >= 0 && frame.getFrameIndex() > lastIndex + 1)
            gaps += frame.getFrameIndex() - lastIndex - 1;
        lastIndex = frame.getFrameIndex();
        const auto format = frame.getVideoMode().getPixelFormat();
        if (format != PIXEL_FORMAT_GRAY8 && format != PIXEL_FORMAT_GRAY16 &&
            format != PIXEL_FORMAT_DEPTH_1_MM && format != PIXEL_FORMAT_DEPTH_100_UM) {
            ++failures;
            break;
        }
        const int type = format == PIXEL_FORMAT_GRAY8 ? CV_8UC1 : CV_16UC1;
        cv::Mat pixels(frame.getHeight(), frame.getWidth(), type,
                       const_cast<void*>(frame.getData()), frame.getStrideInBytes());
        const bool hasData = cv::countNonZero(pixels) > 0;
        nonzeroFrames += hasData;
        if (mode != "sync" && (hasData || nonzeroFrames == 0)) sample = pixels.clone();
    }
    stop = true;
    if (rgb.joinable()) rgb.join();
    std::cout << "frames=" << depthTimes.size() << " host_fps=" << fps(depthTimes)
              << " index_gaps=" << gaps << " read_failures=" << failures
              << " nonzero_frames=" << nonzeroFrames << '\n';
    if (lastTimestamp > firstTimestamp)
        std::cout << "device_fps=" << (depthTimes.size() - 1) * 1e6 /
                     (lastTimestamp - firstTimestamp) << '\n';
    if (mode == "sync") {
        std::vector<double> deltas;
        for (auto t : depthTimes) {
            auto next = std::lower_bound(rgbTimes.begin(), rgbTimes.end(), t);
            if (next == rgbTimes.begin() || next == rgbTimes.end()) continue;
            const auto delta = std::min(*next - t, t - *std::prev(next));
            deltas.push_back(std::chrono::duration<double, std::milli>(delta).count());
        }
        std::sort(deltas.begin(), deltas.end());
        std::cout << "rgb_mode_ok=" << rgbModeOk << " rgb_frames=" << rgbTimes.size()
                  << " rgb_host_fps=" << fps(rgbTimes) << " rgb_read_errors=" << rgbErrors
                  << " host_timestamp_pairs=" << deltas.size() << '\n';
        if (!deltas.empty())
            std::cout << "host_nearest_ms_p50=" << deltas[deltas.size() / 2]
                      << " p95=" << deltas[(deltas.size() - 1) * 95 / 100]
                      << " max=" << deltas.back() << '\n';
    } else if (!sample.empty() && mode == "depth") {
        const auto format = video.getPixelFormat();
        if (format != PIXEL_FORMAT_DEPTH_1_MM && format != PIXEL_FORMAT_DEPTH_100_UM)
            throw std::runtime_error("unsupported depth pixel format");
        saveDepth(sample, stream, format == PIXEL_FORMAT_DEPTH_1_MM ? 1.0 : 0.1);
    } else if (!sample.empty() && mode == "ir") {
        double low, high;
        cv::minMaxLoc(sample, &low, &high);
        std::cout << "ir_sample_min=" << low << " ir_sample_max=" << high << '\n';
        if (std::filesystem::exists("ir.png") || !cv::imwrite("ir.png", sample)) throw std::runtime_error("ir.png");
    }
    stream.stop();
}

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    const std::string mode = argc >= 2 ? argv[1] : "list";
    if (mode != "list" && mode != "ir" && mode != "depth" && mode != "sync") return 2;
    const std::string resolution = argc == 3 ? argv[2] : "640";
    if (argc > 3 || (resolution != "320" && resolution != "640")) return 2;
    int exitCode = 0;
    try {
        check(OpenNI::initialize(), "initialize");
        const auto v = OpenNI::getVersion();
        std::cout << "OpenNI " << v.major << '.' << v.minor << '.' << v.maintenance
                  << '.' << v.build << '\n';
        Array<DeviceInfo> devices;
        OpenNI::enumerateDevices(&devices);
        std::cout << "devices=" << devices.getSize() << '\n';
        const char* uri = nullptr;
        for (int i = 0; i < devices.getSize(); ++i) {
            const auto& d = devices[i];
            std::cout << d.getName() << ' ' << d.getUri() << " vid=" << std::hex
                      << d.getUsbVendorId() << " pid=" << d.getUsbProductId() << std::dec << '\n';
            if (d.getUsbVendorId() == 0x2bc5 && d.getUsbProductId() == 0x0403) uri = d.getUri();
        }
        if (!uri) throw std::runtime_error("Astra Pro 2bc5:0403 absent");
        Device device;
        check(device.open(uri), "open Astra Pro");
        std::cout << "depth=" << device.hasSensor(SENSOR_DEPTH)
                  << " ir=" << device.hasSensor(SENSOR_IR)
                  << " sdk_color=" << device.hasSensor(SENSOR_COLOR)
                  << " sdk_sync=" << device.getDepthColorSyncEnabled() << '\n';
        if (mode != "list") capture(device, mode == "ir" ? SENSOR_IR : SENSOR_DEPTH, mode, std::stoi(resolution));
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        exitCode = 1;
    }
    OpenNI::shutdown();
    return exitCode;
}
