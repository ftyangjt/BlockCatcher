#include <OpenNI.h>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
constexpr char kRgbDevice[] =
    "/dev/v4l/by-id/usb-Astra_Pro_HD_Camera_Astra_Pro_HD_Camera-video-index0";
constexpr char kWindow[] = "Astra Pro | RGB and Depth";
constexpr double kMaxDepthMm = 5000.0;

void check(openni::Status status, const char* action) {
    if (status != openni::STATUS_OK) {
        throw std::runtime_error(std::string(action) + ": " + openni::OpenNI::getExtendedError());
    }
}

struct OpenNIRuntime {
    OpenNIRuntime() { check(openni::OpenNI::initialize(), "Initialize OpenNI"); }
    ~OpenNIRuntime() { openni::OpenNI::shutdown(); }
};

cv::Mat colorize(const cv::Mat& millimeters) {
    cv::Mat gray, color, valid;
    millimeters.convertTo(gray, CV_8U, -255.0 / kMaxDepthMm, 255.0);
    cv::applyColorMap(gray, color, cv::COLORMAP_TURBO);
    cv::inRange(millimeters, 1, kMaxDepthMm, valid);
    color.setTo(cv::Scalar::all(0), ~valid);
    return color;
}

void label(cv::Mat& image, const std::string& text) {
    cv::rectangle(image, {0, 0, image.cols, 38}, {22, 22, 22}, cv::FILLED);
    cv::putText(image, text, {12, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.62,
                {255, 255, 255}, 1, cv::LINE_AA);
}

void startDepth(openni::Device& device, openni::VideoStream& depth) {
    check(depth.create(device, openni::SENSOR_DEPTH), "Create depth stream");
    openni::VideoMode mode;
    mode.setResolution(640, 480);
    mode.setFps(30);
    mode.setPixelFormat(openni::PIXEL_FORMAT_DEPTH_1_MM);
    check(depth.setVideoMode(mode), "Configure 640x480 depth at 30 fps");
    depth.setMirroringEnabled(false);
    check(depth.start(), "Start depth stream");

}

cv::Mat readDepth(openni::VideoStream& depth) {
    openni::VideoStream* streams[] = {&depth};
    int ready = 0;
    check(openni::OpenNI::waitForAnyStream(streams, 1, &ready, 2000),
          "Wait for depth frame");
    openni::VideoFrameRef frame;
    check(depth.readFrame(&frame), "Read depth frame");
    if (!frame.isValid() || !frame.getData()) {
        throw std::runtime_error("Received an invalid depth frame");
    }
    cv::Mat millimeters(frame.getHeight(), frame.getWidth(), CV_16UC1,
                        const_cast<void*>(frame.getData()), frame.getStrideInBytes());
    return millimeters.clone();
}

void openDepthDevice(openni::Device& device) {
    check(device.open(openni::ANY_DEVICE),
          "Open depth camera (check USB connection, udev access and Orbbec OpenNI driver)");
}

void captureDepth(const std::string& path) {
    OpenNIRuntime runtime;
    openni::Device device;
    openDepthDevice(device);
    openni::VideoStream depth;
    startDepth(device, depth);
    cv::Mat frame;
    for (int i = 0; i < 30; ++i) {
        frame = readDepth(depth);
    }
    if (!cv::imwrite(path, frame)) {
        throw std::runtime_error("Save depth sample: " + path);
    }
}

cv::Mat annotateComparison(const cv::Mat& depth, const std::string& title) {
    cv::Mat display = colorize(depth);
    cv::Mat valid, far;
    cv::inRange(depth, 1, kMaxDepthMm, valid);
    cv::inRange(depth, 2501, kMaxDepthMm, far);
    const auto center = depth.at<std::uint16_t>(depth.rows / 2, depth.cols / 2);
    const std::string stats = "Center " + (center ? std::to_string(center) + " mm" : "unavailable")
        + " | valid " + std::to_string(cv::countNonZero(valid))
        + " | beyond 2.5 m " + std::to_string(cv::countNonZero(far));
    label(display, title);
    cv::drawMarker(display, {display.cols / 2, display.rows / 2},
                   {255, 255, 255}, cv::MARKER_CROSS, 12);
    cv::Mat footer = cv::Mat::zeros(38, display.cols, display.type());
    label(footer, stats);
    cv::vconcat(display, footer, display);
    std::cout << title << " | " << stats << std::endl;
    return display;
}

void compareDepth(const std::string& first, const std::string& second) {
    const cv::Mat unfiltered = cv::imread(first, cv::IMREAD_UNCHANGED);
    const cv::Mat filtered = cv::imread(second, cv::IMREAD_UNCHANGED);
    if (unfiltered.empty() || filtered.empty() || unfiltered.type() != CV_16UC1 ||
        filtered.type() != CV_16UC1 || unfiltered.size() != filtered.size()) {
        throw std::runtime_error("Expected two 16-bit depth samples of the same size");
    }
    const cv::Mat left = annotateComparison(unfiltered, "SoftFilter=0 | off");
    const cv::Mat right = annotateComparison(filtered, "SoftFilter=2 | optimized");
    cv::Mat panel;
    cv::hconcat(left, right, panel);
    constexpr char window[] = "Astra Pro | SoftFilter 0 vs 2";
    cv::namedWindow(window, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
    cv::resizeWindow(window, 1100, 445);
    cv::imshow(window, panel);
    while (true) {
        const int key = cv::waitKey(50);
        if (key == 27 || key == 'q' || cv::getWindowProperty(window, cv::WND_PROP_AUTOSIZE) < 0) {
            return;
        }
    }
}

void run(const std::string& rgbDevice, bool probe) {
    OpenNIRuntime runtime;
    openni::Device device;
    openDepthDevice(device);
    openni::VideoStream depth;
    startDepth(device, depth);

    cv::VideoCapture rgb(rgbDevice, cv::CAP_V4L2);
    if (!rgb.isOpened()) {
        throw std::runtime_error("Open RGB camera: " + rgbDevice);
    }
    rgb.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    rgb.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    rgb.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    rgb.set(cv::CAP_PROP_FPS, 30);

    if (!probe) {
        cv::namedWindow(kWindow, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
        cv::resizeWindow(kWindow, 1100, 414);
    }

    int peakValidPixels = 0;
    for (int frames = 0; ; ++frames) {
        cv::Mat image;
        if (!rgb.read(image) || image.empty()) {
            throw std::runtime_error("Read RGB frame from " + rgbDevice);
        }
        const cv::Mat millimeters = readDepth(depth);
        if (probe) {
            cv::Mat valid;
            cv::inRange(millimeters, 1, kMaxDepthMm, valid);
            peakValidPixels = std::max(peakValidPixels, cv::countNonZero(valid));
            if (frames == 29) {
                if (peakValidPixels == 0) {
                    throw std::runtime_error("Both streams delivered frames, but no depth pixels were within 5 m");
                }
                std::cout << "Received 30 frames per stream. RGB " << image.cols << 'x'
                          << image.rows << ", depth " << millimeters.cols << 'x'
                          << millimeters.rows << ", peak valid depth pixels: "
                          << peakValidPixels << '\n';
                return;
            }
            continue;
        }

        cv::Mat depthImage = colorize(millimeters);
        cv::resize(image, image, depthImage.size());
        const auto center = millimeters.at<std::uint16_t>(millimeters.rows / 2, millimeters.cols / 2);
        label(image, "RGB");
        label(depthImage, center == 0 ? "Depth | center unavailable"
                                      : "Depth | center " + std::to_string(center) + " mm");
        cv::drawMarker(depthImage, {depthImage.cols / 2, depthImage.rows / 2},
                       {255, 255, 255}, cv::MARKER_CROSS, 12);
        cv::Mat panel;
        cv::hconcat(image, depthImage, panel);
        cv::imshow(kWindow, panel);
        const int key = cv::waitKey(1);
        if (key == 27 || key == 'q' || cv::getWindowProperty(kWindow, cv::WND_PROP_AUTOSIZE) < 0) {
            return;
        }
    }
}
}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 3 && std::string(argv[1]) == "--capture-depth") {
            captureDepth(argv[2]);
            return 0;
        }
        if (argc == 4 && std::string(argv[1]) == "--show-comparison") {
            compareDepth(argv[2], argv[3]);
            return 0;
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    bool probe = false;
    std::string rgbDevice = kRgbDevice;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--probe") {
            probe = true;
        } else if (argument == "--rgb-device" && i + 1 < argc) {
            rgbDevice = argv[++i];
        } else {
            std::cerr << "Usage: " << argv[0] << " [--probe] [--rgb-device /dev/videoN]\n";
            return argument == "--help" ? 0 : 2;
        }
    }
    try {
        run(rgbDevice, probe);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
