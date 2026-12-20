#include "FrameInput.h"
#include "IO/SimpleIO.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace SLAM_LYJ_Tex
{
    bool readFrame(const std::filesystem::path& directory, int id, bool fullSize,
                   COMMON_LYJ::CameraType model, COMMON_LYJ::CompressedImage& image,
                   std::shared_ptr<COMMON_LYJ::CameraModule>& camera,
                   cv::Mat* preview, std::string* error)
    {
        const std::string index = std::to_string(id);
        auto calibration = directory / ("cam_" + index + ".txt");
        if (!std::filesystem::exists(calibration))
            calibration = directory / "cam_0.txt";
        COMMON_LYJ::CameraType resolved;
        std::vector<double> params;
        if (!COMMON_LYJ::readCameraFile(calibration.string(), model, resolved, params))
        {
            if (error)
                *error = "failed to read camera " + calibration.string() + " for frame " + index;
            return false;
        }

        const auto jpeg = directory / (index + ".jpg");
        bool loaded = false;
        if (fullSize && !preview && std::filesystem::exists(jpeg))
        {
            loaded = image.readJPG(jpeg.string());
        }
        else
        {
            cv::Mat pixels = cv::imread(jpeg.string(), cv::IMREAD_COLOR);
            if (pixels.empty())
                pixels = cv::imread((directory / (index + ".png")).string(), cv::IMREAD_COLOR);
            if (!pixels.empty())
            {
                if (!fullSize)
                    cv::pyrDown(pixels, pixels);
                loaded = image.compressCVMat(pixels);
                if (preview)
                    *preview = pixels;
            }
        }
        if (!loaded)
        {
            if (error)
                *error = "failed to read image for frame " + index;
            return false;
        }

        // Only fx, fy, cx and cy scale with the image. Distortion stays dimensionless.
        if (!fullSize)
            for (size_t i = 0; i < 4; ++i)
                params[i] *= 0.5;
        if (resolved == COMMON_LYJ::FISHEYE)
            camera = std::make_shared<COMMON_LYJ::FisheyeCamera>(image.getWidth(), image.getheight(), params);
        else
            camera = std::make_shared<COMMON_LYJ::PinholeCamera>(image.getWidth(), image.getheight(), params);
        return true;
    }
}
