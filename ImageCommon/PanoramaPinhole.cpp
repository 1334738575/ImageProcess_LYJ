#include "PanoramaPinhole.h"

#include <algorithm>
#include <cmath>

namespace
{
    const double kPi = 3.14159265358979323846;

    double degreesToRadians(double degrees)
    {
        return degrees * kPi / 180.0;
    }

    double clampValue(double value, double minimum, double maximum)
    {
        return std::max(minimum, std::min(value, maximum));
    }

    bool fail(const std::string& message, std::string* error_message)
    {
        if (error_message != nullptr)
            *error_message = message;
        return false;
    }

    bool isFinite(const COMMON_LYJ::PanoramaPinholeViewSpec& view)
    {
        return std::isfinite(view.yaw_degrees) &&
            std::isfinite(view.pitch_degrees) &&
            std::isfinite(view.roll_degrees);
    }

    double wrapPanoramaX(double x, int width)
    {
        const double image_width = static_cast<double>(width);
        x = std::fmod(x, image_width);
        return x < 0.0 ? x + image_width : x;
    }
}

namespace COMMON_LYJ
{
    std::vector<PanoramaPinholeViewSpec> makeHorizontalPanoramaViews(
        int view_count,
        double pitch_degrees,
        double yaw_offset_degrees,
        double roll_degrees)
    {
        std::vector<PanoramaPinholeViewSpec> views;
        if (view_count <= 0)
            return views;

        views.reserve(static_cast<std::size_t>(view_count));
        const double yaw_step = 360.0 / static_cast<double>(view_count);
        for (int index = 0; index < view_count; ++index)
        {
            PanoramaPinholeViewSpec view;
            view.yaw_degrees = yaw_offset_degrees + yaw_step * index;
            view.pitch_degrees = pitch_degrees;
            view.roll_degrees = roll_degrees;
            views.push_back(view);
        }
        return views;
    }

    std::vector<PanoramaPinholeViewSpec> makeCubemapPanoramaViews()
    {
        std::vector<PanoramaPinholeViewSpec> views(6);
        views[0].yaw_degrees = 0.0;
        views[1].yaw_degrees = 90.0;
        views[2].yaw_degrees = 180.0;
        views[3].yaw_degrees = -90.0;
        views[4].pitch_degrees = 90.0;
        views[5].pitch_degrees = -90.0;
        return views;
    }

    cv::Matx33d panoramaFromPinholeRotation(const PanoramaPinholeViewSpec& view)
    {
        const double yaw = degreesToRadians(view.yaw_degrees);
        const double pitch = degreesToRadians(view.pitch_degrees);
        const double roll = degreesToRadians(view.roll_degrees);
        const double cy = std::cos(yaw);
        const double sy = std::sin(yaw);
        const double cp = std::cos(pitch);
        const double sp = std::sin(pitch);
        const double cr = std::cos(roll);
        const double sr = std::sin(roll);

        const cv::Matx33d yaw_rotation(
            cy, 0.0, sy,
            0.0, 1.0, 0.0,
            -sy, 0.0, cy);
        const cv::Matx33d pitch_rotation(
            1.0, 0.0, 0.0,
            0.0, cp, -sp,
            0.0, sp, cp);
        const cv::Matx33d roll_rotation(
            cr, -sr, 0.0,
            sr, cr, 0.0,
            0.0, 0.0, 1.0);
        return yaw_rotation * pitch_rotation * roll_rotation;
    }

    cv::Point2d panoramaRayToEquirectangularPixel(
        const cv::Vec3d& ray,
        cv::Size panorama_size)
    {
        if (panorama_size.width <= 0 || panorama_size.height <= 0)
            return cv::Point2d(-1.0, -1.0);
        const double norm = cv::norm(ray);
        if (!std::isfinite(norm) || norm <= 1e-12)
            return cv::Point2d(-1.0, -1.0);

        const cv::Vec3d unit_ray = ray * (1.0 / norm);
        const double longitude = std::atan2(unit_ray[0], unit_ray[2]);
        const double latitude_down = std::asin(clampValue(unit_ray[1], -1.0, 1.0));
        const double x = wrapPanoramaX(
            (longitude / (2.0 * kPi) + 0.5) * panorama_size.width,
            panorama_size.width);
        const double y = clampValue(
            (latitude_down / kPi + 0.5) * panorama_size.height,
            0.0,
            static_cast<double>(panorama_size.height - 1));
        return cv::Point2d(x, y);
    }

    cv::Vec3d equirectangularPixelToPanoramaRay(
        const cv::Point2d& pixel,
        cv::Size panorama_size)
    {
        if (panorama_size.width <= 0 || panorama_size.height <= 0)
            return cv::Vec3d(0.0, 0.0, 0.0);
        const double longitude =
            (pixel.x / panorama_size.width - 0.5) * 2.0 * kPi;
        const double latitude_down =
            (pixel.y / panorama_size.height - 0.5) * kPi;
        const double cos_latitude = std::cos(latitude_down);
        return cv::Vec3d(
            std::sin(longitude) * cos_latitude,
            std::sin(latitude_down),
            std::cos(longitude) * cos_latitude);
    }

    cv::Vec3d pinholePixelToPanoramaRay(
        const cv::Point2d& pixel,
        const PanoramaPinholeMap& mapping)
    {
        const double fx = mapping.K(0, 0);
        const double fy = mapping.K(1, 1);
        if (!std::isfinite(fx) || !std::isfinite(fy) ||
            std::abs(fx) <= 1e-12 || std::abs(fy) <= 1e-12)
        {
            return cv::Vec3d(0.0, 0.0, 0.0);
        }
        cv::Vec3d ray(
            (pixel.x - mapping.K(0, 2)) / fx,
            (pixel.y - mapping.K(1, 2)) / fy,
            1.0);
        ray = mapping.R_panorama_from_pinhole * ray;
        const double norm = cv::norm(ray);
        return norm > 1e-12 ? ray * (1.0 / norm) : cv::Vec3d(0.0, 0.0, 0.0);
    }

    bool buildEquirectangularPinholeMap(
        cv::Size panorama_size,
        const PanoramaPinholeOptions& options,
        const PanoramaPinholeViewSpec& view,
        PanoramaPinholeMap& output,
        std::string* error_message)
    {
        if (error_message != nullptr)
            error_message->clear();
        if (panorama_size.width <= 1 || panorama_size.height <= 1)
            return fail("panorama size must be at least 2x2", error_message);
        if (options.output_width <= 0 || options.output_height <= 0)
            return fail("pinhole output size must be positive", error_message);
        if (!std::isfinite(options.horizontal_fov_degrees) ||
            options.horizontal_fov_degrees <= 0.0 ||
            options.horizontal_fov_degrees >= 180.0)
        {
            return fail("horizontal field of view must be between 0 and 180 degrees", error_message);
        }
        if (!isFinite(view))
            return fail("view angles must be finite", error_message);

        const double half_fov = 0.5 * degreesToRadians(options.horizontal_fov_degrees);
        const double focal = 0.5 * options.output_width / std::tan(half_fov);
        if (!std::isfinite(focal) || focal <= 0.0)
            return fail("failed to compute pinhole focal length", error_message);

        output = PanoramaPinholeMap();
        output.panorama_size = panorama_size;
        output.view = view;
        output.K = cv::Matx33d(
            focal, 0.0, 0.5 * (options.output_width - 1),
            0.0, focal, 0.5 * (options.output_height - 1),
            0.0, 0.0, 1.0);
        output.R_panorama_from_pinhole = panoramaFromPinholeRotation(view);
        output.map_x.create(options.output_height, options.output_width, CV_32FC1);
        output.map_y.create(options.output_height, options.output_width, CV_32FC1);

        for (int y = 0; y < options.output_height; ++y)
        {
            float* map_x_row = output.map_x.ptr<float>(y);
            float* map_y_row = output.map_y.ptr<float>(y);
            for (int x = 0; x < options.output_width; ++x)
            {
                const cv::Vec3d ray = pinholePixelToPanoramaRay(
                    cv::Point2d(static_cast<double>(x), static_cast<double>(y)), output);
                const cv::Point2d source = panoramaRayToEquirectangularPixel(
                    ray, panorama_size);
                map_x_row[x] = static_cast<float>(source.x);
                map_y_row[x] = static_cast<float>(source.y);
            }
        }
        return true;
    }

    bool buildEquirectangularPinholeMaps(
        cv::Size panorama_size,
        const PanoramaPinholeOptions& options,
        const std::vector<PanoramaPinholeViewSpec>& views,
        std::vector<PanoramaPinholeMap>& outputs,
        std::string* error_message)
    {
        outputs.clear();
        outputs.reserve(views.size());
        for (std::size_t index = 0; index < views.size(); ++index)
        {
            PanoramaPinholeMap mapping;
            if (!buildEquirectangularPinholeMap(
                    panorama_size, options, views[index], mapping, error_message))
            {
                outputs.clear();
                return false;
            }
            outputs.push_back(mapping);
        }
        return true;
    }

    bool remapEquirectangularToPinhole(
        const cv::Mat& panorama,
        const PanoramaPinholeMap& mapping,
        cv::Mat& output,
        int interpolation,
        std::string* error_message)
    {
        if (error_message != nullptr)
            error_message->clear();
        if (panorama.empty())
            return fail("panorama image is empty", error_message);
        if (panorama.size() != mapping.panorama_size)
            return fail("panorama image size does not match the remap", error_message);
        if (mapping.map_x.empty() || mapping.map_y.empty() ||
            mapping.map_x.size() != mapping.map_y.size() ||
            mapping.map_x.type() != CV_32FC1 || mapping.map_y.type() != CV_32FC1)
        {
            return fail("pinhole remap is invalid", error_message);
        }

        try
        {
            cv::Mat remapped;
            cv::remap(
                panorama,
                remapped,
                mapping.map_x,
                mapping.map_y,
                interpolation,
                cv::BORDER_WRAP);
            output = remapped;
        }
        catch (const cv::Exception& exception)
        {
            return fail(exception.what(), error_message);
        }
        return true;
    }

    bool convertEquirectangularToPinholeViews(
        const cv::Mat& panorama,
        const PanoramaPinholeOptions& options,
        const std::vector<PanoramaPinholeViewSpec>& views,
        std::vector<PanoramaPinholeView>& outputs,
        std::string* error_message)
    {
        outputs.clear();
        if (panorama.empty())
            return fail("panorama image is empty", error_message);

        std::vector<PanoramaPinholeMap> mappings;
        if (!buildEquirectangularPinholeMaps(
                panorama.size(), options, views, mappings, error_message))
        {
            return false;
        }

        outputs.reserve(mappings.size());
        for (std::size_t index = 0; index < mappings.size(); ++index)
        {
            PanoramaPinholeView output;
            output.K = mappings[index].K;
            output.R_panorama_from_pinhole = mappings[index].R_panorama_from_pinhole;
            output.view = mappings[index].view;
            if (!remapEquirectangularToPinhole(
                    panorama, mappings[index], output.image,
                    options.interpolation, error_message))
            {
                outputs.clear();
                return false;
            }
            outputs.push_back(output);
        }
        return true;
    }
}
