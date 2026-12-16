#pragma once

#include <array>
#include <vector>

#include <opencv2/core.hpp>

namespace rgbd_free {

using Point = cv::Vec3f;
using Points = std::vector<Point>;
using Camera = std::array<float, 4>;  // fx, fy, cx, cy in pixels

struct Options {
  float z_min, z_max, jump;
  int min_area, iterations, seed, saturation, value, chroma;
  std::array<unsigned char, 256> colors{};
  float facet_ratio, plane_threshold, sphere_threshold;
  bool adaptive;
};

struct Segmentation {
  const char *status = "ok";
  int too_small = 0;
  // label, x, y, w, h, area, cx, cy
  std::vector<std::array<double, 8>> regions;
};

struct Plane {
  Point normal{};
  float d = 0, ratio = 0, rms = 0;
};

struct Fit {
  Point up{}, median{}, extent{}, low{}, high{};
  float horizontal_extent = 0;
  std::vector<Plane> facets;
  int count = 0;
  float size = 0, aspect = 0, global_rms = 0, noise = 0;
  float sphere_radius = 0, sphere_ratio = 0, sphere_rms = 0, facet_p90 = 0;
};

void classify(const cv::Mat3b &hsv, const Options &cfg, cv::Mat1b &colors);
Segmentation segment(const cv::Mat1f &depth, const cv::Mat1b &colors,
                     const Options &cfg, cv::Mat1i &labels);
Fit measure(const cv::Mat1f &depth, const cv::Mat1b &mask, const Camera &camera,
            const Options &cfg, const Point &up);

}  // namespace rgbd_free
