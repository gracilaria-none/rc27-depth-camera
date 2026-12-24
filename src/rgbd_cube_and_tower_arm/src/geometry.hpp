#pragma once

#include <array>
#include <vector>

#include <opencv2/core.hpp>

namespace rgbd_arm {

using Point = cv::Vec3f;
using Points = std::vector<Point>;
using Camera = std::array<float, 4>;  // fx, fy, cx, cy in pixels

struct Options {
  float z_min, z_max, min_height, max_height, jump, tower_seam;
  int stride, max_planes, morph, min_area, iterations, seed;
  float support_threshold, support_ratio, support_extent, parallel_deg, tilt_deg, margin;
  float facet_ratio, plane_threshold, sphere_threshold;
  bool adaptive;
};

struct Segmentation {
  const char *status = "ok";
  double support_ms = 0;
  Point up{};
  std::vector<std::array<float, 4>> supports;  // camera plane n dot p = d
  int too_small = 0;
  // label, x, y, w, h, area, cx, cy
  std::vector<std::array<double, 8>> regions;
};

struct Plane {
  Point normal{};
  float d = 0, ratio = 0, rms = 0;
};

struct Fit {
  Point median{}, extent{}, low{}, high{};
  float horizontal_extent = 0;
  std::vector<Plane> facets;
  int count = 0;
  float size = 0, aspect = 0, global_rms = 0, noise = 0;
  float sphere_radius = 0, sphere_ratio = 0, sphere_rms = 0, facet_p90 = 0;
};

Segmentation segment(const cv::Mat1f &depth, const Camera &camera, const Options &cfg,
                     cv::Mat1f &heights, cv::Mat1i &labels);
Fit measure(const cv::Mat1f &depth, const cv::Mat1b &mask, const Camera &camera,
            const Options &cfg, const Point &up);

}  // namespace rgbd_arm
