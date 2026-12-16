#include "geometry.hpp"

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <limits>

namespace py = pybind11;
using namespace rgbd_free;

namespace {

Options options(const py::dict &c) {
  const auto real = [&](const char *key) { return c[key].cast<float>(); };
  const auto integer = [&](const char *key) { return c[key].cast<int>(); };
  Options o{};
  o.z_min = real("depth_min_m");
  o.z_max = real("depth_max_m");
  o.jump = real("split_jump_m");
  o.saturation = integer("hsv_sat_min");
  o.value = integer("hsv_val_min");
  o.chroma = integer("min_chroma");
  const auto set_color = [&](const char *key, unsigned char color) {
    auto ranges = c[key].cast<std::vector<int>>();
    for (size_t index = 0; index + 1 < ranges.size(); index += 2) {
      for (int hue = ranges[index]; hue <= ranges[index + 1]; ++hue)
        o.colors.at(hue) = color;
    }
  };
  set_color("blue_hue_ranges", 2);
  set_color("red_hue_ranges", 1);
  o.min_area = integer("min_area_px");
  o.iterations = integer("ransac_iterations");
  o.seed = integer("random_seed");
  o.facet_ratio = real("facet_min_inlier_ratio");
  o.plane_threshold = real("plane_inlier_threshold_m");
  o.sphere_threshold = real("sphere_inlier_threshold_m");
  o.adaptive = c["adaptive_thresholds"].cast<bool>();
  if (o.iterations < 1 || o.iterations > 1000) {
    throw py::value_error("Invalid geometry configuration");
  }
  return o;
}

template <typename T>
cv::Mat_<T> view(const py::array_t<T> &array) {
  constexpr py::ssize_t item = sizeof(T);
  if (array.ndim() != 2 || array.size() < 1 || array.size() > std::numeric_limits<int>::max() ||
      array.strides(1) != item || array.strides(0) < array.shape(1) * item ||
      array.strides(0) % item != 0) {
    throw py::value_error("Expected a 2-D image with contiguous pixels");
  }
  // OpenCV has no read-only Mat view. Both input images stay const in the kernel.
  return {int(array.shape(0)), int(array.shape(1)), const_cast<T *>(array.data()),
          size_t(array.strides(0))};
}

py::tuple xyz(const Point &p) { return py::make_tuple(p[0], p[1], p[2]); }

py::dict measure_roi(const Options &cfg, const py::array_t<float> &depth,
                     const py::array_t<uint8_t> &mask, const Camera &camera,
                     const std::array<float, 3> &up) {
  auto z = view(depth);
  auto m = view(mask);
  if (z.size() != m.size()) throw py::value_error("ROI and mask sizes differ");
  Fit fit;
  {
    py::gil_scoped_release unlocked;
    fit = measure(z, m, camera, cfg, {up[0], up[1], up[2]});
  }
  py::list facets;
  for (const auto &p : fit.facets) facets.append(py::make_tuple(xyz(p.normal), p.d, p.ratio, p.rms));
  using namespace pybind11::literals;
  return py::dict("up"_a=xyz(fit.up), "median"_a=xyz(fit.median), "extent"_a=xyz(fit.extent),
                  "low"_a=xyz(fit.low), "high"_a=xyz(fit.high),
                  "horizontal_extent"_a=fit.horizontal_extent,
                  "facets"_a=facets, "n_points"_a=fit.count, "size"_a=fit.size,
                  "aspect"_a=fit.aspect, "plane_global_rms"_a=fit.global_rms,
                  "noise_sigma"_a=fit.noise, "sphere_radius"_a=fit.sphere_radius,
                  "sphere_inlier_ratio"_a=fit.sphere_ratio, "sphere_rms"_a=fit.sphere_rms,
                  "facet_p90"_a=fit.facet_p90);
}

py::array_t<uint8_t> color_image(const Options &cfg,
    const py::array_t<uint8_t, py::array::c_style | py::array::forcecast> &hsv) {
  if (hsv.ndim() != 3 || hsv.shape(2) != 3 || hsv.size() < 3 ||
      hsv.size() > std::numeric_limits<int>::max()) throw py::value_error("Expected HSV8");
  cv::Mat3b image(int(hsv.shape(0)), int(hsv.shape(1)),
                  reinterpret_cast<cv::Vec3b *>(const_cast<uint8_t *>(hsv.data())));
  py::array_t<uint8_t> colors({image.rows, image.cols});
  auto target = view(colors);
  {
    py::gil_scoped_release unlocked;
    classify(image, cfg, target);
  }
  return colors;
}

py::tuple segment_image(const Options &cfg, const py::array_t<float> &depth,
                        const py::array_t<uint8_t> &colors) {
  auto z = view(depth);
  auto mask = view(colors);
  if (mask.size() != z.size()) throw py::value_error("Color and depth sizes differ");
  py::array_t<int> labels({z.rows, z.cols});
  auto output = view(labels);
  Segmentation result;
  {
    py::gil_scoped_release unlocked;
    result = segment(z, mask, cfg, output);
  }
  return py::make_tuple(result.status, result.too_small, result.regions, labels);
}

}

PYBIND11_MODULE(_rgbd_free_geometry, m) {
  py::class_<Options>(m, "Geometry")
      .def(py::init(&options))
      .def("colors", &color_image)
      .def("segment", &segment_image)
      .def("measure", &measure_roi);
}
