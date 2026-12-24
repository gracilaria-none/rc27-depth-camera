#include "geometry.hpp"

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <limits>

namespace py = pybind11;
using namespace rgbd_arm;

namespace {

Options options(const py::dict &c) {
  const auto real = [&](const char *key) { return c[key].cast<float>(); };
  const auto integer = [&](const char *key) { return c[key].cast<int>(); };
  Options o{};
  o.z_min = real("depth_min_m");
  o.z_max = real("depth_max_m");
  o.min_height = real("object_min_height_m");
  o.max_height = real("object_max_height_m");
  o.jump = real("split_jump_m");
  o.tower_seam = 2 * std::max(real("red_cube_size_m"), real("blue_cube_size_m"));
  o.stride = integer("support_stride");
  o.max_planes = integer("support_plane_max_count");
  o.morph = integer("depth_morph_kernel");
  o.min_area = integer("min_area_px");
  o.iterations = integer("ransac_iterations");
  o.seed = integer("random_seed");
  o.support_threshold = real("support_plane_threshold_m");
  o.support_ratio = real("support_plane_min_ratio");
  o.support_extent = real("support_plane_min_extent_m");
  o.parallel_deg = real("support_plane_parallel_deg");
  o.tilt_deg = real("support_plane_max_tilt_deg");
  o.margin = real("plane_region_margin_m");
  o.facet_ratio = real("facet_min_inlier_ratio");
  o.plane_threshold = real("plane_inlier_threshold_m");
  o.sphere_threshold = real("sphere_inlier_threshold_m");
  o.adaptive = c["adaptive_thresholds"].cast<bool>();
  if (o.stride < 1 || o.stride > 16 || o.max_planes < 1 || o.max_planes > 16 ||
      o.morph < 0 || o.morph > 31 || o.iterations < 1 || o.iterations > 1000) {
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
  return py::dict("median"_a=xyz(fit.median), "extent"_a=xyz(fit.extent),
                  "low"_a=xyz(fit.low), "high"_a=xyz(fit.high),
                  "horizontal_extent"_a=fit.horizontal_extent,
                  "facets"_a=facets, "n_points"_a=fit.count, "size"_a=fit.size,
                  "aspect"_a=fit.aspect, "plane_global_rms"_a=fit.global_rms,
                  "noise_sigma"_a=fit.noise, "sphere_radius"_a=fit.sphere_radius,
                  "sphere_inlier_ratio"_a=fit.sphere_ratio, "sphere_rms"_a=fit.sphere_rms,
                  "facet_p90"_a=fit.facet_p90);
}

py::tuple segment_image(const Options &cfg, const py::array_t<float> &depth, const Camera &camera) {
  auto z = view(depth);
  py::array_t<float> heights({z.rows, z.cols});
  py::array_t<int> labels({z.rows, z.cols});
  auto h = view(heights);
  auto l = view(labels);
  Segmentation result;
  {
    py::gil_scoped_release unlocked;
    result = segment(z, camera, cfg, h, l);
  }
  return py::make_tuple(result.status, result.support_ms, xyz(result.up), result.too_small,
                        result.regions, heights, labels, result.supports);
}

}  // namespace

PYBIND11_MODULE(_rgbd_arm_geometry, m) {
  py::class_<Options>(m, "Geometry")
      .def(py::init(&options))
      .def("segment", &segment_image)
      .def("measure", &measure_roi);
}
