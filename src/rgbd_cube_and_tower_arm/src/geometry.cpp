#include "geometry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>

#include <opencv2/imgproc.hpp>

namespace rgbd_arm {
namespace {

using Clock = std::chrono::steady_clock;

float quantile(std::vector<float> &values, float fraction) {
  auto pivot = values.begin() + static_cast<size_t>((values.size() - 1) * fraction);
  std::nth_element(values.begin(), pivot, values.end());
  return *pivot;
}

// Project without allocating a full H x W x 3 point cloud.
struct Rays {
  std::vector<float> x, y;
  Rays(cv::Size size, const Camera &k) : x(size.width), y(size.height) {
    for (int i = 0; i < size.width; ++i) x[i] = (i - k[2]) / k[0];
    for (int i = 0; i < size.height; ++i) y[i] = (i - k[3]) / k[1];
  }
  Point at(int u, int v, float z) const { return {x[u] * z, y[v] * z, z}; }
};

struct Basis {
  Point u, v;
  explicit Basis(const Point &n) {
    const Point ref = std::abs(n[2]) < 0.9f ? Point{0, 0, 1} : Point{1, 0, 0};
    u = cv::normalize(n.cross(ref));
    v = n.cross(u);
  }
};

// The minimum eigenvector of the centred covariance is the least-squares normal.
Plane refine(const Points &points) {
  cv::Vec3d sum{};
  for (const auto &p : points) sum += cv::Vec3d(p);
  const cv::Vec3d center = sum / static_cast<double>(points.size());
  cv::Matx33d cov = cv::Matx33d::zeros();
  for (const auto &p : points) {
    const cv::Vec3d delta = cv::Vec3d(p) - center;
    cov += delta * delta.t();
  }
  cv::Matx33d vectors;
  cv::Vec3d values;
  cv::eigen(cov, values, vectors);
  Point normal(vectors(2, 0), vectors(2, 1), vectors(2, 2));
  float d = normal.dot(Point(center));
  if (d > 0) { normal = -normal; d = -d; }
  return {normal, d, 0, static_cast<float>(std::sqrt(std::max(0., values[2]) / points.size()))};
}

Plane fit_plane(const Points &points, float threshold, int iterations, std::mt19937 &rng) {
  // Score hypotheses on a bounded set, then refine and retest all sampled points.
  std::uniform_int_distribution<size_t> pick(0, points.size() - 1);
  const size_t stride = (points.size() + 1199) / 1200;
  const int sample_count = static_cast<int>((points.size() + stride - 1) / stride);
  int best = 0;
  Plane model;
  for (int i = 0; i < iterations; ++i) {
    const Point &a = points[pick(rng)], &b = points[pick(rng)], &c = points[pick(rng)];
    Point n = (b - a).cross(c - a);
    float len = std::sqrt(n.dot(n));
    if (len < 1e-8f) continue;
    n /= len;
    const float d = n.dot(a);
    int count = 0;
    for (size_t j = 0; j < points.size(); j += stride) {
      count += std::abs(n.dot(points[j]) - d) <= threshold;
    }
    if (count > best) {
      best = count;
      model = {n, d};
      if (count == sample_count) break;
    }
  }
  if (!best) return {};
  Points inliers;
  inliers.reserve(points.size());
  for (const auto &p : points) {
    if (std::abs(model.normal.dot(p) - model.d) <= threshold) inliers.push_back(p);
  }
  if (inliers.size() < 3) return {};
  model = refine(inliers);
  int count = 0;
  for (const auto &p : points) count += std::abs(model.normal.dot(p) - model.d) <= threshold;
  model.ratio = float(count) / points.size();
  return model;
}

struct Support {
  Plane plane;
  Basis basis;
  float umin = INFINITY, umax = -INFINITY, vmin = INFINITY, vmax = -INFINITY;

  explicit Support(Plane p) : plane(p), basis(p.normal) {}
  void include(const Point &point) {
    float u = point.dot(basis.u), v = point.dot(basis.v);
    umin = std::min(u, umin); umax = std::max(u, umax);
    vmin = std::min(v, vmin); vmax = std::max(v, vmax);
  }
  float height(const Point &point, float margin) const {
    float h = point.dot(plane.normal) - plane.d;
    if (h < -0.02f) return INFINITY;
    const float u = point.dot(basis.u), v = point.dot(basis.v);
    if (u < umin - margin || u > umax + margin || v < vmin - margin || v > vmax + margin)
      return INFINITY;
    return h;
  }
};

bool contiguous(const cv::Mat1b &mask, int count) {
  cv::Mat labels, stats, centers;
  const int n = cv::connectedComponentsWithStats(mask, labels, stats, centers, 8);
  for (int i = 1; i < n; ++i) {
    if (stats.at<int>(i, cv::CC_STAT_AREA) >= count * 0.8f) return true;
  }
  return false;
}

std::vector<Support> find_support(const cv::Mat1f &depth, const Rays &rays,
                                  const Options &cfg, Segmentation &result) {
  const int step = cfg.stride;
  cv::Mat1b mask((depth.rows + step - 1) / step, (depth.cols + step - 1) / step);
  Points points;
  std::vector<int> pixels;
  points.reserve(mask.total());
  pixels.reserve(mask.total());
  for (int v = 0; v < depth.rows; v += step) {
    for (int u = 0; u < depth.cols; u += step) {
      float z = depth(v, u);
      if (!(z > cfg.z_min && z < cfg.z_max)) continue;
      points.push_back(rays.at(u, v, z));
      pixels.push_back((v / step) * mask.cols + u / step);
    }
  }
  const size_t total = points.size();
  if (total < size_t(std::max(12, 200 / (step * step)))) {
    result.status = "not_enough_depth";
    return {};
  }
  std::mt19937 rng(cfg.seed);
  std::vector<Support> supports;
  const float tilt = std::cos(cfg.tilt_deg * CV_PI / 180);
  const float parallel = std::cos(cfg.parallel_deg * CV_PI / 180);
  for (int attempt = 0; attempt < cfg.max_planes + 2 && points.size() >= 12; ++attempt) {
    const auto p = fit_plane(points, cfg.support_threshold, cfg.iterations, rng);
    if (p.ratio < cfg.support_ratio || p.ratio <= 0) break;
    const bool horizontal = -p.normal[1] >= tilt &&
      (supports.empty() || p.normal.dot(result.up) >= parallel);
    Support candidate(p);
    mask.setTo(0);
    size_t remaining = 0;
    for (size_t i = 0; i < points.size(); ++i) {
      const auto &point = points[i];
      if (std::abs(point.dot(p.normal) - p.d) <= cfg.support_threshold) {
        if (horizontal) {
          candidate.include(point);
          mask.data[pixels[i]] = 1;
        }
      } else {
        points[remaining] = point;
        pixels[remaining++] = pixels[i];
      }
    }
    const float extent = std::max(candidate.umax - candidate.umin, candidate.vmax - candidate.vmin);
    if (horizontal && extent >= cfg.support_extent && contiguous(mask, points.size() - remaining)) {
      if (supports.empty()) result.up = p.normal;
      result.supports.push_back({p.normal[0], p.normal[1], p.normal[2], p.d});
      supports.push_back(candidate);
      if (static_cast<int>(supports.size()) >= cfg.max_planes || remaining < 0.30 * total) break;
    }
    points.resize(remaining);
    pixels.resize(remaining);
  }
  if (supports.empty()) result.status = "no_support_plane";
  return supports;
}

// Remove both sides of a 3-D discontinuity. Test the original mask for every pair
// so the outcome is independent of scan order. Invalid depth never bridges a gap.
cv::Mat1b split(const cv::Mat1b &mask, const cv::Mat1f &depth, const cv::Mat1f &heights,
                const Rays &rays, const Options &cfg) {
  if (cfg.jump <= 0) return mask;
  cv::Mat1b out = mask.clone();
  const cv::Point offsets[] = {{1, 0}, {0, 1}, {1, 1}, {-1, 1}};
  for (int y = 0; y < mask.rows; ++y) {
    for (int x = 0; x < mask.cols; ++x) {
      if (!mask(y, x)) continue;
      const Point p = rays.at(x, y, depth(y, x));
      for (const auto &delta : offsets) {
        const int u = x + delta.x, v = y + delta.y;
        if (u < 0 || u >= mask.cols || v >= mask.rows || !mask(v, u)) continue;
        const Point diff = p - rays.at(u, v, depth(v, u));
        float threshold = cfg.jump;
        // Near the 35 + 35 cm shoulder a grazing ray can move several cm per
        // pixel on the horizontal ledge. Relax only on that same-height ledge.
        if (std::abs(heights(y, x) - cfg.tower_seam) < 0.025f &&
            std::abs(heights(y, x) - heights(v, u)) < 0.015f) {
          threshold = std::max(threshold, 0.05f);
        }
        if (diff.dot(diff) > threshold * threshold) out(y, x) = out(v, u) = 0;
      }
    }
  }
  return out;
}

// Fit a sphere only on ambiguous non-planar single objects. Stacked layers
// only need plane normals for their centre, never the sphere classification.
void check_sphere(const Points &points, float threshold, Fit &fit) {
  cv::Matx44d lhs = cv::Matx44d::zeros();
  cv::Vec4d rhs{};
  for (const auto &p : points) {
    const cv::Vec3d q = cv::Vec3d(p) - cv::Vec3d(fit.median);
    const cv::Vec4d a{2*q[0], 2*q[1], 2*q[2], 1};
    lhs += a * a.t();
    rhs += a * q.dot(q);
  }
  cv::Vec4d sol;
  if (!cv::solve(lhs, rhs, sol, cv::DECOMP_CHOLESKY)) return;
  const Point c{float(sol[0]), float(sol[1]), float(sol[2])};
  const double r2 = sol[3] + c.dot(c);
  if (!(r2 > 0)) return;
  fit.sphere_radius = std::sqrt(r2);
  std::vector<float> residuals;
  int count = 0;
  double sse = 0;
  for (const auto &p : points) {
    const Point delta = p - (c + fit.median);
    float residual = std::sqrt(delta.dot(delta)) - fit.sphere_radius;
    if (std::abs(residual) <= threshold) { ++count; sse += residual * residual; }
    float nearest = INFINITY;
    for (auto &f : fit.facets) nearest = std::min(nearest, std::abs(p.dot(f.normal) - f.d));
    residuals.push_back(nearest);
  }
  fit.sphere_ratio = float(count) / points.size();
  if (count) fit.sphere_rms = std::sqrt(sse / count);
  if (!fit.facets.empty()) fit.facet_p90 = quantile(residuals, 0.90f);
}

}  // namespace

Segmentation segment(const cv::Mat1f &depth, const Camera &camera, const Options &cfg,
                     cv::Mat1f &heights, cv::Mat1i &labels) {
  Segmentation result;
  const Rays rays(depth.size(), camera);
  const auto start = Clock::now();
  const auto supports = find_support(depth, rays, cfg, result);
  result.support_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  if (supports.empty()) {
    heights.setTo(INFINITY);
    labels.setTo(0);
    return result;
  }
  cv::Mat1b mask(depth.size());
  for (int y = 0; y < depth.rows; ++y) {
    for (int x = 0; x < depth.cols; ++x) {
      float z = depth(y, x), height = INFINITY;
      if (z > cfg.z_min && z < cfg.z_max) {
        Point p = rays.at(x, y, z);
        for (const auto &s : supports) height = std::min(height, s.height(p, cfg.margin));
      }
      heights(y, x) = height;
      mask(y, x) = height >= cfg.min_height && height <= cfg.max_height;
    }
  }
  if (cfg.morph > 1) {
    auto kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {cfg.morph, cfg.morph});
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    for (int y = 0; y < depth.rows; ++y) {
      for (int x = 0; x < depth.cols; ++x) {
        if (mask(y, x) && !std::isfinite(heights(y, x))) mask(y, x) = 0;
      }
    }
  }
  mask = split(mask, depth, heights, rays, cfg);
  cv::Mat stats, centers;
  const int n = cv::connectedComponentsWithStats(mask, labels, stats, centers, 8);
  for (int i = 1; i < n; ++i) {
    const int *s = stats.ptr<int>(i);
    if (s[cv::CC_STAT_AREA] < cfg.min_area) {
      ++result.too_small;
      continue;
    }
    result.regions.push_back({double(i), double(s[0]), double(s[1]), double(s[2]),
                              double(s[3]), double(s[4]), centers.at<double>(i, 0),
                              centers.at<double>(i, 1)});
  }
  return result;
}

Fit measure(const cv::Mat1f &depth, const cv::Mat1b &mask, const Camera &camera,
            const Options &cfg, const Point &up) {
  const bool single = up.dot(up) == 0;
  const Rays rays(depth.size(), camera);
  Fit fit;
  const int stride = std::max(1, (cv::countNonZero(mask) + 2999) / 3000);
  Points points;
  points.reserve(3000);
  std::vector<float> laplacian;
  Point low{INFINITY, INFINITY, INFINITY}, high = -low;
  Point hmin = low, hmax = high;
  for (int y = 0; y < depth.rows; ++y) {
    for (int x = 0; x < depth.cols; ++x) {
      if (!mask(y, x)) continue;
      float z = depth(y, x);
      if (!(z > cfg.z_min && z < cfg.z_max)) continue;
      const Point p = rays.at(x, y, z);
      for (int j = 0; j < 3; ++j) {
        low[j] = std::min(low[j], p[j]); high[j] = std::max(high[j], p[j]);
      }
      if (!single) {
        const Point flat = p - p.dot(up) * up;
        for (int j = 0; j < 3; ++j) {
          hmin[j] = std::min(hmin[j], flat[j]);
          hmax[j] = std::max(hmax[j], flat[j]);
        }
      }
      if (fit.count++ % stride) continue;
      points.push_back(p);
      if (cfg.adaptive && x > 0 && x + 1 < mask.cols && mask(y, x-1) && mask(y, x+1)) {
        const float a = depth(y, x-1), b = depth(y, x+1);
        if (std::abs(z-a) < 0.03f && std::abs(z-b) < 0.03f)
          laplacian.push_back(std::abs(a + b - 2*z));
      }
    }
  }
  if (points.size() < 3) return fit;
  fit.low = low;
  fit.high = high;
  if (!single) {
    const Point span = hmax - hmin;
    fit.horizontal_extent = std::max({span[0], span[1], span[2]});
  }
  fit.extent = high - low;
  std::vector<float> component(points.size());
  for (int j = 0; j < 3; ++j) {
    for (size_t i = 0; i < points.size(); ++i) component[i] = points[i][j];
    fit.median[j] = quantile(component, 0.5f);
  }
  if (laplacian.size() >= 20) fit.noise = quantile(laplacian, 0.5f) / (0.6745f * std::sqrt(6.f));
  const float threshold = fit.noise > 0 ? std::clamp(2.5f * fit.noise, 0.0025f, 0.012f)
                                        : cfg.plane_threshold;
  Points remaining = points;
  std::mt19937 rng(cfg.seed);
  for (int i = 0; i < 3 && remaining.size() >= 20; ++i) {
    auto plane = fit_plane(remaining, threshold, cfg.iterations, rng);
    plane.ratio *= float(remaining.size()) / points.size();
    if (plane.ratio < cfg.facet_ratio || plane.ratio <= 0) break;
    fit.facets.push_back(plane);
    remaining.erase(std::remove_if(remaining.begin(), remaining.end(), [&](const Point &p) {
      return std::abs(p.dot(plane.normal) - plane.d) <= threshold;
    }), remaining.end());
    if (remaining.size() < cfg.facet_ratio * points.size()) break;
  }
  if (!single) return fit;
  fit.global_rms = refine(points).rms;
  if (fit.global_rms > 0.003f && (fit.facets.empty() || fit.facets.front().ratio < 0.85f)) {
    const float limit = fit.noise > 0 ? std::clamp(3.f * fit.noise, 0.005f, 0.016f)
                                      : cfg.sphere_threshold;
    check_sphere(points, limit, fit);
  }
  if (fit.facets.empty()) return fit;
  const Basis basis(fit.facets.front().normal);
  std::vector<cv::Point2f> projected;
  projected.reserve(points.size());
  for (const auto &p : points) projected.emplace_back(p.dot(basis.u), p.dot(basis.v));
  const auto rect = cv::minAreaRect(projected).size;
  fit.size = std::max(rect.width, rect.height);
  fit.aspect = fit.size / std::max(1e-6f, std::min(rect.width, rect.height));
  return fit;
}

}  // namespace rgbd_arm
