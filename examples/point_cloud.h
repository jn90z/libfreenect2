#pragma once
// Shared metric point sampling and bounded software rendering for the native
// viewer. Coordinates are supplied by libfreenect2 factory registration.
#include "frame_view.h"
#include <libfreenect2/registration.h>
#include <limits>

namespace kinect_viewer
{
constexpr int depth_width = 512;
constexpr int depth_height = 424;
constexpr size_t depth_pixels = size_t(depth_width) * depth_height;
struct CloudPoint { float x, y, z; uint32_t rgb; };

inline bool sampleCloudInto(const libfreenect2::Registration &registration,
                            const libfreenect2::Frame &undistorted,
                            const Image &registered, std::vector<CloudPoint> &points, int stride = 1)
{
  using libfreenect2::Frame;
  points.clear();
  if (stride < 1 || stride > depth_height || !undistorted.data ||
      undistorted.width != depth_width || undistorted.height != depth_height ||
      undistorted.bytes_per_pixel != 4 || undistorted.format != Frame::Float || undistorted.status ||
      registered.width != depth_width || registered.height != depth_height ||
      registered.pixels.size() != depth_pixels)
    return false;
  points.reserve(size_t((depth_width+stride-1)/stride) * ((depth_height+stride-1)/stride));
  for (int row = 0; row < depth_height; row += stride)
    for (int col = 0; col < depth_width; col += stride)
    {
      CloudPoint point{};
      registration.getPointXYZ(&undistorted, row, col, point.x, point.y, point.z);
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || point.z <= 0)
        continue;
      point.rgb = registered.pixels[size_t(row) * depth_width + col];
      points.push_back(point);
    }
  return true;
}

inline std::vector<CloudPoint> sampleCloud(const libfreenect2::Registration &registration,
                                          const libfreenect2::Frame &undistorted,
                                          const Image &registered, int stride = 1)
{
  std::vector<CloudPoint> points;
  sampleCloudInto(registration, undistorted, registered, points, stride);
  return points;
}

struct OrbitCamera
{
  double yaw = 0, pitch = 0, zoom = 1;
  double cx = 0, cy = 0, cz = 0, radius = 1;
  bool fitted = false;

  void rotate(double dx, double dy)
  {
    if (!std::isfinite(dx) || !std::isfinite(dy)) return;
    yaw = std::remainder(yaw + dx * 0.008, 6.283185307179586);
    pitch = std::clamp(pitch + dy * 0.008, -1.5, 1.5);
  }
  void zoomBy(double steps)
  {
    if (!std::isfinite(steps)) return;
    zoom = std::clamp(zoom * std::pow(1.15, std::clamp(steps, -100.0, 100.0)), 0.25, 4.0);
  }
  void reset() { *this = OrbitCamera{}; }
};

// Only the preview is restricted to the standard 0.5--4.5 m display range;
// exports retain every valid depth measurement.
inline bool visibleCloudPoint(const CloudPoint &p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         p.z >= 0.5f && p.z <= 4.5f;
}

inline bool fitCloud(const std::vector<CloudPoint> &points, OrbitCamera &camera)
{
  const double inf = std::numeric_limits<double>::infinity();
  double lo[3] = {inf,inf,inf}, hi[3] = {-inf,-inf,-inf};
  for (const auto &p : points)
  {
    if (!visibleCloudPoint(p)) continue;
    const double xyz[3] = {p.x,p.y,p.z};
    for (unsigned k = 0; k < 3; ++k)
    {
      lo[k] = (std::min)(lo[k], xyz[k]);
      hi[k] = (std::max)(hi[k], xyz[k]);
    }
  }
  if (!std::isfinite(lo[0])) return false;
  camera.cx = (lo[0] + hi[0]) / 2;
  camera.cy = (lo[1] + hi[1]) / 2;
  camera.cz = (lo[2] + hi[2]) / 2;
  camera.radius = (std::max)(0.05, std::hypot(hi[0]-lo[0], hi[1]-lo[1], hi[2]-lo[2]) / 2);
  camera.fitted = true;
  return true;
}

// Perspective projection with per-pixel depth testing. The fixed raster is
// stretched by GDI after rendering; no GL context or graphics dependency.
inline bool renderCloudInto(const std::vector<CloudPoint> &points, const OrbitCamera &camera,
                            Image &out, std::vector<double> &zbuffer, int width = 640, int height = 480)
{
  constexpr uint32_t background = 0x18202c;
  if (!camera.fitted || width < 1 || height < 1 || width > 1024 || height > 1024 ||
      !std::isfinite(camera.radius) || camera.radius <= 0 ||
      !std::isfinite(camera.zoom) || camera.zoom <= 0 ||
      !std::isfinite(camera.yaw) || !std::isfinite(camera.pitch) ||
      !std::isfinite(camera.cx) || !std::isfinite(camera.cy) || !std::isfinite(camera.cz))
    { clearImage(out); return false; }
  out.width = width;
  out.height = height;
  out.pixels.assign(size_t(width) * height, background);
  zbuffer.assign(out.pixels.size(), std::numeric_limits<double>::infinity());
  const double cyaw = std::cos(camera.yaw), syaw = std::sin(camera.yaw);
  const double cpitch = std::cos(camera.pitch), spitch = std::sin(camera.pitch);
  const double distance = 3.0 * camera.radius / camera.zoom;
  const double focal = 0.85 * (std::min)(width, height);
  const double near_plane = (std::max)(0.001, camera.radius * 0.001);
  for (const auto &p : points)
  {
    if (!visibleCloudPoint(p)) continue;
    const double x = p.x - camera.cx, y = p.y - camera.cy, z = p.z - camera.cz;
    const double xr = cyaw*x + syaw*z;
    const double zr = -syaw*x + cyaw*z;
    const double yr = cpitch*y - spitch*zr;
    const double depth = spitch*y + cpitch*zr + distance;
    if (!std::isfinite(depth) || depth <= near_plane) continue;
    const double px = width*0.5 + focal*xr/depth;
    const double py = height*0.5 + focal*yr/depth;
    // Check before casting: offscreen projections may be extremely large.
    if (!std::isfinite(px) || !std::isfinite(py) || px < 0 || py < 0 ||
        px >= width || py >= height) continue;
    const int ix = static_cast<int>(px), iy = static_cast<int>(py);
    // A small splat makes the decimated preview easier to inspect.
    for (int dy = 0; dy < 2 && iy+dy < height; ++dy)
      for (int dx = 0; dx < 2 && ix+dx < width; ++dx)
      {
        const size_t index = size_t(iy+dy)*width + ix+dx;
        if (depth < zbuffer[index])
        {
          zbuffer[index] = depth;
          out.pixels[index] = p.rgb & 0x00ffffffu;
        }
      }
  }
  return true;
}

inline bool renderCloud(const std::vector<CloudPoint> &points, const OrbitCamera &camera,
                        Image &out, int width = 640, int height = 480)
{
  std::vector<double> zbuffer;
  return renderCloudInto(points, camera, out, zbuffer, width, height);
}
}
