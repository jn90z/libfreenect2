// Native Windows preview for Kinect v2. The USB and decoding work is confined
// to a worker thread; only the window thread owns GDI and controls.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <commdlg.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/registration.h>
#include "frame_view.h"
#include "snapshot_bmp.h"
#include "data_export.h"
#include "measurement.h"
#include <sstream>
#include <iomanip>
#include <array>
#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <filesystem>
#include <fstream>
#include <cwchar>

namespace
{
using namespace libfreenect2;
using namespace kinect_viewer;
using Clock = std::chrono::steady_clock;
constexpr int start_id = 100;
constexpr int stop_id = 101;
constexpr int refresh_id = 102;
constexpr int snapshot_id = 103;
constexpr int device_id = 104;
constexpr UINT snapshot_color_id = 201;
constexpr UINT snapshot_depth_id = 202;
constexpr UINT snapshot_ir_id = 203;
constexpr UINT snapshot_registered_id = 204;
constexpr UINT snapshot_raw_depth_id = 205;
constexpr UINT snapshot_undistorted_id = 206;
constexpr UINT snapshot_cloud_id = 207;
constexpr int backend_id = 105;
constexpr int cloud_id = 106;
constexpr int reset_view_id = 107;
constexpr int measure_id = 108;
constexpr int preview_top = 132;
constexpr UINT_PTR refresh_timer = 1;

struct Preview
{
  std::array<Image, 4> images;
  std::vector<float> raw_depth;
  std::vector<float> undistorted_depth;
  std::vector<CloudPoint> cloud;
  Freenect2Device::IrCameraParams ir{};
  Freenect2Device::ColorCameraParams color{};
  unsigned fps = 0;
  uint64_t frame_sets = 0;
  uint64_t invalid_frames = 0;
};

struct SensorSnapshot
{
  std::string status;
  std::shared_ptr<const Preview> preview;
  std::vector<std::string> serials;
};

class SensorWorker
{
public:
  ~SensorWorker() { stop(); join(); }
  bool running() const { return running_.load(); }
  void stop() { stop_.store(true); }
  void join() { if (worker_.joinable()) worker_.join(); }

  void start(std::string serial, std::string backend) { launch(false, std::move(serial), std::move(backend)); }
  void refresh() { launch(true, {}, {}); }

  SensorSnapshot snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return {status_, latest_, serials_};
  }

private:
  void launch(bool scan_only, std::string serial, std::string backend)
  {
    if (running()) return;
    join();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!scan_only) latest_.reset();
      status_ = "Searching for Kinect v2...";
    }
    stop_ = false;
    running_ = true;
    try { worker_ = std::thread(&SensorWorker::run, this, scan_only, std::move(serial), std::move(backend)); }
    catch (...) { running_ = false; setStatus("Unable to start sensor worker."); }
  }

  std::vector<std::string> enumerate(Freenect2 &context)
  {
    std::vector<std::string> serials;
    const int count = context.enumerateDevices();
    for (int i = 0; i < count; ++i)
      serials.push_back(context.getDeviceSerialNumber(i));
    {
      std::lock_guard<std::mutex> lock(mutex_);
      serials_ = serials;
    }
    return serials;
  }

  void setStatus(std::string status)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = std::move(status);
  }

  void run(bool scan_only, std::string serial, std::string backend)
  {
    try { capture(scan_only, std::move(serial), std::move(backend)); }
    catch (const std::exception &e) { setStatus(std::string("Sensor error: ") + e.what()); }
    catch (...) { setStatus("Unexpected sensor error."); }
    running_ = false;
  }

  void capture(bool scan_only, std::string serial, std::string backend)
  {
    // The context owns devices and the pipeline; keep the listener alive
    // until the context has drained and closed its device.
    SyncMultiFrameListener listener(Frame::Color | Frame::Ir | Frame::Depth);
    Freenect2 context;
    const auto serials = enumerate(context);
    if (stop_) { setStatus("Stopped."); return; }
    if (serials.empty())
    {
      setStatus("No Kinect v2 found. Check power, USB 3 and the USB driver.");
      return;
    }
    if (scan_only)
    {
      setStatus(std::to_string(serials.size()) + " Kinect v2 device(s) found. Select a device and Start.");
      return;
    }
    if (serial.empty())
      serial = serials.front();
    else if (std::find(serials.begin(), serials.end(), serial) == serials.end())
    {
      setStatus("Selected Kinect is no longer available. Refresh and choose another device.");
      return;
    }
    // Never initialize GLFW/OpenGL or the raw dump pipeline on the viewer worker.
    if (backend != "cpu" && backend != "cl" && backend != "clkde" &&
        backend != "cuda" && backend != "cudakde")
    {
      setStatus("Unsupported viewer depth backend.");
      return;
    }
    setStatus("Initializing " + backend + " depth backend...");
    std::unique_ptr<PacketPipeline> pipeline(createPacketPipeline(backend));
    if (!pipeline || !pipeline->good())
    {
      setStatus("Backend " + backend + " failed initialization. Select CPU and retry.");
      return;
    }
    if (stop_) { setStatus("Stopped."); return; }
    auto *device = context.openDevice(serial, pipeline.release());
    if (!device)
    {
      setStatus("Could not open Kinect " + serial + ". Check the USB driver and connection.");
      return;
    }
    device->setColorFrameListener(&listener);
    device->setIrAndDepthFrameListener(&listener);
    setStatus("Starting Kinect " + serial + "...");
    if (stop_ || !device->start())
    {
      device->close();
      setStatus(stop_ ? "Stopped." : "Unable to start streams.");
      return;
    }
    // Use the sensor's factory registration parameters. Scratch buffers are
    // reused for the entire capture session to avoid per-frame allocations.
    const auto ir_params = device->getIrCameraParams();
    const auto color_params = device->getColorCameraParams();
    Registration registration(ir_params, color_params);
    Frame undistorted(512, 424, 4, nullptr, Frame::Float);
    Frame registered(512, 424, 4, nullptr, Frame::BGRX);
    Frame bigdepth(1920, 1082, 4, nullptr, Frame::Float);
    std::vector<int> color_map(512 * 424);
    const std::string streaming = "Kinect " + serial + " | Firmware " + device->getFirmwareVersion() + " | Depth: " + backend;
    setStatus(streaming);
    auto last_frame = Clock::now();
    auto fps_start = last_frame;
    unsigned frame_count = 0;
    unsigned fps = 0;
    bool timed_out = false;
    uint64_t frame_sets = 0;
    uint64_t invalid_frames = 0;
    while (!stop_)
    {
      FrameMap frames;
      if (!listener.waitForNewFrame(frames, 100))
      {
        if (Clock::now() - last_frame >= std::chrono::seconds(5))
        {
          timed_out = true;
          break;
        }
        continue;
      }
      // Always release ownership even if conversion or allocation throws.
      struct Release
      {
        SyncMultiFrameListener &listener;
        FrameMap &frames;
        ~Release() { listener.release(frames); }
      } release{listener, frames};
      auto preview = std::make_shared<Preview>();
      constexpr std::array<Frame::Type, 3> types{Frame::Color, Frame::Depth, Frame::Ir};
      for (size_t i = 0; i < types.size(); ++i)
      {
        const auto found = frames.find(types[i]);
        if (found == frames.end() || !found->second ||
            !convertFrame(*found->second, types[i], preview->images[i]))
          ++invalid_frames;
      }
      // Preserve the decoded depth samples before the listener releases them.
      if (!preview->images[1].pixels.empty())
        copyDepth(*frames.at(Frame::Depth), preview->raw_depth);
      if (!preview->images[0].pixels.empty() && !preview->images[1].pixels.empty())
      {
        registration.apply(frames.at(Frame::Color), frames.at(Frame::Depth), &undistorted,
                           &registered, true, &bigdepth, color_map.data());
        if (convertFrame(registered, Frame::Color, preview->images[3], true))
        {
          copyDepth(undistorted, preview->undistorted_depth);
          preview->ir = ir_params;
          preview->color = color_params;
          // One sample in each 2x2 block for the interactive preview. Export
          // still uses the full resolution of the retained depth snapshot.
          preview->cloud = sampleCloud(registration, undistorted, preview->images[3], 2);
        }
      }
      last_frame = Clock::now();
      ++frame_count;
      const auto interval = std::chrono::duration_cast<std::chrono::milliseconds>(last_frame - fps_start);
      if (interval.count() >= 1000)
      {
        fps = static_cast<unsigned>(frame_count * 1000.0 / interval.count());
        frame_count = 0;
        fps_start = last_frame;
      }
      preview->fps = fps;
      preview->frame_sets = ++frame_sets;
      preview->invalid_frames = invalid_frames;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = std::move(preview);
      }
    }
    setStatus("Closing sensor...");
    device->stop();
    device->close();
    setStatus(timed_out ? "Stream timed out. Check sensor and reconnect." : "Stopped.");
  }

  std::atomic<bool> stop_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;
  std::mutex mutex_;
  std::string status_ = "Connect a Kinect v2, then select Start.";
  std::shared_ptr<const Preview> latest_;
  std::vector<std::string> serials_;
};

struct Window
{
  HWND start = nullptr;
  HWND stop = nullptr;
  HWND status = nullptr;
  HWND device = nullptr;
  HWND refresh = nullptr;
  HWND save = nullptr;
  HWND backend = nullptr;
  HWND backend_label = nullptr;
  HWND cloud_toggle = nullptr;
  HWND reset_view = nullptr;
  HWND measure_toggle = nullptr;
  std::shared_ptr<const Preview> measurement_preview;
  std::unique_ptr<MeasurementSession> measurement;
  bool invalid_point = false;
  bool cloud_mode = false;
  bool dragging = false;
  POINT drag_last{};
  OrbitCamera orbit;
  std::vector<std::string> backends;
  std::vector<std::string> serials;
  SensorWorker sensor;
  std::shared_ptr<const Preview> preview;
  std::string status_text;
  bool closing = false;
};

void text(HDC dc, RECT rectangle, const char *label, COLORREF color, UINT flags)
{
  SetTextColor(dc, color);
  SetBkMode(dc, TRANSPARENT);
  DrawTextA(dc, label, -1, &rectangle, flags);
}

ImageRect panelImageRect(RECT rect, const Image &image)
{
  return fitImage({int(rect.left+8), int(rect.top+34), int(rect.right-rect.left-16),
                   int(rect.bottom-rect.top-42)}, image.width, image.height);
}

void panel(HDC dc, RECT rect, const char *label, const Image *image)
{
  HBRUSH fill = CreateSolidBrush(RGB(30, 38, 50));
  FillRect(dc, &rect, fill);
  DeleteObject(fill);
  RECT caption = rect;
  caption.left += 10;
  caption.top += 7;
  caption.bottom = caption.top + 25;
  text(dc, caption, label, RGB(230, 238, 247), DT_LEFT | DT_SINGLELINE);
  const auto fitted = image ? panelImageRect(rect, *image) : ImageRect{};
  rect.top += 34;
  rect.left += 8; rect.right -= 8; rect.bottom -= 8;
  if (rect.right <= rect.left || rect.bottom <= rect.top) return;
  if (!image || image->pixels.empty())
  {
    text(dc, rect, "No frame", RGB(144, 160, 180), DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    return;
  }
  if (fitted.width <= 0 || fitted.height <= 0) return;
  BITMAPINFO info{};
  info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
  info.bmiHeader.biWidth = image->width;
  info.bmiHeader.biHeight = -image->height; // top-down image
  info.bmiHeader.biPlanes = 1;
  info.bmiHeader.biBitCount = 32;
  info.bmiHeader.biCompression = BI_RGB;
  SetStretchBltMode(dc, COLORONCOLOR);
  StretchDIBits(dc, fitted.left, fitted.top, fitted.width, fitted.height,
                0, 0, image->width, image->height, image->pixels.data(),
                &info, DIB_RGB_COLORS, SRCCOPY);
}

RECT measurementPanel(HWND hwnd)
{
  RECT rect{};
  GetClientRect(hwnd, &rect);
  return {10, preview_top, rect.right-10, rect.bottom-10};
}

void leaveMeasurement(Window &state)
{
  state.measurement.reset();
  state.measurement_preview.reset();
  state.invalid_point = false;
  SetWindowTextA(state.measure_toggle, "Measure");
  SetWindowTextA(state.reset_view, "Reset view");
}

void toggleMeasurement(HWND hwnd, Window &state)
{
  if (state.measurement) { leaveMeasurement(state); return; }
  const auto preview = state.preview;
  if (!preview || preview->undistorted_depth.size() != depth_pixels || preview->images[3].pixels.empty())
    return;
  try
  {
    state.measurement = std::make_unique<MeasurementSession>(preview->undistorted_depth, preview->ir, preview->color);
    state.measurement_preview = preview;
    state.invalid_point = false;
    state.cloud_mode = false;
    state.dragging = false;
    if (GetCapture() == hwnd) ReleaseCapture();
    SetWindowTextA(state.cloud_toggle, "3D view");
    SetWindowTextA(state.measure_toggle, "Exit measure");
    SetWindowTextA(state.reset_view, "Clear points");
  }
  catch (...)
  {
    leaveMeasurement(state);
    MessageBoxA(hwnd, "Measurement requires a valid registered depth snapshot.", "Measurement", MB_OK | MB_ICONERROR);
  }
}

std::string measurementStatus(const Window &state, bool running)
{
  std::ostringstream out;
  out << "Frozen frame " << state.measurement_preview->frame_sets
      << (running ? " | Capture continues in background" : " | Capture stopped") << "\r\n";
  if (state.invalid_point)
    out << "Invalid depth at selection. Choose a valid point (0.5-4.5 m).";
  else
  {
    out << std::fixed << std::setprecision(1);
    const auto &a = state.measurement->first();
    const auto &b = state.measurement->second();
    if (!a) out << "Click registered color to select point A.";
    else if (!b) out << "A: Z " << a->z*1000 << " mm, range " << a->rangeMm()
                     << " mm | Select point B.";
    else out << "A Z/range: " << a->z*1000 << "/" << a->rangeMm() << " mm | B: "
             << b->z*1000 << "/" << b->rangeMm() << " mm | Distance " << distanceMm(*a,*b) << " mm";
  }
  return out.str();
}

void drawMeasurements(HDC dc, ImageRect fitted, const MeasurementSession &session)
{
  const auto &a = session.first();
  const auto &b = session.second();
  if (!a) return;
  const auto pa = pixelToScreen(fitted, a->pixel, depth_width, depth_height);
  const auto pb = b ? pixelToScreen(fitted, b->pixel, depth_width, depth_height) : std::nullopt;
  if (!pa) return;
  const int saved = SaveDC(dc);
  if (!saved) return;
  IntersectClipRect(dc, fitted.left, fitted.top, fitted.left+fitted.width, fitted.top+fitted.height);
  HPEN pen = CreatePen(PS_SOLID, 2, RGB(246, 198, 43));
  if (pen)
  {
    HGDIOBJ old = SelectObject(dc, pen);
    if (pb)
    {
      MoveToEx(dc, pa->col, pa->row, nullptr);
      LineTo(dc, pb->col, pb->row);
    }
    const auto marker = [&](PixelPosition p, const char *label) {
      MoveToEx(dc, p.col-7, p.row, nullptr); LineTo(dc, p.col+8, p.row);
      MoveToEx(dc, p.col, p.row-7, nullptr); LineTo(dc, p.col, p.row+8);
      RECT caption{p.col+9, p.row-16, p.col+36, p.row+2};
      text(dc, caption, label, RGB(246,198,43), DT_LEFT | DT_SINGLELINE);
    };
    marker(*pa, "A");
    if (pb) marker(*pb, "B");
    SelectObject(dc, old);
    DeleteObject(pen);
  }
  RestoreDC(dc, saved);
}

std::string selectedSerial(const Window &state)
{
  const auto selected = SendMessageA(state.device, CB_GETCURSEL, 0, 0);
  if (selected <= 0 || static_cast<size_t>(selected) > state.serials.size())
    return {};
  return state.serials[static_cast<size_t>(selected) - 1];
}

std::string selectedBackend(const Window &state)
{
  const auto selected = SendMessageA(state.backend, CB_GETCURSEL, 0, 0);
  return selected >= 0 && static_cast<size_t>(selected) < state.backends.size()
      ? state.backends[static_cast<size_t>(selected)] : "cpu";
}

void updateDevices(Window &state, const std::vector<std::string> &serials)
{
  if (state.serials == serials) return;
  const std::string previous = selectedSerial(state);
  state.serials = serials;
  SendMessageA(state.device, CB_RESETCONTENT, 0, 0);
  SendMessageA(state.device, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("First available"));
  int selected = 0;
  for (size_t i = 0; i < serials.size(); ++i)
  {
    SendMessageA(state.device, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(serials[i].c_str()));
    if (serials[i] == previous) selected = static_cast<int>(i + 1);
  }
  SendMessageA(state.device, CB_SETCURSEL, selected, 0);
}

void saveSnapshot(HWND hwnd, const Window &state)
{
  const auto preview = state.measurement_preview ? state.measurement_preview : state.preview; // Freeze the displayed frame for export.
  if (!preview) return;
  HMENU menu = CreatePopupMenu();
  if (!menu) return;
  const char *labels[] = {"Color image", "Depth preview", "Infrared preview", "Registered color"};
  for (unsigned i = 0; i < preview->images.size(); ++i)
    AppendMenuA(menu, MF_STRING | (preview->images[i].pixels.empty() ? MF_GRAYED : MF_ENABLED),
                snapshot_color_id + i, labels[i]);
  AppendMenuA(menu, MF_SEPARATOR, 0, nullptr);
  AppendMenuA(menu, MF_STRING | (preview->raw_depth.empty() ? MF_GRAYED : MF_ENABLED),
              snapshot_raw_depth_id, "Depth data (float PFM)");
  AppendMenuA(menu, MF_STRING | (preview->undistorted_depth.empty() ? MF_GRAYED : MF_ENABLED),
              snapshot_undistorted_id, "Undistorted depth (float PFM)");
  AppendMenuA(menu, MF_STRING | (preview->undistorted_depth.empty() ? MF_GRAYED : MF_ENABLED),
              snapshot_cloud_id, "Colored point cloud (PLY)");
  RECT anchor{};
  GetWindowRect(state.save, &anchor);
  const UINT selection = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY,
                                        anchor.left, anchor.bottom, 0, hwnd, nullptr);
  DestroyMenu(menu);
  if (selection < snapshot_color_id || selection > snapshot_cloud_id) return;
  const size_t index = selection - snapshot_color_id;
  const wchar_t *defaults[] = {L"kinect-color.bmp", L"kinect-depth-preview.bmp", L"kinect-infrared-preview.bmp", L"kinect-registered.bmp", L"kinect-depth-mm.pfm", L"kinect-undistorted-mm.pfm", L"kinect-cloud.ply"};
  wchar_t path[32768]{};
  std::wcsncpy(path, defaults[index], sizeof(path) / sizeof(path[0]) - 1);
  OPENFILENAMEW dialog{};
  dialog.lStructSize = sizeof(dialog);
  dialog.hwndOwner = hwnd;
  const bool pfm = selection == snapshot_raw_depth_id || selection == snapshot_undistorted_id;
  const bool ply = selection == snapshot_cloud_id;
  dialog.lpstrFilter = pfm ? L"Float depth map (*.pfm)\0*.pfm\0\0" :
      ply ? L"Point cloud (*.ply)\0*.ply\0\0" : L"Bitmap image (*.bmp)\0*.bmp\0\0";
  dialog.lpstrFile = path;
  dialog.nMaxFile = static_cast<DWORD>(sizeof(path) / sizeof(path[0]));
  dialog.lpstrDefExt = pfm ? L"pfm" : ply ? L"ply" : L"bmp";
  dialog.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
  if (!GetSaveFileNameW(&dialog)) return;
  try
  {
    std::ofstream output(std::filesystem::path(path), std::ios::binary | std::ios::trunc);
    bool written = false;
    if (output)
    {
      if (selection == snapshot_raw_depth_id) written = writeDepthPfm(output, preview->raw_depth);
      else if (selection == snapshot_undistorted_id) written = writeDepthPfm(output, preview->undistorted_depth);
      else if (ply) written = writePointCloudPly(output, preview->undistorted_depth,
                                                 preview->images[3], preview->ir, preview->color);
      else written = writeBmp(output, preview->images[index]);
    }
    output.close();
    if (!written || !output)
      MessageBoxA(hwnd, "Could not save the selected data.", "Snapshot", MB_OK | MB_ICONERROR);
  }
  catch (...)
  {
    MessageBoxA(hwnd, "Could not save the selected data.", "Snapshot", MB_OK | MB_ICONERROR);
  }
}

void update(HWND hwnd, Window &state)
{
  const auto snapshot = state.sensor.snapshot();
  const bool running = state.sensor.running();
  updateDevices(state, snapshot.serials);
  std::string status = snapshot.status;
  if (running && snapshot.preview && status.rfind("Kinect ", 0) == 0)
    status += " | " + std::to_string(snapshot.preview->fps) + " FPS\r\n" +
        std::to_string(snapshot.preview->frame_sets) + " frame sets | " +
        std::to_string(snapshot.preview->invalid_frames) + " rejected/missing frames";
  if (state.measurement) status = measurementStatus(state, running);
  if (status != state.status_text)
  {
    state.status_text = status;
    SetWindowTextA(state.status, status.c_str());
  }
  EnableWindow(state.start, !running && !state.closing);
  EnableWindow(state.stop, running && !state.closing);
  EnableWindow(state.device, !running && !state.closing);
  EnableWindow(state.backend, !running && !state.closing);
  EnableWindow(state.refresh, !running && !state.closing);
  EnableWindow(state.save, (snapshot.preview || state.measurement_preview) && !state.closing);
  EnableWindow(state.cloud_toggle, !state.closing);
  EnableWindow(state.reset_view, (state.cloud_mode || state.measurement) && !state.closing);
  EnableWindow(state.measure_toggle, !state.closing && (state.measurement ||
      (snapshot.preview && snapshot.preview->undistorted_depth.size() == depth_pixels)));
  if (state.preview != snapshot.preview)
  {
    state.preview = snapshot.preview;
    RECT area{};
    GetClientRect(hwnd, &area);
    area.top = preview_top;
    if (!state.measurement) InvalidateRect(hwnd, &area, FALSE);
  }
  if (state.closing && !running)
  {
    state.sensor.join();
    DestroyWindow(hwnd);
  }
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wparam, LPARAM lparam)
{
  auto *state = reinterpret_cast<Window*>(GetWindowLongPtrA(hwnd, GWLP_USERDATA));
  if (message == WM_NCCREATE)
  {
    state = static_cast<Window*>(reinterpret_cast<CREATESTRUCTA*>(lparam)->lpCreateParams);
    SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(state));
  }
  if (!state) return DefWindowProcA(hwnd, message, wparam, lparam);
  switch (message)
  {
    case WM_CREATE:
    {
      const HINSTANCE instance = GetModuleHandleA(nullptr);
      state->device = CreateWindowA("COMBOBOX", "", WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL,
          12, 12, 218, 200, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(device_id)), instance, nullptr);
      state->refresh = CreateWindowA("BUTTON", "Refresh", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          238, 12, 84, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(refresh_id)), instance, nullptr);
      state->start = CreateWindowA("BUTTON", "Start", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          330, 12, 84, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(start_id)), instance, nullptr);
      state->stop = CreateWindowA("BUTTON", "Stop", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          422, 12, 84, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(stop_id)), instance, nullptr);
      state->save = CreateWindowA("BUTTON", "Save snapshot", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          514, 12, 126, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(snapshot_id)), instance, nullptr);
      state->backend_label = CreateWindowA("STATIC", "Depth backend:", WS_CHILD | WS_VISIBLE,
          12, 50, 100, 23, hwnd, nullptr, instance, nullptr);
      state->backend = CreateWindowA("COMBOBOX", "", WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWNLIST,
          118, 46, 200, 180, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(backend_id)), instance, nullptr);
      state->cloud_toggle = CreateWindowA("BUTTON", "3D view", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          330, 46, 100, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(cloud_id)), instance, nullptr);
      state->reset_view = CreateWindowA("BUTTON", "Reset view", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          438, 46, 100, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(reset_view_id)), instance, nullptr);
      state->measure_toggle = CreateWindowA("BUTTON", "Measure", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          546, 46, 100, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(measure_id)), instance, nullptr);
      state->status = CreateWindowA("STATIC", "Connect a Kinect v2, then select Start.",
          WS_CHILD | WS_VISIBLE | SS_LEFT, 12, 79, 650, 48, hwnd, nullptr, instance, nullptr);
      if (!state->start || !state->stop || !state->status || !state->device || !state->refresh || !state->save || !state->backend || !state->backend_label || !state->cloud_toggle || !state->reset_view || !state->measure_toggle) return -1;
      for (HWND control : {state->device, state->refresh, state->start, state->stop, state->save, state->status, state->backend, state->backend_label, state->cloud_toggle, state->reset_view, state->measure_toggle})
        SendMessageA(control, WM_SETFONT, reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)), TRUE);
      SendMessageA(state->device, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("First available"));
      SendMessageA(state->device, CB_SETCURSEL, 0, 0);
      for (const auto &name : getCompiledPacketPipelines())
      {
        if (name == "gl" || name == "dump") continue;
        state->backends.push_back(name);
        SendMessageA(state->backend, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(name.c_str()));
      }
      SendMessageA(state->backend, CB_SETCURSEL, 0, 0);
      EnableWindow(state->stop, FALSE);
      EnableWindow(state->save, FALSE);
      if (!SetTimer(hwnd, refresh_timer, 33, nullptr)) return -1;
      state->sensor.refresh();
      update(hwnd, *state);
      return 0;
    }
    case WM_COMMAND:
      if (!state->closing && LOWORD(wparam) == start_id && HIWORD(wparam) == BN_CLICKED)
      {
        leaveMeasurement(*state);
        state->orbit.reset();
        state->sensor.start(selectedSerial(*state), selectedBackend(*state));
      }
      if (LOWORD(wparam) == stop_id && HIWORD(wparam) == BN_CLICKED) state->sensor.stop();
      if (!state->closing && LOWORD(wparam) == refresh_id && HIWORD(wparam) == BN_CLICKED) state->sensor.refresh();
      if (!state->closing && LOWORD(wparam) == snapshot_id && HIWORD(wparam) == BN_CLICKED) saveSnapshot(hwnd, *state);
      if (!state->closing && LOWORD(wparam) == cloud_id && HIWORD(wparam) == BN_CLICKED)
      {
        leaveMeasurement(*state);
        state->cloud_mode = !state->cloud_mode;
        state->dragging = false;
        if (GetCapture() == hwnd) ReleaseCapture();
        SetWindowTextA(state->cloud_toggle, state->cloud_mode ? "Camera views" : "3D view");
        InvalidateRect(hwnd, nullptr, FALSE);
      }
      if (!state->closing && LOWORD(wparam) == reset_view_id && HIWORD(wparam) == BN_CLICKED)
      {
        if (state->measurement) { state->measurement->clear(); state->invalid_point = false; }
        else state->orbit.reset();
        InvalidateRect(hwnd, nullptr, FALSE);
      }
      if (!state->closing && LOWORD(wparam) == measure_id && HIWORD(wparam) == BN_CLICKED)
      {
        toggleMeasurement(hwnd, *state);
        InvalidateRect(hwnd, nullptr, FALSE);
      }
      update(hwnd, *state);
      return 0;
    case WM_LBUTTONDOWN:
      if (state->measurement && !state->closing)
      {
        const auto fitted = panelImageRect(measurementPanel(hwnd), state->measurement_preview->images[3]);
        const auto pixel = screenToPixel(fitted, GET_X_LPARAM(lparam), GET_Y_LPARAM(lparam), depth_width, depth_height);
        if (pixel)
        {
          state->invalid_point = !state->measurement->select(*pixel);
          update(hwnd, *state);
          InvalidateRect(hwnd, nullptr, FALSE);
        }
        return 0;
      }
      if (state->cloud_mode && GET_Y_LPARAM(lparam) >= preview_top)
      {
        state->dragging = true;
        state->drag_last = {GET_X_LPARAM(lparam), GET_Y_LPARAM(lparam)};
        SetCapture(hwnd);
      }
      return 0;
    case WM_MOUSEMOVE:
      if (state->dragging && state->cloud_mode && GetCapture() == hwnd)
      {
        const POINT next{GET_X_LPARAM(lparam), GET_Y_LPARAM(lparam)};
        state->orbit.rotate(next.x - state->drag_last.x, next.y - state->drag_last.y);
        state->drag_last = next;
        InvalidateRect(hwnd, nullptr, FALSE);
      }
      return 0;
    case WM_LBUTTONUP:
      state->dragging = false;
      if (GetCapture() == hwnd) ReleaseCapture();
      return 0;
    case WM_CAPTURECHANGED:
      state->dragging = false;
      return 0;
    case WM_MOUSEWHEEL:
      if (state->cloud_mode)
      {
        POINT cursor{GET_X_LPARAM(lparam), GET_Y_LPARAM(lparam)};
        ScreenToClient(hwnd, &cursor);
        if (cursor.y >= preview_top)
        {
          state->orbit.zoomBy(double(GET_WHEEL_DELTA_WPARAM(wparam)) / WHEEL_DELTA);
          InvalidateRect(hwnd, nullptr, FALSE);
          return 0;
        }
      }
      return DefWindowProcA(hwnd, message, wparam, lparam);
    case WM_TIMER:
      if (wparam == refresh_timer) update(hwnd, *state);
      return 0;
    case WM_SIZE:
      if (state->status) MoveWindow(state->status, 12, 79,
          (std::max)(0, int(LOWORD(lparam)) - 24), 48, TRUE);
      InvalidateRect(hwnd, nullptr, FALSE);
      return 0;
    case WM_GETMINMAXINFO:
      reinterpret_cast<MINMAXINFO*>(lparam)->ptMinTrackSize = {720, 480};
      return 0;
    case WM_PAINT:
    {
      PAINTSTRUCT paint{};
      HDC dc = BeginPaint(hwnd, &paint);
      RECT area{};
      GetClientRect(hwnd, &area);
      const int width = area.right;
      const int height = area.bottom;
      // Paint to an off-screen bitmap to minimize flickering at 30 FPS.
      HDC back = CreateCompatibleDC(dc);
      HBITMAP bitmap = back ? CreateCompatibleBitmap(dc, width, height) : nullptr;
      HGDIOBJ previous = bitmap ? SelectObject(back, bitmap) : nullptr;
      HDC target = previous ? back : dc;
      HBRUSH background = CreateSolidBrush(RGB(18, 23, 32));
      RECT canvas{0, preview_top - 4, width, height};
      FillRect(target, &canvas, background);
      DeleteObject(background);
      SelectObject(target, GetStockObject(DEFAULT_GUI_FONT));
      const LONG split = width / 2;
      const LONG middle = preview_top + (height - preview_top) / 2;
      const auto *p = state->preview.get();
      if (state->measurement)
      {
        const RECT rect = measurementPanel(hwnd);
        const auto &image = state->measurement_preview->images[3];
        panel(target, rect, "Frozen registered color | Select two points", &image);
        drawMeasurements(target, panelImageRect(rect, image), *state->measurement);
      }
      else if (state->cloud_mode)
      {
        Image rendered;
        try
        {
          if (p && (state->orbit.fitted || fitCloud(p->cloud, state->orbit)))
            renderCloud(p->cloud, state->orbit, rendered);
        }
        catch (...) { rendered = Image{}; }
        const std::string title = "3D point cloud | Drag to rotate | Wheel to zoom | " +
            std::to_string(p ? p->cloud.size() : 0) + " sampled points";
        panel(target, RECT{10, preview_top, width - 10, height - 10}, title.c_str(), &rendered);
      }
      else
      {
        panel(target, RECT{10, preview_top, split - 5, middle - 5}, "Color | 1920 x 1080", p ? &p->images[0] : nullptr);
        panel(target, RECT{10, middle + 5, split - 5, height - 10}, "Registered color | 512 x 424", p ? &p->images[3] : nullptr);
        panel(target, RECT{split + 5, preview_top, width - 10, middle - 5}, "Depth | 512 x 424 | 0.5-4.5 m", p ? &p->images[1] : nullptr);
        panel(target, RECT{split + 5, middle + 5, width - 10, height - 10}, "Infrared | 512 x 424", p ? &p->images[2] : nullptr);
      }
      if (previous)
      {
        BitBlt(dc, 0, preview_top - 4, width, (std::max)(0, height - preview_top + 4), back, 0, preview_top - 4, SRCCOPY);
        SelectObject(back, previous);
      }
      if (bitmap) DeleteObject(bitmap);
      if (back) DeleteDC(back);
      EndPaint(hwnd, &paint);
      return 0;
    }
    case WM_CLOSE:
      state->closing = true;
      state->sensor.stop();
      update(hwnd, *state);
      return 0;
    case WM_DESTROY:
      KillTimer(hwnd, refresh_timer);
      PostQuitMessage(0);
      return 0;
  }
  return DefWindowProcA(hwnd, message, wparam, lparam);
}
} // namespace

int WINAPI WinMain(HINSTANCE instance, HINSTANCE, LPSTR command, int show)
{
  // Package smoke test: exercise loading the executable and linked DLLs,
  // without requiring a connected sensor or opening a window.
  if (command && std::strcmp(command, "--self-test") == 0)
  {
    libfreenect2::Frame frame(512, 424, 4);
    frame.format = libfreenect2::Frame::Float;
    std::memset(frame.data, 0, frame.width * frame.height * frame.bytes_per_pixel);
    Image image;
    return convertFrame(frame, libfreenect2::Frame::Depth, image) ? 0 : 1;
  }
  SetProcessDPIAware();
  WNDCLASSA wc{};
  wc.lpfnWndProc = windowProc;
  wc.hInstance = instance;
  wc.lpszClassName = "KinectV2PortableViewer";
  wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
  wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
  if (!RegisterClassA(&wc)) return 1;
  Window state;
  HWND hwnd = CreateWindowA(wc.lpszClassName, "Kinect v2 Viewer", WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
      CW_USEDEFAULT, CW_USEDEFAULT, 1200, 770, nullptr, nullptr, instance, &state);
  if (!hwnd) return 1;
  ShowWindow(hwnd, show);
  UpdateWindow(hwnd);
  MSG message{};
  while (GetMessageA(&message, nullptr, 0, 0) > 0)
  {
    TranslateMessage(&message);
    DispatchMessageA(&message);
  }
  state.sensor.stop();
  state.sensor.join();
  return static_cast<int>(message.wParam);
}
