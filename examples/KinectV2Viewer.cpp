// Native Windows preview for Kinect v2. The USB and decoding work is confined
// to a worker thread; only the window thread owns GDI and controls.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <commdlg.h>
#include <commctrl.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/registration.h>
#include "frame_view.h"
#include "snapshot_bmp.h"
#include "data_export.h"
#include "measurement.h"
#include "recording.h"
#include "playback.h"
#include "stream_health.h"
#include "capture_settings.h"
#include "viewer_preferences.h"
#include "preview_builder.h"
#include "component_finder/camera_io.h"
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
constexpr UINT snapshot_component_bundle_id = 208;
constexpr int backend_id = 105;
constexpr int cloud_id = 106;
constexpr int reset_view_id = 107;
constexpr int measure_id = 108;
constexpr int record_id = 109;
constexpr int replay_id = 110;
constexpr int reconnect_id = 111;
constexpr int settings_id = 112;
constexpr int pause_id = 113;
constexpr int previous_id = 114;
constexpr int next_id = 115;
constexpr int timeline_id = 116;
constexpr int preview_top = 202;
constexpr UINT_PTR refresh_timer = 1;

struct SensorSnapshot
{
  std::string status;
  std::shared_ptr<const Preview> preview;
  std::vector<std::string> serials;
  PlaybackCursor playback;
};

class SensorWorker
{
public:
  ~SensorWorker() { stop(); join(); }
  bool running() const { return running_.load(); }
  void stop() { stop_.store(true); }
  void join() { if (worker_.joinable()) worker_.join(); }

  void start(std::string serial, std::string backend, bool reconnect, CaptureSettings settings)
  { launch(false, std::move(serial), std::move(backend), {}, false, reconnect, settings); }
  void refresh() { launch(true, {}, {}); }
  void record(std::string serial, std::string backend, std::filesystem::path path, CaptureSettings settings)
  { launch(false, std::move(serial), std::move(backend), std::move(path), false, false, settings); }
  void replay(std::filesystem::path path) { launch(false, {}, {}, std::move(path), true); }

  void togglePlayback() { std::lock_guard<std::mutex> lock(mutex_); playback_.toggle(); }
  void stepPlayback(bool forward) { std::lock_guard<std::mutex> lock(mutex_); playback_.step(forward); }
  void seekPlayback(size_t frame) { std::lock_guard<std::mutex> lock(mutex_); playback_.seek(frame); }

  SensorSnapshot snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return {status_, latest_, serials_, playback_};
  }

private:
  void launch(bool scan_only, std::string serial, std::string backend,
              std::filesystem::path path = {}, bool playback = false, bool reconnect = false,
              CaptureSettings settings = {})
  {
    if (running()) return;
    join();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!scan_only) latest_.reset();
      playback_ = {};
      status_ = playback ? "Opening recording..." : "Searching for Kinect v2...";
    }
    stop_ = false;
    running_ = true;
    try { worker_ = std::thread(&SensorWorker::run, this, scan_only, std::move(serial), std::move(backend), std::move(path), playback, reconnect, settings); }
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

  void run(bool scan_only, std::string serial, std::string backend, std::filesystem::path path, bool playback, bool reconnect, CaptureSettings settings)
  {
    try
    {
      if (playback) play(path);
      else
      {
        ReconnectBudget budget(reconnect && !scan_only && path.empty());
        auto result = capture(scan_only, serial, backend, path, budget.attempts(), settings);
        while (budget.next(result, stop_.load()))
        {
          {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_.reset(); // do not present stale images as live during recovery
            status_ = "Reconnecting to Kinect " + serial + " | attempt " +
                std::to_string(budget.attempts()) + "/" + std::to_string(ReconnectBudget::maximum_attempts);
          }
          // Each attempt constructs a fresh USB context and pipeline. Wait
          // in small intervals so Stop can cancel the reconnect delay.
          for (unsigned i = 0; i < 20 && !stop_; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          if (stop_) break;
          result = capture(false, serial, backend, path, budget.attempts(), settings);
        }
        if (stop_) { if (path.empty()) setStatus("Stopped."); }
        else if (budget.attempts() == ReconnectBudget::maximum_attempts &&
                 (result == CaptureResult::timed_out || result == CaptureResult::retryable_error))
          setStatus("Reconnect limit reached. Check power/USB, then press Start to retry.");
      }
    }
    catch (const std::exception &e) { setStatus(std::string("Sensor error: ") + e.what()); }
    catch (...) { setStatus("Unexpected sensor error."); }
    { std::lock_guard<std::mutex> lock(mutex_); playback_ = {}; }
    running_ = false;
  }

  CaptureResult capture(bool scan_only, std::string &serial, const std::string &backend,
                        const std::filesystem::path &path, unsigned reconnect_attempt,
                        const CaptureSettings &settings)
  {
    // The context owns devices and the pipeline; keep the listener alive
    // until the context has drained and closed its device.
    SyncMultiFrameListener listener(Frame::Color | Frame::Ir | Frame::Depth,
                                    SyncMultiFrameListener::Buffering::OnePendingSet);
    Freenect2 context;
    const auto serials = enumerate(context);
    if (stop_) { setStatus("Stopped."); return CaptureResult::done; }
    if (serials.empty())
    {
      setStatus("No Kinect v2 found. Check power, USB 3 and the USB driver.");
      return CaptureResult::retryable_error;
    }
    if (scan_only)
    {
      setStatus(std::to_string(serials.size()) + " Kinect v2 device(s) found. Select a device and Start.");
      return CaptureResult::done;
    }
    if (serial.empty())
      serial = serials.front();
    else if (std::find(serials.begin(), serials.end(), serial) == serials.end())
    {
      setStatus("Selected Kinect is no longer available. Refresh and choose another device.");
      return CaptureResult::retryable_error;
    }
    // Never initialize GLFW/OpenGL or the raw dump pipeline on the viewer worker.
    if (backend != "cpu" && backend != "cl" && backend != "clkde" &&
        backend != "cuda" && backend != "cudakde")
    {
      setStatus("Unsupported viewer depth backend.");
      return CaptureResult::fatal_error;
    }
    // A requested GPU backend may be compiled in but unusable on this laptop
    // (missing ICD, device loss, incompatible driver). Fall back before opening
    // a sensor or recording, and label the actual backend in the stream status.
    std::string active_backend=backend;
    setStatus("Initializing " + backend + " depth backend...");
    std::unique_ptr<PacketPipeline> pipeline;
    try { pipeline.reset(createPacketPipeline(backend)); }
    catch(const std::bad_alloc &) { throw; }
    catch(const std::exception &) { if(backend=="cpu")throw; }
    if((!pipeline||!pipeline->good())&&backend!="cpu"&&!stop_){
      pipeline.reset();
      active_backend="cpu";
      setStatus("Backend "+backend+" unavailable; initializing CPU fallback...");
      pipeline.reset(createPacketPipeline(active_backend));
    }
    if (!pipeline || !pipeline->good())
    {
      setStatus(stop_?"Stopped.":"Depth backend initialization failed (CPU fallback unavailable).");
      return stop_?CaptureResult::done:CaptureResult::fatal_error;
    }
    if (stop_) { setStatus("Stopped."); return CaptureResult::done; }
    auto *device = context.openDevice(serial, pipeline.release());
    if (!device)
    {
      setStatus("Could not open Kinect " + serial + ". Check the USB driver and connection.");
      return CaptureResult::retryable_error;
    }
    if (stop_) { device->close(); return CaptureResult::done; }
    if (!settings.valid()) { device->close(); setStatus("Invalid capture settings."); return CaptureResult::fatal_error; }
    setStatus("Configuring capture settings...");
    applyCaptureSettings(*device, Freenect2Device::Config{}, settings);
    device->setColorFrameListener(&listener);
    device->setIrAndDepthFrameListener(&listener);
    setStatus("Starting Kinect " + serial + "...");
    if (stop_ || !device->start())
    {
      device->close();
      setStatus(stop_ ? "Stopped." : "Unable to start streams.");
      return stop_ ? CaptureResult::done : CaptureResult::retryable_error;
    }
    // Use the sensor's factory registration parameters. Scratch buffers are
    // reused for the entire capture session to avoid per-frame allocations.
    const auto ir_params = device->getIrCameraParams();
    const auto color_params = device->getColorCameraParams();
    PreviewBuilder builder(ir_params, color_params, serial);
    std::ofstream recording_file;
    const bool recording_requested = !path.empty();
    if (recording_requested)
    {
      recording_file.open(path, std::ios::binary | std::ios::trunc);
      if (!recording_file || !recording::writeHeader(recording_file, ir_params, color_params, recording::Version::v2))
      {
        device->close();
        setStatus("Could not create recording or invalid sensor calibration.");
        return CaptureResult::fatal_error;
      }
    }
    uint64_t recorded = 0;
    uint64_t stored_bytes = 0;
    recording::Codec codec;
    bool write_failed = false;
    auto last_recorded = Clock::now();
    const std::string streaming = "Kinect " + serial + " | Firmware " + device->getFirmwareVersion() + " | Depth: " + active_backend + (active_backend!=backend?" (fallback from "+backend+")":"") + (recording_requested ? " | RECORDING" : "") +
        (reconnect_attempt ? " | Reconnect " + std::to_string(reconnect_attempt) : "");
    setStatus(streaming);
    auto last_complete = Clock::now();
    auto fps_start = last_complete;
    unsigned frame_count = 0;
    unsigned fps = 0;
    bool timed_out = false;
    uint64_t frame_sets = 0;
    std::array<SequenceHealth, 3> health{};
    uint64_t wait_polls = 0;
    constexpr std::array<Frame::Type, 3> types{Frame::Color, Frame::Depth, Frame::Ir};
    while (!stop_)
    {
      FrameMap frames;
      if (!listener.waitForNewFrame(frames, 100))
      {
        ++wait_polls;
        if (Clock::now() - last_complete >= std::chrono::seconds(5))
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
      const auto received = Clock::now();
      auto preview = builder.build(frames);
      const bool complete = !preview->images[0].pixels.empty() &&
          !preview->images[1].pixels.empty() && !preview->images[2].pixels.empty();
      for (size_t i = 0; i < types.size(); ++i)
        if (!preview->images[i].pixels.empty()) health[i].observe(frames.at(types[i])->sequence);
      if (recording_requested && complete)
      {
        const auto delta = recorded ? std::chrono::duration_cast<std::chrono::microseconds>(received-last_recorded).count() : 0;
        if (!recording::writeCompressedSet(recording_file, codec, static_cast<uint64_t>(delta),
                                 *frames.at(Frame::Color), *frames.at(Frame::Depth), *frames.at(Frame::Ir), stored_bytes))
        {
          write_failed = true;
          break;
        }
        last_recorded = received;
        ++recorded;
      }
      const auto now = Clock::now();
      if (complete) { ++frame_count; last_complete = now; }
      const auto interval = std::chrono::duration_cast<std::chrono::milliseconds>(now - fps_start);
      if (interval.count() >= 1000)
      {
        fps = static_cast<unsigned>(frame_count * 1000.0 / interval.count());
        frame_count = 0;
        fps_start = now;
      }
      preview->fps = fps;
      preview->frame_sets = ++frame_sets;
      preview->recorded_sets = recorded;
      preview->recorded_bytes = stored_bytes;
      preview->health = health;
      preview->wait_polls = wait_polls;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = std::move(preview);
      }
      if (now - last_complete >= std::chrono::seconds(5)) { timed_out = true; break; }
    }
    setStatus("Closing sensor...");
    device->close();
    if (recording_requested)
    {
      if (!write_failed && !recording::finish(recording_file)) write_failed = true;
      recording_file.close();
      if (!recording_file) write_failed = true;
      setStatus(write_failed ? "Recording write failed; only complete frame sets may be recoverable." :
          (timed_out ? "Sensor timed out. " : "Stopped. ") + std::to_string(recorded) + " frame sets saved.");
    }
    else setStatus(timed_out ? "Stream timed out. Check sensor and reconnect." : "Stopped.");
    if (write_failed) return CaptureResult::fatal_error;
    return timed_out && !recording_requested ? CaptureResult::timed_out : CaptureResult::done;
  }

  void play(const std::filesystem::path &path)
  {
    std::ifstream input(path, std::ios::binary);
    Freenect2Device::IrCameraParams ir{};
    Freenect2Device::ColorCameraParams color{};
    recording::Version version{};
    if (!recording::readHeader(input, ir, color, version))
    {
      setStatus("Invalid or unsupported K2REC recording.");
      return;
    }
    setStatus("Indexing recording for seeking...");
    const auto index = recording::buildIndex(input, version, [this]{ return stop_.load(); });
    if (stop_) { setStatus("Playback stopped."); return; }
    if (index.entries.empty())
    {
      setStatus("Recording contains no complete frame sets.");
      return;
    }
    PreviewBuilder builder(ir, color);
    recording::FrameSet set;
    recording::Codec codec;
    const FrameMap frames{{Frame::Color, &set.color}, {Frame::Depth, &set.depth}, {Frame::Ir, &set.ir}};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      playback_.begin(index.entries.size(), index.status != recording::IndexStatus::complete);
      status_ = index.status == recording::IndexStatus::limit ? "Playback | Index limit reached (first million sets)" :
          index.status == recording::IndexStatus::complete ? "Playback" : "Playback | Incomplete file; showing indexed prefix";
    }
    auto previous = Clock::now();
    while (!stop_)
    {
      PlaybackCursor cursor;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        cursor = playback_;
      }
      const auto target = cursor.next();
      if (!target)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      const auto &entry = index.entries[*target];
      // Keep sequential playback paced by captured intervals. Explicit seeks
      // and frame stepping are immediate and do not wait for capture gaps.
      if (!cursor.requested &&
          Clock::now() < previous + std::chrono::microseconds((std::min)(entry.delta_us, uint64_t{5000000})))
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      if (recording::readIndexedSet(input, entry, set, version, codec) != recording::ReadResult::frame)
      {
        // A newer seek may have superseded this read. Do not terminate it.
        std::lock_guard<std::mutex> lock(mutex_);
        if (playback_.generation != cursor.generation) continue;
        status_ = "Recording read or checksum failed at frame " + std::to_string(*target + 1);
        return;
      }
      auto preview = builder.build(frames);
      preview->frame_sets = *target + 1;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_ || !playback_.publish(*target, cursor.generation)) continue;
        latest_ = std::move(preview);
      }
      previous = Clock::now();
    }
    setStatus("Playback stopped.");
  }

  std::atomic<bool> stop_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;
  std::mutex mutex_;
  std::string status_ = "Connect a Kinect v2, then select Start.";
  std::shared_ptr<const Preview> latest_;
  std::vector<std::string> serials_;
  PlaybackCursor playback_;
};

// Window-thread-only offscreen raster. Retain GDI objects until a resize;
// always restore the original bitmap before destruction.
class BackBuffer
{
public:
  BackBuffer() = default;
  BackBuffer(const BackBuffer &) = delete;
  BackBuffer &operator=(const BackBuffer &) = delete;
  ~BackBuffer() { reset(); }

  HDC ensure(HDC reference, int width, int height)
  {
    if (dc_ && width_ == width && height_ == height) return dc_;
    reset();
    if (width <= 0 || height <= 0) return nullptr;
    dc_ = CreateCompatibleDC(reference);
    bitmap_ = dc_ ? CreateCompatibleBitmap(reference, width, height) : nullptr;
    previous_ = bitmap_ ? SelectObject(dc_, bitmap_) : nullptr;
    if (!previous_ || previous_ == HGDI_ERROR) { reset(); return nullptr; }
    width_ = width;
    height_ = height;
    return dc_;
  }
private:
  void reset()
  {
    if (dc_ && previous_ && previous_ != HGDI_ERROR) SelectObject(dc_, previous_);
    if (bitmap_) DeleteObject(bitmap_);
    if (dc_) DeleteDC(dc_);
    dc_ = nullptr; bitmap_ = nullptr; previous_ = nullptr;
    width_ = height_ = 0;
  }
  HDC dc_ = nullptr;
  HBITMAP bitmap_ = nullptr;
  HGDIOBJ previous_ = nullptr;
  int width_ = 0, height_ = 0;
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
  HWND record = nullptr;
  HWND replay = nullptr;
  HWND reconnect = nullptr;
  HWND settings_button = nullptr;
  HWND pause = nullptr;
  HWND previous = nullptr;
  HWND next = nullptr;
  HWND timeline = nullptr;
  size_t timeline_count = 0;
  ViewerPreferences preferences;
  std::filesystem::path preference_path;
  std::string preference_notice;
  bool preference_write_blocked = false;
  bool device_list_initialized = false;
  std::vector<std::string> detected_serials;
  std::shared_ptr<const Preview> measurement_preview;
  std::unique_ptr<MeasurementSession> measurement;
  bool invalid_point = false;
  bool cloud_mode = false;
  bool dragging = false;
  POINT drag_last{};
  OrbitCamera orbit;
  BackBuffer back_buffer;
  Image rendered_cloud;
  std::vector<double> cloud_zbuffer;
  std::vector<std::string> backends;
  std::vector<std::string> serials;
  SensorWorker sensor;
  std::shared_ptr<const Preview> preview;
  std::string status_text;
  bool closing = false;
  bool self_test = false; // skip preferences and USB discovery in UI smoke mode
};

// Do not depend on the launch directory or registry: settings travel with the
// extracted application. The previous file survives an interrupted write.
void loadViewerPreferences(Window &state)
{
  wchar_t module[32768]{};
  constexpr DWORD capacity = static_cast<DWORD>(sizeof(module)/sizeof(module[0]));
  const DWORD length = GetModuleFileNameW(nullptr, module, capacity);
  if (!length || length >= capacity)
  {
    state.preference_notice = "Settings unavailable: executable path could not be resolved.";
    state.preference_write_blocked = true;
    return;
  }
  try
  {
    state.preference_path = std::filesystem::path(module).parent_path() / L"KinectV2Viewer.settings";
    const DWORD attrs = GetFileAttributesW(state.preference_path.c_str());
    if (attrs == INVALID_FILE_ATTRIBUTES)
    {
      const DWORD error = GetLastError();
      if (error == ERROR_FILE_NOT_FOUND || error == ERROR_PATH_NOT_FOUND) return;
    }
    std::ifstream input(state.preference_path, std::ios::binary);
    if (input && readPreferences(input, state.preferences)) return;
  }
  catch (...) {}
  state.preference_notice = "Settings unreadable or unsupported; using defaults. Reset saved preferences to replace.";
  state.preference_write_blocked = true;
}

bool saveViewerPreferences(Window &state)
{
  if (state.preference_write_blocked || state.preference_path.empty()) return false;
  std::filesystem::path temporary;
  try
  {
    temporary = state.preference_path;
    temporary += L"." + std::to_wstring(GetCurrentProcessId()) + L".tmp";
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    const bool written = out && writePreferences(out, state.preferences);
    out.close();
    if (written && out && MoveFileExW(temporary.c_str(), state.preference_path.c_str(),
                                      MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
    {
      state.preference_notice.clear();
      return true;
    }
  }
  catch (...) {}
  if (!temporary.empty()) DeleteFileW(temporary.c_str());
  state.preference_notice = "Settings not saved: folder is not writable or file is unavailable.";
  return false;
}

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

std::string measurementStatus(const Window &state, bool running, const std::string &source_status)
{
  std::ostringstream out;
  out << "Frozen frame " << state.measurement_preview->frame_sets
      << (running && source_status.rfind("Kinect ", 0) == 0 ?
          (source_status.find("RECORDING") != std::string::npos ? " | RECORDING continues" : " | Live capture continues") : " | " + source_status) << "\r\n";
  if (state.invalid_point)
    out << "Invalid depth at selection. Choose a valid point (0.5-4.5 m).";
  else
  {
    out << std::fixed << std::setprecision(1);
    const auto &a = state.measurement->first();
    const auto &b = state.measurement->second();
    if (!a) out << "Click registered color to select point A.";
    else {
      const auto xyz=[&](const MeasurementPoint &p){
        out<<std::setprecision(4)<<p.x<<" "<<p.y<<" "<<p.z<<std::setprecision(1);
      };
      out<<"A XYZ (m): ";xyz(*a);out<<" | Range "<<a->rangeMm()<<" mm";
      if(!b)out<<" | Select point B.";
      else {out<<"\r\nB XYZ (m): ";xyz(*b);out<<" | Range "<<b->rangeMm()
           <<" mm | Distance "<<distanceMm(*a,*b)<<" mm";}
    }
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

void updateDevices(Window &state, const std::vector<std::string> &serials, bool force = false)
{
  if (!force && state.device_list_initialized && state.detected_serials == serials) return;
  state.detected_serials = serials;
  state.device_list_initialized = true;
  state.serials = serials;
  SendMessageA(state.device, CB_RESETCONTENT, 0, 0);
  SendMessageA(state.device, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("First available"));
  int selected = 0;
  for (size_t i = 0; i < serials.size(); ++i)
  {
    SendMessageA(state.device, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(serials[i].c_str()));
    if (serials[i] == state.preferences.serial) selected = static_cast<int>(i + 1);
  }
  // Never silently substitute another sensor if the preferred one is absent.
  if (!selected && !state.preferences.serial.empty())
  {
    const std::string label = state.preferences.serial + " (not detected)";
    state.serials.push_back(state.preferences.serial);
    selected = static_cast<int>(state.serials.size());
    SendMessageA(state.device, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(label.c_str()));
  }
  SendMessageA(state.device, CB_SETCURSEL, selected, 0);
}

void selectPreferredBackend(Window &state)
{
  auto found = std::find(state.backends.begin(), state.backends.end(), state.preferences.backend);
  if (found == state.backends.end())
  {
    state.preferences.backend = "cpu";
    found = std::find(state.backends.begin(), state.backends.end(), "cpu");
    if (state.preference_notice.empty())
      state.preference_notice = "Saved backend unavailable in this build; CPU selected.";
  }
  SendMessageA(state.backend, CB_SETCURSEL,
      found == state.backends.end() ? 0 : static_cast<int>(found-state.backends.begin()), 0);
}

// Save one retained frame as a local, provenance-preserving dataset. The
// final completion marker is written only after all files have closed.
bool writeComponentBundle(const std::filesystem::path &path,const Preview &preview)
{
  using namespace component_finder::scan;
  CameraProfile camera;
  camera.sensor_id=preview.sensor_id;
  camera.fx=preview.ir.fx;camera.fy=preview.ir.fy;
  camera.cx=preview.ir.cx;camera.cy=preview.ir.cy;
  camera.distortion={preview.ir.k1,preview.ir.k2,preview.ir.p1,preview.ir.p2,preview.ir.k3};
  if(!valid(camera)||preview.undistorted_depth.size()!=depth_pixels||
     preview.images[3].width!=depth_width||preview.images[3].height!=depth_height||
     preview.images[3].pixels.size()!=depth_pixels||!std::filesystem::create_directory(path))return false;
  const auto write=[&](const char *name,auto emit){
    std::ofstream out(path/name,std::ios::binary);
    if(!out||!emit(out))return false;
    out.close();return bool(out);
  };
  return write("camera.cfcamera",[&](auto &out){return writeCameraProfile(out,camera);})&&
    write("registered.bmp",[&](auto &out){return writeBmp(out,preview.images[3]);})&&
    write("undistorted.pfm",[&](auto &out){return writeDepthPfm(out,preview.undistorted_depth);})&&
    write("cloud.ply",[&](auto &out){return writePointCloudPly(out,preview.undistorted_depth,preview.images[3],preview.ir,preview.color);})&&
    write("complete.txt",[](auto &out){out<<"CFBUNDLE 1\n";return bool(out);});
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
  AppendMenuA(menu, MF_STRING | (preview->undistorted_depth.empty() || preview->images[3].pixels.empty() ? MF_GRAYED : MF_ENABLED),
              snapshot_component_bundle_id, "ComponentFinder frame bundle (new folder)");
  RECT anchor{};
  GetWindowRect(state.save, &anchor);
  const UINT selection = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY,
                                        anchor.left, anchor.bottom, 0, hwnd, nullptr);
  DestroyMenu(menu);
  if (selection < snapshot_color_id || selection > snapshot_component_bundle_id) return;
  const size_t index = selection - snapshot_color_id;
  const wchar_t *defaults[] = {L"kinect-color.bmp", L"kinect-depth-preview.bmp", L"kinect-infrared-preview.bmp", L"kinect-registered.bmp", L"kinect-depth-mm.pfm", L"kinect-undistorted-mm.pfm", L"kinect-cloud.ply", L"kinect-frame.cfbundle"};
  wchar_t path[32768]{};
  std::wcsncpy(path, defaults[index], sizeof(path) / sizeof(path[0]) - 1);
  OPENFILENAMEW dialog{};
  dialog.lStructSize = sizeof(dialog);
  dialog.hwndOwner = hwnd;
  const bool pfm = selection == snapshot_raw_depth_id || selection == snapshot_undistorted_id;
  const bool ply = selection == snapshot_cloud_id;
  const bool bundle=selection==snapshot_component_bundle_id;
  dialog.lpstrFilter = bundle ? L"New frame bundle (*.cfbundle)\0*.cfbundle\0\0" : pfm ? L"Float depth map (*.pfm)\0*.pfm\0\0" :
      ply ? L"Point cloud (*.ply)\0*.ply\0\0" : L"Bitmap image (*.bmp)\0*.bmp\0\0";
  dialog.lpstrFile = path;
  dialog.nMaxFile = static_cast<DWORD>(sizeof(path) / sizeof(path[0]));
  dialog.lpstrDefExt = pfm ? L"pfm" : ply ? L"ply" : L"bmp";
  dialog.Flags = OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR | (bundle ? 0 : OFN_OVERWRITEPROMPT);
  if (bundle)dialog.lpstrDefExt=L"cfbundle";
  if (!GetSaveFileNameW(&dialog)) return;
  try
  {
    if(bundle){
      if(!writeComponentBundle(std::filesystem::path(path),*preview))
        MessageBoxA(hwnd,"Could not save frame bundle. Select a new folder name; incomplete bundles must not be used.","Snapshot",MB_OK|MB_ICONERROR);
      return;
    }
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

void openRecording(HWND hwnd, Window &state, bool save)
{
  if (state.sensor.running()) return;
  wchar_t path[32768]{};
  if (save) std::wcsncpy(path, L"kinect-capture.k2rec", sizeof(path)/sizeof(path[0])-1);
  OPENFILENAMEW dialog{};
  dialog.lStructSize = sizeof(dialog);
  dialog.hwndOwner = hwnd;
  dialog.lpstrFilter = L"Kinect recording (*.k2rec)\0*.k2rec\0\0";
  dialog.lpstrFile = path;
  dialog.nMaxFile = static_cast<DWORD>(sizeof(path) / sizeof(path[0]));
  dialog.lpstrDefExt = L"k2rec";
  dialog.Flags = OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR |
      (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
  if (save)
  {
    if (MessageBoxA(hwnd, "Lossless compressed capture size depends on the scene. Allow up to about 18 GB/min at 30 FPS and use a fast drive.",
                    "Record Kinect", MB_OKCANCEL | MB_ICONINFORMATION) != IDOK ||
        !GetSaveFileNameW(&dialog)) return;
  }
  else if (!GetOpenFileNameW(&dialog)) return;
  leaveMeasurement(state);
  state.orbit.reset();
  if (save) state.sensor.record(selectedSerial(state), selectedBackend(state), path, state.preferences.capture);
  else state.sensor.replay(path);
}

void showCaptureSettings(HWND hwnd, Window &state)
{
  if (state.sensor.running()) return;
  constexpr UINT exposure_base = 300;
  constexpr UINT depth_base = 330;
  constexpr UINT bilateral_id = 360, edge_id = 361, reset_id = 362, reset_all_id = 363;
  HMENU menu = CreatePopupMenu();
  HMENU exposure = CreatePopupMenu();
  HMENU depth = CreatePopupMenu();
  if (!menu || !exposure || !depth)
  {
    if (menu) DestroyMenu(menu);
    if (exposure) DestroyMenu(exposure);
    if (depth) DestroyMenu(depth);
    return;
  }
  for (size_t i = 0; i < exposure_presets.size(); ++i)
    AppendMenuA(exposure, MF_STRING | (i == state.preferences.capture.exposure ? MF_CHECKED : MF_UNCHECKED),
                exposure_base + static_cast<UINT>(i), exposure_presets[i].label);
  for (size_t i = 0; i < depth_presets.size(); ++i)
    AppendMenuA(depth, MF_STRING | (i == state.preferences.capture.depth ? MF_CHECKED : MF_UNCHECKED),
                depth_base + static_cast<UINT>(i), depth_presets[i].label);
  if (!AppendMenuA(menu, MF_POPUP | MF_STRING, reinterpret_cast<UINT_PTR>(exposure), "Color exposure"))
  {
    DestroyMenu(exposure); DestroyMenu(depth); DestroyMenu(menu); return;
  }
  if (!AppendMenuA(menu, MF_POPUP | MF_STRING, reinterpret_cast<UINT_PTR>(depth), "Depth range"))
  {
    DestroyMenu(depth); DestroyMenu(menu); return;
  }
  AppendMenuA(menu, MF_STRING | (state.preferences.capture.bilateral ? MF_CHECKED : MF_UNCHECKED),
              bilateral_id, "Bilateral noise filter");
  AppendMenuA(menu, MF_STRING | (state.preferences.capture.edge_aware ? MF_CHECKED : MF_UNCHECKED),
              edge_id, "Edge-aware filter");
  AppendMenuA(menu, MF_SEPARATOR, 0, nullptr);
  AppendMenuA(menu, MF_STRING, reset_id, "Reset camera settings");
  AppendMenuA(menu, MF_STRING, reset_all_id, "Reset saved preferences...");
  RECT anchor{};
  GetWindowRect(state.settings_button, &anchor);
  const UINT choice = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY,
                                     anchor.left, anchor.bottom, 0, hwnd, nullptr);
  DestroyMenu(menu); // recursively frees submenus
  if (choice >= exposure_base && choice < exposure_base + exposure_presets.size())
    state.preferences.capture.exposure = choice - exposure_base;
  else if (choice >= depth_base && choice < depth_base + depth_presets.size())
    state.preferences.capture.depth = choice - depth_base;
  else if (choice == bilateral_id) state.preferences.capture.bilateral = !state.preferences.capture.bilateral;
  else if (choice == edge_id) state.preferences.capture.edge_aware = !state.preferences.capture.edge_aware;
  else if (choice == reset_id) state.preferences.capture = {};
  else if (choice == reset_all_id)
  {
    if (MessageBoxA(hwnd, "Restore all viewer preferences? This replaces the saved settings file if the folder is writable.",
                    "Reset preferences", MB_YESNO | MB_ICONQUESTION) != IDYES) return;
    state.preferences = {};
    state.preference_write_blocked = state.preference_path.empty();
    updateDevices(state, state.detected_serials, true);
    selectPreferredBackend(state);
    SendMessageA(state.reconnect, BM_SETCHECK, BST_CHECKED, 0);
  }
  else return;
  saveViewerPreferences(state);
}

std::string captureSummary(const CaptureSettings &settings)
{
  return std::string("Requested: ") + exposure_presets[settings.exposure].label +
      " | Depth: " + depth_presets[settings.depth].label +
      (settings.bilateral ? " | Bilateral on" : " | Bilateral off") +
      (settings.edge_aware ? " | Edge filter on" : " | Edge filter off");
}

void update(HWND hwnd, Window &state)
{
  const auto snapshot = state.sensor.snapshot();
  const bool running = state.sensor.running();
  updateDevices(state, snapshot.serials);
  std::string status = snapshot.status;
  if (running && snapshot.preview && status.rfind("Kinect ", 0) == 0)
    status += " | " + std::to_string(snapshot.preview->fps) + " complete FPS | Preview " +
        std::to_string(static_cast<unsigned>(std::min(99999.0,snapshot.preview->build_ms))) + " ms | stride " +
        std::to_string(snapshot.preview->cloud_stride) + "\r\n" +
        std::to_string(snapshot.preview->frame_sets) + " frame sets | " +
        std::to_string(snapshot.preview->invalid_frames) + " rejected/missing frames" +
        (status.find("RECORDING") != std::string::npos ? " | " + std::to_string(snapshot.preview->recorded_sets) + " saved | " + std::to_string(snapshot.preview->recorded_bytes / (1024 * 1024)) + " MiB" : "");
  if (running && snapshot.preview && status.rfind("Kinect ", 0) == 0)
  {
    const auto &h = snapshot.preview->health;
    status += "\r\nSequence gaps C/D/IR: " + std::to_string(h[0].missing) + "/" +
        std::to_string(h[1].missing) + "/" + std::to_string(h[2].missing) +
        " | Duplicates: " + std::to_string(h[0].duplicates+h[1].duplicates+h[2].duplicates) +
        " | Resets: " + std::to_string(h[0].discontinuities+h[1].discontinuities+h[2].discontinuities) +
        " | 100 ms waits: " + std::to_string(snapshot.preview->wait_polls);
  }
  if (running && snapshot.preview && status.rfind("Kinect ", 0) == 0)
  {
    const auto &p = *snapshot.preview;
    std::ostringstream report;
    report << "\r\n" << captureSummary(state.preferences.capture);
    if (std::isfinite(p.exposure) && p.exposure > 0 &&
        std::isfinite(p.gain) && p.gain > 0 && std::isfinite(p.gamma) && p.gamma > 0)
      report << std::fixed << std::setprecision(2) << "\r\nReported exposure/gain/gamma: "
             << p.exposure << "/" << p.gain << "/" << p.gamma;
    status += report.str();
  }
  else if (!running && !state.measurement) status += "\r\nNext capture: " + captureSummary(state.preferences.capture);
  if (!running && !state.measurement && !state.preference_notice.empty()) status += "\r\n" + state.preference_notice;
  const auto &playback = snapshot.playback;
  const bool transport = running && playback.count && !state.closing;
  if (transport)
  {
    status += " | " + std::string(playback.paused ? "Paused" : "Playing") +
        " | Frame " + std::to_string(playback.position()+1) + "/" + std::to_string(playback.count);
    if (playback.requested) status += " | Seeking...";
  }
  if (state.measurement) status = measurementStatus(state, running, status);
  if (state.timeline_count != playback.count)
  {
    state.timeline_count = playback.count;
    SendMessageA(state.timeline, TBM_SETRANGEMIN, FALSE, 0);
    SendMessageA(state.timeline, TBM_SETRANGEMAX, TRUE, playback.count ? playback.count-1 : 0);
  }
  if (transport && SendMessageA(state.timeline, TBM_GETPOS, 0, 0) != static_cast<LRESULT>(playback.position()))
    SendMessageA(state.timeline, TBM_SETPOS, TRUE, playback.position());
  const char *pause_label = playback.paused ? "Resume" : "Pause";
  char current_pause_label[16]{};
  GetWindowTextA(state.pause, current_pause_label, sizeof(current_pause_label));
  if (std::strcmp(current_pause_label, pause_label) != 0) SetWindowTextA(state.pause, pause_label);
  for (HWND control : {state.pause, state.previous, state.next, state.timeline})
    EnableWindow(control, transport);
  EnableWindow(state.previous, transport && playback.position() > 0);
  EnableWindow(state.next, transport && playback.position()+1 < playback.count);
  if (status != state.status_text)
  {
    state.status_text = status;
    SetWindowTextA(state.status, status.c_str());
  }
  EnableWindow(state.start, !running && !state.closing);
  EnableWindow(state.reconnect, !running && !state.closing);
  EnableWindow(state.settings_button, !running && !state.closing);
  EnableWindow(state.record, !running && !state.closing);
  EnableWindow(state.replay, !running && !state.closing);
  EnableWindow(state.stop, running && !state.closing);
  EnableWindow(state.device, !running && !state.closing);
  EnableWindow(state.backend, !running && !state.closing);
  EnableWindow(state.refresh, !running && !state.closing);
  const bool seeking = transport && playback.requested.has_value();
  EnableWindow(state.save, (state.measurement_preview || (snapshot.preview && !seeking)) && !state.closing);
  EnableWindow(state.cloud_toggle, !state.closing);
  EnableWindow(state.reset_view, (state.cloud_mode || state.measurement) && !state.closing);
  EnableWindow(state.measure_toggle, !state.closing && (state.measurement ||
      (snapshot.preview && !seeking && snapshot.preview->undistorted_depth.size() == depth_pixels)));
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
      state->record = CreateWindowA("BUTTON", "Record...", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          648, 12, 96, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(record_id)), instance, nullptr);
      state->replay = CreateWindowA("BUTTON", "Play file...", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          752, 12, 96, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(replay_id)), instance, nullptr);
      state->reconnect = CreateWindowA("BUTTON", "Auto reconnect", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX,
          654, 46, 126, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(reconnect_id)), instance, nullptr);
      state->settings_button = CreateWindowA("BUTTON", "Camera settings", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          786, 46, 130, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(settings_id)), instance, nullptr);
      state->status = CreateWindowA("STATIC", "Connect a Kinect v2, then select Start.",
          WS_CHILD | WS_VISIBLE | SS_LEFT, 12, 79, 900, 82, hwnd, nullptr, instance, nullptr);
      state->pause = CreateWindowA("BUTTON", "Pause", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          12, 165, 84, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(pause_id)), instance, nullptr);
      state->previous = CreateWindowA("BUTTON", "Prev frame", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          104, 165, 94, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(previous_id)), instance, nullptr);
      state->next = CreateWindowA("BUTTON", "Next frame", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          206, 165, 94, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(next_id)), instance, nullptr);
      state->timeline = CreateWindowA(TRACKBAR_CLASSA, "", WS_CHILD | WS_VISIBLE | WS_TABSTOP | TBS_NOTICKS,
          308, 165, 610, 28, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(timeline_id)), instance, nullptr);
      if (!state->start || !state->stop || !state->status || !state->device || !state->refresh || !state->save || !state->backend || !state->backend_label || !state->cloud_toggle || !state->reset_view || !state->measure_toggle || !state->record || !state->replay || !state->reconnect || !state->settings_button || !state->pause || !state->previous || !state->next || !state->timeline) return -1;
      for (HWND control : {state->device, state->refresh, state->start, state->stop, state->save, state->status, state->backend, state->backend_label, state->cloud_toggle, state->reset_view, state->measure_toggle, state->record, state->replay, state->reconnect, state->settings_button, state->pause, state->previous, state->next, state->timeline})
        SendMessageA(control, WM_SETFONT, reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)), TRUE);
      updateDevices(*state, {}, true);
      for (const auto &name : getCompiledPacketPipelines())
      {
        if (name == "gl" || name == "dump") continue;
        state->backends.push_back(name);
        SendMessageA(state->backend, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(name.c_str()));
      }
      selectPreferredBackend(*state);
      SendMessageA(state->reconnect, BM_SETCHECK, state->preferences.reconnect ? BST_CHECKED : BST_UNCHECKED, 0);
      EnableWindow(state->stop, FALSE);
      EnableWindow(state->save, FALSE);
      if (!SetTimer(hwnd, refresh_timer, 33, nullptr)) return -1;
      if (!state->self_test) state->sensor.refresh();
      update(hwnd, *state);
      return 0;
    }
    case WM_COMMAND:
      if (!state->closing && !state->sensor.running())
      {
        if (LOWORD(wparam) == device_id && HIWORD(wparam) == CBN_SELCHANGE)
        {
          state->preferences.serial = selectedSerial(*state);
          updateDevices(*state, state->detected_serials, true);
          saveViewerPreferences(*state);
        }
        else if (LOWORD(wparam) == backend_id && HIWORD(wparam) == CBN_SELCHANGE)
        {
          state->preferences.backend = selectedBackend(*state);
          saveViewerPreferences(*state);
        }
        else if (LOWORD(wparam) == reconnect_id && HIWORD(wparam) == BN_CLICKED)
        {
          state->preferences.reconnect = SendMessageA(state->reconnect, BM_GETCHECK, 0, 0) == BST_CHECKED;
          saveViewerPreferences(*state);
        }
      }
      if (!state->closing && LOWORD(wparam) == start_id && HIWORD(wparam) == BN_CLICKED)
      {
        leaveMeasurement(*state);
        state->orbit.reset();
        state->sensor.start(selectedSerial(*state), selectedBackend(*state),
            SendMessageA(state->reconnect, BM_GETCHECK, 0, 0) == BST_CHECKED, state->preferences.capture);
      }
      if (!state->closing && LOWORD(wparam) == pause_id && HIWORD(wparam) == BN_CLICKED) state->sensor.togglePlayback();
      if (!state->closing && (LOWORD(wparam) == previous_id || LOWORD(wparam) == next_id) && HIWORD(wparam) == BN_CLICKED)
      {
        leaveMeasurement(*state);
        state->sensor.stepPlayback(LOWORD(wparam) == next_id);
        InvalidateRect(hwnd, nullptr, FALSE);
      }
      if (!state->closing && LOWORD(wparam) == settings_id && HIWORD(wparam) == BN_CLICKED) showCaptureSettings(hwnd, *state);
      if (!state->closing && LOWORD(wparam) == record_id && HIWORD(wparam) == BN_CLICKED) openRecording(hwnd, *state, true);
      if (!state->closing && LOWORD(wparam) == replay_id && HIWORD(wparam) == BN_CLICKED) openRecording(hwnd, *state, false);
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
    case WM_HSCROLL:
      if (!state->closing && reinterpret_cast<HWND>(lparam) == state->timeline)
      {
        leaveMeasurement(*state);
        state->sensor.seekPlayback(static_cast<size_t>(SendMessageA(state->timeline, TBM_GETPOS, 0, 0)));
        update(hwnd, *state);
        InvalidateRect(hwnd, nullptr, FALSE);
        return 0;
      }
      break;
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
          (std::max)(0, int(LOWORD(lparam)) - 24), 82, TRUE);
      if (state->timeline) MoveWindow(state->timeline, 308, 165,
          (std::max)(0, int(LOWORD(lparam)) - 320), 28, TRUE);
      InvalidateRect(hwnd, nullptr, FALSE);
      return 0;
    case WM_GETMINMAXINFO:
      reinterpret_cast<MINMAXINFO*>(lparam)->ptMinTrackSize = {960, 500};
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
      HDC back = state->back_buffer.ensure(dc, width, height);
      HDC target = back ? back : dc;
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
        auto &rendered = state->rendered_cloud;
        try
        {
          if (p && (state->orbit.fitted || fitCloud(p->cloud, state->orbit)))
            renderCloudInto(p->cloud, state->orbit, rendered, state->cloud_zbuffer);
          else clearImage(rendered);
        }
        catch (...) { clearImage(rendered); }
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
      if (back)
        BitBlt(dc, 0, preview_top - 4, width, (std::max)(0, height - preview_top + 4), back, 0, preview_top - 4, SRCCOPY);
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

// End-to-end smoke test of the actual Window, worker and playback controls.
// It never opens a USB device or changes portable settings. Keep the fixture
// in a unique temporary file, and join the worker before deleting the file.
int runUiSelfTest(HWND hwnd, Window &state)
{
  struct Fixture
  {
    SensorWorker &sensor;
    wchar_t path[MAX_PATH]{};
    ~Fixture()
    {
      sensor.stop();
      sensor.join();
      if (path[0]) DeleteFileW(path);
    }
  } fixture{state.sensor};
  wchar_t directory[MAX_PATH]{};
  const DWORD length = GetTempPathW(MAX_PATH, directory);
  if (!length || length >= MAX_PATH || !GetTempFileNameW(directory, L"k2v", 0, fixture.path)) return 10;
  {
    std::ofstream out(std::filesystem::path(fixture.path), std::ios::binary | std::ios::trunc);
    recording::FrameSet frames;
    std::memset(frames.color.data, 0x40, recording::color_bytes);
    std::memset(frames.ir.data, 0, recording::depth_bytes);
    Freenect2Device::IrCameraParams ir{};
    ir.fx = ir.fy = 365.0f;
    ir.cx = 255.5f; ir.cy = 211.5f;
    Freenect2Device::ColorCameraParams color{};
    color.fx = color.fy = 1000.0f;
    color.cx = 960.0f; color.cy = 540.0f; color.shift_d = 1.0f;
    recording::Codec codec;
    uint64_t stored = 0;
    if (!recording::writeHeader(out, ir, color, recording::Version::v2)) return 11;
    for (unsigned frame = 1; frame <= 2; ++frame)
    {
      const float depth = frame * 1000.0f;
      for (size_t i = 0; i < depth_pixels; ++i)
        std::memcpy(frames.depth.data + i * sizeof(depth), &depth, sizeof(depth));
      frames.depth.sequence = frames.ir.sequence = frames.color.sequence = frame;
      if (!recording::writeCompressedSet(out, codec, 0, frames.color, frames.depth, frames.ir, stored)) return 12;
    }
    if (!recording::finish(out)) return 13;
    out.close();
    if (!out) return 13;
  }

  const auto waitFor = [&](auto predicate) {
    const auto deadline = Clock::now() + std::chrono::seconds(10);
    while (Clock::now() < deadline)
    {
      MSG message{};
      while (PeekMessageA(&message, nullptr, 0, 0, PM_REMOVE))
      {
        if (message.message == WM_QUIT) return predicate();
        TranslateMessage(&message);
        DispatchMessageA(&message);
      }
      if (predicate()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  };
  const auto atFrame = [&](size_t index, float depth) {
    const auto snapshot = state.sensor.snapshot();
    return snapshot.playback.has_frame && snapshot.playback.current == index &&
        !snapshot.playback.requested && state.preview == snapshot.preview &&
        state.preview && state.preview->raw_depth.size() == depth_pixels &&
        state.preview->raw_depth[0] == depth &&
        SendMessageA(state.timeline, TBM_GETPOS, 0, 0) == static_cast<LRESULT>(index);
  };
  const auto click = [&](HWND control, int id) {
    SendMessageA(hwnd, WM_COMMAND, MAKEWPARAM(id, BN_CLICKED), reinterpret_cast<LPARAM>(control));
  };

  if (!IsWindowEnabled(state.replay) || IsWindowEnabled(state.save) ||
      IsWindowEnabled(state.timeline)) return 14;
  state.sensor.replay(std::filesystem::path(fixture.path));
  if (!waitFor([&]{ return atFrame(1, 2000.0f); })) return 15;
  if (!IsWindowEnabled(state.previous) || IsWindowEnabled(state.next) ||
      !IsWindowEnabled(state.save) || !IsWindowEnabled(state.measure_toggle)) return 16;
  click(state.previous, previous_id);
  if (!waitFor([&]{ return atFrame(0, 1000.0f); })) return 17;
  if (!IsWindowEnabled(state.next) || IsWindowEnabled(state.previous)) return 18;
  click(state.next, next_id);
  if (!waitFor([&]{ return atFrame(1, 2000.0f); })) return 19;
  click(state.cloud_toggle, cloud_id);
  if (!state.cloud_mode) return 20;
  click(state.cloud_toggle, cloud_id);
  if (state.cloud_mode) return 21;
  click(state.measure_toggle, measure_id);
  if (!state.measurement || !state.measurement_preview) return 22;
  click(state.measure_toggle, measure_id);
  if (state.measurement || state.measurement_preview) return 23;
  SendMessageA(hwnd, WM_CLOSE, 0, 0);
  if (!waitFor([&]{ return !IsWindow(hwnd) && !state.sensor.running(); })) return 24;
  return 0;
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
    if (!convertFrame(frame, libfreenect2::Frame::Depth, image)) return 1;
    recording::Codec codec;
    std::ostringstream encoded(std::ios::binary);
    uint64_t bytes = 0;
    if (!codec.writeBlock(encoded, frame.data, recording::depth_bytes, bytes)) return 2;
    std::istringstream input(encoded.str(), std::ios::binary);
    return codec.readBlock(input, frame.data, recording::depth_bytes) ? 0 : 3;
  }
  const bool ui_self_test = command && std::strcmp(command, "--ui-self-test") == 0;
  INITCOMMONCONTROLSEX controls{sizeof(INITCOMMONCONTROLSEX), ICC_BAR_CLASSES};
  if (!InitCommonControlsEx(&controls)) return 1;
  SetProcessDPIAware();
  WNDCLASSA wc{};
  wc.lpfnWndProc = windowProc;
  wc.hInstance = instance;
  wc.lpszClassName = "KinectV2PortableViewer";
  wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
  wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
  if (!RegisterClassA(&wc)) return 1;
  Window state;
  state.self_test = ui_self_test;
  if (!ui_self_test) loadViewerPreferences(state);
  HWND hwnd = CreateWindowA(wc.lpszClassName, "Kinect v2 Viewer", WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
      CW_USEDEFAULT, CW_USEDEFAULT, 1200, 770, nullptr, nullptr, instance, &state);
  if (!hwnd) return 1;
  if (ui_self_test)
  {
    int result = 25;
    try { result = runUiSelfTest(hwnd, state); }
    catch (...) { /* return a deterministic failure instead of a crash dialog */ }
    state.sensor.stop();
    state.sensor.join();
    if (IsWindow(hwnd)) DestroyWindow(hwnd);
    return result;
  }
  ShowWindow(hwnd, show);
  UpdateWindow(hwnd);
  MSG message{};
  BOOL result;
  while ((result = GetMessageA(&message, nullptr, 0, 0)) > 0)
  {
    TranslateMessage(&message);
    DispatchMessageA(&message);
  }
  state.sensor.stop();
  state.sensor.join();
  return result == -1 ? 1 : static_cast<int>(message.wParam);
}
