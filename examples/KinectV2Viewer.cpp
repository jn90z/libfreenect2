// Native Windows preview for Kinect v2. The USB and decoding work is confined
// to a worker thread; only the window thread owns GDI and controls.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/packet_pipeline.h>
#include "frame_view.h"
#include <array>
#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace
{
using namespace libfreenect2;
using namespace kinect_viewer;
using Clock = std::chrono::steady_clock;
constexpr int start_id = 100;
constexpr int stop_id = 101;
constexpr UINT_PTR refresh_timer = 1;

struct Preview
{
  std::array<Image, 3> images;
  unsigned fps = 0;
};

class SensorWorker
{
public:
  ~SensorWorker() { stop(); join(); }
  bool running() const { return running_.load(); }
  void stop() { stop_.store(true); }
  void join() { if (worker_.joinable()) worker_.join(); }

  void start()
  {
    if (running()) return;
    join();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_.reset();
      status_ = "Searching for Kinect v2...";
    }
    stop_ = false;
    running_ = true;
    try { worker_ = std::thread(&SensorWorker::run, this); }
    catch (...) { running_ = false; setStatus("Unable to start sensor worker."); }
  }

  std::pair<std::string, std::shared_ptr<const Preview>> snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return {status_, latest_};
  }

private:
  void setStatus(std::string status)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = std::move(status);
  }

  void run()
  {
    try { capture(); }
    catch (const std::exception &e) { setStatus(std::string("Sensor error: ") + e.what()); }
    catch (...) { setStatus("Unexpected sensor error."); }
    running_ = false;
  }

  void capture()
  {
    // The context owns devices and the pipeline; keep the listener alive
    // until the context has drained and closed its device.
    SyncMultiFrameListener listener(Frame::Color | Frame::Ir | Frame::Depth);
    Freenect2 context;
    if (context.enumerateDevices() <= 0)
    {
      setStatus("No Kinect v2 found. Check power, USB 3 and the USB driver.");
      return;
    }
    if (stop_) { setStatus("Stopped."); return; }
    const std::string serial = context.getDefaultDeviceSerialNumber();
    auto *device = context.openDevice(serial, new CpuPacketPipeline());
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
    const std::string streaming = "Kinect " + serial + " | CPU decoding";
    setStatus(streaming);
    auto last_frame = Clock::now();
    auto fps_start = last_frame;
    unsigned frame_count = 0;
    unsigned fps = 0;
    bool timed_out = false;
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
        if (found != frames.end() && found->second)
          convertFrame(*found->second, types[i], preview->images[i]);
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
};

struct Window
{
  HWND start = nullptr;
  HWND stop = nullptr;
  HWND status = nullptr;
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
  rect.top += 34;
  rect.left += 8; rect.right -= 8; rect.bottom -= 8;
  if (rect.right <= rect.left || rect.bottom <= rect.top) return;
  if (!image || image->pixels.empty())
  {
    text(dc, rect, "No frame", RGB(144, 160, 180), DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    return;
  }
  const double scale = (std::min)(double(rect.right - rect.left) / image->width,
                                 double(rect.bottom - rect.top) / image->height);
  const int width = static_cast<int>(image->width * scale);
  const int height = static_cast<int>(image->height * scale);
  BITMAPINFO info{};
  info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
  info.bmiHeader.biWidth = image->width;
  info.bmiHeader.biHeight = -image->height; // top-down image
  info.bmiHeader.biPlanes = 1;
  info.bmiHeader.biBitCount = 32;
  info.bmiHeader.biCompression = BI_RGB;
  SetStretchBltMode(dc, COLORONCOLOR);
  StretchDIBits(dc, rect.left + (rect.right - rect.left - width) / 2,
                rect.top + (rect.bottom - rect.top - height) / 2, width, height,
                0, 0, image->width, image->height, image->pixels.data(),
                &info, DIB_RGB_COLORS, SRCCOPY);
}

void update(HWND hwnd, Window &state)
{
  const auto snapshot = state.sensor.snapshot();
  const bool running = state.sensor.running();
  std::string status = snapshot.first;
  if (running && snapshot.second)
    status += " | " + std::to_string(snapshot.second->fps) + " FPS";
  if (status != state.status_text)
  {
    state.status_text = status;
    SetWindowTextA(state.status, status.c_str());
  }
  EnableWindow(state.start, !running && !state.closing);
  EnableWindow(state.stop, running && !state.closing);
  if (state.preview != snapshot.second)
  {
    state.preview = snapshot.second;
    RECT area{};
    GetClientRect(hwnd, &area);
    area.top = 64;
    InvalidateRect(hwnd, &area, FALSE);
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
      state->start = CreateWindowA("BUTTON", "Start", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          12, 12, 92, 32, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(start_id)), instance, nullptr);
      state->stop = CreateWindowA("BUTTON", "Stop", WS_CHILD | WS_VISIBLE | WS_TABSTOP,
          112, 12, 92, 32, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(stop_id)), instance, nullptr);
      state->status = CreateWindowA("STATIC", "Connect a Kinect v2, then select Start.",
          WS_CHILD | WS_VISIBLE | SS_LEFT, 218, 17, 720, 38, hwnd, nullptr, instance, nullptr);
      if (!state->start || !state->stop || !state->status) return -1;
      for (HWND control : {state->start, state->stop, state->status})
        SendMessageA(control, WM_SETFONT, reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)), TRUE);
      EnableWindow(state->stop, FALSE);
      if (!SetTimer(hwnd, refresh_timer, 33, nullptr)) return -1;
      return 0;
    }
    case WM_COMMAND:
      if (!state->closing && LOWORD(wparam) == start_id) state->sensor.start();
      if (LOWORD(wparam) == stop_id) state->sensor.stop();
      update(hwnd, *state);
      return 0;
    case WM_TIMER:
      if (wparam == refresh_timer) update(hwnd, *state);
      return 0;
    case WM_SIZE:
      if (state->status) MoveWindow(state->status, 218, 17,
          (std::max)(0, int(LOWORD(lparam)) - 230), 38, TRUE);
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
      RECT canvas{0, 60, width, height};
      FillRect(target, &canvas, background);
      DeleteObject(background);
      SelectObject(target, GetStockObject(DEFAULT_GUI_FONT));
      const LONG split = static_cast<LONG>(width * 0.58);
      const LONG middle = 60 + (height - 60) / 2;
      const auto *p = state->preview.get();
      panel(target, RECT{10, 64, split - 5, height - 10}, "Color | 1920 x 1080", p ? &p->images[0] : nullptr);
      panel(target, RECT{split + 5, 64, width - 10, middle - 5}, "Depth | 512 x 424 | 0.5-4.5 m", p ? &p->images[1] : nullptr);
      panel(target, RECT{split + 5, middle + 5, width - 10, height - 10}, "Infrared | 512 x 424", p ? &p->images[2] : nullptr);
      if (previous)
      {
        BitBlt(dc, 0, 60, width, (std::max)(0, height - 60), back, 0, 60, SRCCOPY);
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
