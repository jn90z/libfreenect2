/*
 * This file is part of the OpenKinect Project. http://www.openkinect.org
 *
 * Copyright (c) 2011 individual OpenKinect contributors. See the CONTRIB file
 * for details.
 *
 * This code is licensed to you under the terms of the Apache License, version
 * 2.0, or, at your option, the terms of the GNU General Public License,
 * version 2.0. See the APACHE20 and GPL2 files for the text of the licenses,
 * or the following URLs:
 * http://www.apache.org/licenses/LICENSE-2.0
 * http://www.gnu.org/licenses/gpl-2.0.txt
 *
 * If you redistribute this file in source form, modified or unmodified, you
 * may:
 *   1) Leave this header intact and distribute it under the same terms,
 *      accompanying it with the APACHE20 and GPL20 files, or
 *   2) Delete the Apache 2.0 clause and accompany it with the GPL2 file, or
 *   3) Delete the GPL v2 clause and accompany it with the APACHE20 file
 * In all cases you must keep the copyright notice intact and include a copy
 * of the CONTRIB file.
 *
 * Binary distributions must follow the binary distribution requirements of
 * either License.
 */

/** @file Protonect.cpp Main application file. */

#include <iostream>
#include <cstdlib>
#include <signal.h>
#include <charconv>
#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <thread>

/// [headers]
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/registration.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/logger.h>
/// [headers]
#ifdef EXAMPLES_WITH_OPENGL_SUPPORT
#include "viewer.h"
#endif


volatile sig_atomic_t protonect_shutdown = 0;
volatile sig_atomic_t pause_requested = 0;

void sigint_handler(int)
{
  protonect_shutdown = 1;
}

// Only set a flag in the signal handler; USB operations run on the main thread.
void sigusr1_handler(int)
{
  pause_requested = 1;
}

//The following demostrates how to create a custom logger
/// [logger]
#include <fstream>
#include <cstdlib>
class MyFileLogger: public libfreenect2::Logger
{
private:
  std::ofstream logfile_;
public:
  MyFileLogger(const char *filename)
  {
    if (filename)
      logfile_.open(filename);
    level_ = Debug;
  }
  bool good()
  {
    return logfile_.is_open() && logfile_.good();
  }
  virtual void log(Level level, const std::string &message)
  {
    logfile_ << "[" << libfreenect2::Logger::level2str(level) << "] " << message << std::endl;
  }
};
/// [logger]

/// [main]
/**
 * Main application entry point.
 *
 * Accepted argumemnts:
 * - cpu Perform depth processing with the CPU.
 * - gl  Perform depth processing with OpenGL.
 * - cl  Perform depth processing with OpenCL.
 * - <number> Serial number of the device to open.
 * - -noviewer Disable viewer window.
 */
int main(int argc, char *argv[])
/// [main]
{
  std::string program_path(argv[0]);
  std::cerr << "Version: " << LIBFREENECT2_VERSION << std::endl;
  std::cerr << "Environment variables: LOGFILE=<protonect.log>" << std::endl;
  std::cerr << "Usage: " << program_path << " [-gpu=<id>] [gl | cl | clkde | cuda | cudakde | cpu] [<device serial>]" << std::endl;
  std::cerr << "        [-noviewer] [-norgb | -nodepth] [-help] [-version] [--list-pipelines]" << std::endl;
  std::cerr << "        [-frames <number of frames to process>]" << std::endl;
  std::cerr << "To pause and unpause: pkill -USR1 Protonect" << std::endl;
  size_t executable_name_idx = program_path.rfind("Protonect");

  std::string binpath = "/";

  if(executable_name_idx != std::string::npos)
  {
    binpath = program_path.substr(0, executable_name_idx);
  }

#if defined(WIN32) || defined(_WIN32) || defined(__WIN32__)
  // avoid flooing the very slow Windows console with debug messages
  libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(libfreenect2::Logger::Info));
#else
  // create a console logger with debug level (default is console logger with info level)
/// [logging]
  libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(libfreenect2::Logger::Debug));
/// [logging]
#endif
/// [file logging]
  MyFileLogger *filelogger = new MyFileLogger(getenv("LOGFILE"));
  if (filelogger->good())
    libfreenect2::setGlobalLogger(filelogger);
  else
    delete filelogger;
/// [file logging]

/// [context]
  std::unique_ptr<libfreenect2::PacketPipeline> pipeline;
/// [context]

  std::string serial = "";
  std::string pipeline_name;

  bool viewer_enabled = true;
  bool enable_rgb = true;
  bool enable_depth = true;
  int deviceId = -1;
  size_t framemax = (std::numeric_limits<size_t>::max)();

  for(int argI = 1; argI < argc; ++argI)
  {
    const std::string arg(argv[argI]);

    if(arg == "-help" || arg == "--help" || arg == "-h" || arg == "-v" || arg == "--version" || arg == "-version")
    {
      // Just let the initial lines display at the beginning of main
      return 0;
    }
    else if(arg == "--list-pipelines")
    {
      for (const auto &name : libfreenect2::getCompiledPacketPipelines())
        std::cout << name << '\n';
      return 0;
    }
    else if(arg.find("-gpu=") == 0)
    {
      if (!pipeline_name.empty())
      {
        std::cerr << "-gpu must be specified before pipeline argument" << std::endl;
        return -1;
      }
      const auto id = arg.substr(5);
      const auto parsed = std::from_chars(id.data(), id.data() + id.size(), deviceId);
      if (parsed.ec != std::errc() || parsed.ptr != id.data() + id.size() || deviceId < -1)
      {
        std::cerr << "invalid GPU device ID" << std::endl;
        return -1;
      }
    }
    else if(arg == "cpu" || arg == "gl" || arg == "cl" || arg == "clkde" ||
            arg == "cuda" || arg == "cudakde")
    {
      if (!pipeline_name.empty())
      {
        std::cerr << "select only one pipeline" << std::endl;
        return -1;
      }
      pipeline_name = arg;
      const auto compiled = libfreenect2::getCompiledPacketPipelines();
      if (std::find(compiled.begin(), compiled.end(), pipeline_name) == compiled.end())
      {
        std::cerr << "requested pipeline is not compiled: " << pipeline_name << std::endl;
        return -1;
      }
    }
    else if(arg.find_first_not_of("0123456789") == std::string::npos) //check if parameter could be a serial number
    {
      serial = arg;
    }
    else if(arg == "-noviewer" || arg == "--noviewer")
    {
      viewer_enabled = false;
    }
    else if(arg == "-norgb" || arg == "--norgb")
    {
      enable_rgb = false;
    }
    else if(arg == "-nodepth" || arg == "--nodepth")
    {
      enable_depth = false;
    }
    else if(arg == "-frames")
    {
      if (++argI >= argc)
      {
        std::cerr << "-frames requires a positive decimal count" << std::endl;
        return -1;
      }
      const std::string count(argv[argI]);
      const auto parsed = std::from_chars(count.data(), count.data() + count.size(), framemax);
      if (parsed.ec != std::errc() || parsed.ptr != count.data() + count.size() || framemax == 0)
      {
        std::cerr << "invalid frame count '" << count << "'" << std::endl;
        return -1;
      }
    }
    else
    {
      std::cout << "Unknown argument: " << arg << std::endl;
    }
  }

  if (!enable_rgb && !enable_depth)
  {
    std::cerr << "Disabling both streams is not allowed!" << std::endl;
    return -1;
  }

  // Initialize after validating every argument; never fall back silently.
  if (!pipeline_name.empty())
  {
    pipeline.reset(libfreenect2::createPacketPipeline(pipeline_name, deviceId));
    if (!pipeline || !pipeline->good())
    {
      std::cerr << "requested pipeline initialization failed: " << pipeline_name << std::endl;
      return -1;
    }
  }

  // Keep the listener alive until after the context destroys its devices.
  int types = 0;
  if (enable_rgb)
    types |= libfreenect2::Frame::Color;
  if (enable_depth)
    types |= libfreenect2::Frame::Ir | libfreenect2::Frame::Depth;
  libfreenect2::SyncMultiFrameListener listener(types);
  libfreenect2::FrameMap frames;
  libfreenect2::Freenect2 freenect2;
  libfreenect2::Freenect2Device *dev = nullptr;

/// [discovery]
  if(freenect2.enumerateDevices() == 0)
  {
    std::cout << "no device connected!" << std::endl;
    return -1;
  }

  if (serial == "")
  {
    serial = freenect2.getDefaultDeviceSerialNumber();
  }
/// [discovery]

  if(pipeline)
  {
/// [open]
    dev = freenect2.openDevice(serial, pipeline.release());
/// [open]
  }
  else
  {
    dev = freenect2.openDevice(serial);
  }

  if(dev == 0)
  {
    std::cout << "failure opening device!" << std::endl;
    return -1;
  }

  protonect_shutdown = 0;
  pause_requested = 0;

  signal(SIGINT,sigint_handler);
#ifdef SIGUSR1
  signal(SIGUSR1, sigusr1_handler);
#endif

/// [listeners]
  dev->setColorFrameListener(&listener);
  dev->setIrAndDepthFrameListener(&listener);
/// [listeners]

/// [start]
  if (!dev->startStreams(enable_rgb, enable_depth))
  {
    dev->close();
    return -1;
  }

  std::cout << "device serial: " << dev->getSerialNumber() << std::endl;
  std::cout << "device firmware: " << dev->getFirmwareVersion() << std::endl;
/// [start]

/// [registration setup]
  auto registration = std::make_unique<libfreenect2::Registration>(dev->getIrCameraParams(), dev->getColorCameraParams());
  libfreenect2::Frame undistorted(512, 424, 4), registered(512, 424, 4);
/// [registration setup]

  size_t framecount = 0;
#ifdef EXAMPLES_WITH_OPENGL_SUPPORT
  Viewer viewer;
  if (viewer_enabled && !viewer.initialize())
  {
    dev->stop();
    dev->close();
    return -1;
  }
#else
  viewer_enabled = false;
#endif

/// [loop start]
  bool paused = false;
  int exit_status = 0;
  using Clock = std::chrono::steady_clock;
  auto deadline = Clock::now() + std::chrono::seconds(10);
  while (!protonect_shutdown && framecount < framemax)
  {
    if (pause_requested)
    {
      pause_requested = 0;
/// [pause]
      if (paused ? !dev->startStreams(enable_rgb, enable_depth) : !dev->stop())
      {
        std::cerr << "Failed to change streaming state." << std::endl;
        exit_status = -1;
        break;
      }
      paused = !paused;
/// [pause]
      deadline = Clock::now() + std::chrono::seconds(10);
    }
    if (paused)
    {
#ifdef EXAMPLES_WITH_OPENGL_SUPPORT
      if (viewer_enabled && viewer.pollEvents())
        break;
#endif
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    // Poll in short intervals so shutdown and pause signals remain responsive.
    if (!listener.waitForNewFrame(frames, 100))
    {
#ifdef EXAMPLES_WITH_OPENGL_SUPPORT
      if (viewer_enabled && viewer.pollEvents())
        break;
#endif
      if (Clock::now() >= deadline && !protonect_shutdown && !pause_requested)
      {
        std::cerr << "timeout!" << std::endl;
        exit_status = -1;
        break;
      }
      continue;
    }
    deadline = Clock::now() + std::chrono::seconds(10);
    libfreenect2::Frame *rgb = frames[libfreenect2::Frame::Color];
    libfreenect2::Frame *ir = frames[libfreenect2::Frame::Ir];
    libfreenect2::Frame *depth = frames[libfreenect2::Frame::Depth];
/// [loop start]

    if (enable_rgb && enable_depth)
    {
/// [registration]
      registration->apply(rgb, depth, &undistorted, &registered);
/// [registration]
    }

    framecount++;
    if (!viewer_enabled)
    {
      if (framecount % 100 == 0)
        std::cout << "The viewer is turned off. Received " << framecount << " frames. Ctrl-C to stop." << std::endl;
      listener.release(frames);
      continue;
    }

#ifdef EXAMPLES_WITH_OPENGL_SUPPORT
    if (enable_rgb)
    {
      viewer.addFrame("RGB", rgb);
    }
    if (enable_depth)
    {
      viewer.addFrame("ir", ir);
      viewer.addFrame("depth", depth);
    }
    if (enable_rgb && enable_depth)
    {
      viewer.addFrame("registered", &registered);
    }

    if (viewer.render())
      protonect_shutdown = 1;
#endif

/// [loop end]
    listener.release(frames);
    /** libfreenect2::this_thread::sleep_for(libfreenect2::chrono::milliseconds(100)); */
  }
/// [loop end]

/// [stop]
  if (!paused && !dev->stop())
    exit_status = -1;
  if (!dev->close())
    exit_status = -1;
/// [stop]

  return exit_status;
}
