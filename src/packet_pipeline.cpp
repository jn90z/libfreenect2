/*
 * This file is part of the OpenKinect Project. http://www.openkinect.org
 *
 * Copyright (c) 2014 individual OpenKinect contributors. See the CONTRIB file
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

/** @file packet_pipeline.cpp Packet pipeline implementation. */

#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/async_packet_processor.h>
#include <libfreenect2/data_callback.h>
#include <libfreenect2/rgb_packet_stream_parser.h>
#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/protocol/response.h>
#include <memory>

namespace libfreenect2
{

static RgbPacketProcessor *getDefaultRgbPacketProcessor()
{
#if defined(LIBFREENECT2_WITH_VT_SUPPORT)
  return new VTRgbPacketProcessor();
#elif defined(LIBFREENECT2_WITH_VAAPI_SUPPORT)
  RgbPacketProcessor *vaapi = new VaapiRgbPacketProcessor();
  if (vaapi->good())
    return vaapi;
  else
    delete vaapi;
  return new TurboJpegRgbPacketProcessor();
#elif defined(LIBFREENECT2_WITH_TEGRAJPEG_SUPPORT)
  RgbPacketProcessor *tegra = new TegraJpegRgbPacketProcessor();
  if (tegra->good())
    return tegra;
  else
    delete tegra;
  return new TurboJpegRgbPacketProcessor();
#elif defined(LIBFREENECT2_WITH_TURBOJPEG_SUPPORT)
  return new TurboJpegRgbPacketProcessor();
#else
  #error No jpeg decoder is enabled
#endif
}

class PacketPipelineComponents
{
public:
  RgbPacketStreamParser *rgb_parser_ = nullptr;
  DepthPacketStreamParser *depth_parser_ = nullptr;

  RgbPacketProcessor *rgb_processor_ = nullptr;
  BaseRgbPacketProcessor *async_rgb_processor_ = nullptr;
  DepthPacketProcessor *depth_processor_ = nullptr;
  BaseDepthPacketProcessor *async_depth_processor_ = nullptr;

  ~PacketPipelineComponents();
  void initialize(std::unique_ptr<RgbPacketProcessor> rgb, std::unique_ptr<DepthPacketProcessor> depth);
};

void PacketPipelineComponents::initialize(std::unique_ptr<RgbPacketProcessor> rgb, std::unique_ptr<DepthPacketProcessor> depth)
{
  // Take ownership before any potentially failing parser or thread allocation.
  rgb_processor_ = rgb.release();
  depth_processor_ = depth.release();
  if (!rgb_processor_ || !depth_processor_ || !rgb_processor_->good() || !depth_processor_->good())
    return;
  rgb_parser_ = new RgbPacketStreamParser();
  depth_parser_ = new DepthPacketStreamParser();

  async_rgb_processor_ = new AsyncPacketProcessor<RgbPacket>(rgb_processor_);
  async_depth_processor_ = new AsyncPacketProcessor<DepthPacket>(depth_processor_);

  rgb_parser_->setPacketProcessor(async_rgb_processor_);
  depth_parser_->setPacketProcessor(async_depth_processor_);
}

PacketPipelineComponents::~PacketPipelineComponents()
{
  // Parsers return their staging buffers while the owning processors still exist.
  delete rgb_parser_;
  delete depth_parser_;
  delete async_rgb_processor_;
  delete async_depth_processor_;
  delete rgb_processor_;
  delete depth_processor_;
}

PacketPipeline::PacketPipeline(): comp_(new PacketPipelineComponents()) {}

PacketPipeline::~PacketPipeline()
{
  delete comp_;
}

bool PacketPipeline::good() const
{
  return comp_->rgb_parser_ && comp_->depth_parser_ &&
         comp_->rgb_processor_ && comp_->depth_processor_ &&
         comp_->rgb_processor_->good() && comp_->depth_processor_->good();
}

std::vector<std::string> getCompiledPacketPipelines()
{
  std::vector<std::string> names{"cpu"};
#ifdef LIBFREENECT2_WITH_OPENGL_SUPPORT
  names.emplace_back("gl");
#endif
#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
  names.emplace_back("cl");
  names.emplace_back("clkde");
#endif
#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
  names.emplace_back("cuda");
  names.emplace_back("cudakde");
#endif
  names.emplace_back("dump");
  return names;
}

PacketPipeline *createPacketPipeline(const std::string &name, int device_id)
{
  if (name == "cpu") return new CpuPacketPipeline();
  if (name == "dump") return new DumpPacketPipeline();
#ifdef LIBFREENECT2_WITH_OPENGL_SUPPORT
  if (name == "gl") return new OpenGLPacketPipeline();
#endif
#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
  if (name == "cl") return new OpenCLPacketPipeline(device_id);
  if (name == "clkde") return new OpenCLKdePacketPipeline(device_id);
#endif
#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
  if (name == "cuda") return new CudaPacketPipeline(device_id);
  if (name == "cudakde") return new CudaKdePacketPipeline(device_id);
#endif
  (void)device_id;
  return nullptr;
}

PacketPipeline::PacketParser *PacketPipeline::getRgbPacketParser() const
{
  return comp_->rgb_parser_;
}

PacketPipeline::PacketParser *PacketPipeline::getIrPacketParser() const
{
  return comp_->depth_parser_;
}

RgbPacketProcessor *PacketPipeline::getRgbPacketProcessor() const
{
  return comp_->rgb_processor_;
}

DepthPacketProcessor *PacketPipeline::getDepthPacketProcessor() const
{
  return comp_->depth_processor_;
}

CpuPacketPipeline::CpuPacketPipeline()
{
  comp_->initialize(std::unique_ptr<RgbPacketProcessor>(getDefaultRgbPacketProcessor()), std::make_unique<CpuDepthPacketProcessor>());
}

CpuPacketPipeline::~CpuPacketPipeline() { }

#ifdef LIBFREENECT2_WITH_OPENGL_SUPPORT
OpenGLPacketPipeline::OpenGLPacketPipeline(void *parent_opengl_context, bool debug) : parent_opengl_context_(parent_opengl_context), debug_(debug)
{
  comp_->initialize(std::unique_ptr<RgbPacketProcessor>(getDefaultRgbPacketProcessor()), std::make_unique<OpenGLDepthPacketProcessor>(parent_opengl_context_, debug_));
}

OpenGLPacketPipeline::~OpenGLPacketPipeline() { }
#endif // LIBFREENECT2_WITH_OPENGL_SUPPORT


#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
OpenCLPacketPipeline::OpenCLPacketPipeline(const int deviceId) : deviceId(deviceId)
{
  comp_->initialize(std::unique_ptr<RgbPacketProcessor>(getDefaultRgbPacketProcessor()), std::make_unique<OpenCLDepthPacketProcessor>(deviceId));
}

OpenCLPacketPipeline::~OpenCLPacketPipeline() { }


OpenCLKdePacketPipeline::OpenCLKdePacketPipeline(const int deviceId) : deviceId(deviceId)
{
  comp_->initialize(std::unique_ptr<RgbPacketProcessor>(getDefaultRgbPacketProcessor()), std::make_unique<OpenCLKdeDepthPacketProcessor>(deviceId));
}

OpenCLKdePacketPipeline::~OpenCLKdePacketPipeline() { }
#endif // LIBFREENECT2_WITH_OPENCL_SUPPORT

#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
CudaPacketPipeline::CudaPacketPipeline(const int deviceId) : deviceId(deviceId)
{
  comp_->initialize(std::unique_ptr<RgbPacketProcessor>(getDefaultRgbPacketProcessor()), std::make_unique<CudaDepthPacketProcessor>(deviceId));
}

CudaKdePacketPipeline::~CudaKdePacketPipeline() { }

CudaKdePacketPipeline::CudaKdePacketPipeline(const int deviceId) : deviceId(deviceId)
{
  comp_->initialize(std::unique_ptr<RgbPacketProcessor>(getDefaultRgbPacketProcessor()), std::make_unique<CudaKdeDepthPacketProcessor>(deviceId));
}

CudaPacketPipeline::~CudaPacketPipeline() { }
#endif // LIBFREENECT2_WITH_CUDA_SUPPORT

DumpPacketPipeline::DumpPacketPipeline()
{
  comp_->initialize(std::make_unique<DumpRgbPacketProcessor>(), std::make_unique<DumpDepthPacketProcessor>());
}

DumpPacketPipeline::~DumpPacketPipeline() {}

const unsigned char* DumpPacketPipeline::getDepthP0Tables(size_t* length) {
  *length = sizeof(libfreenect2::protocol::P0TablesResponse);
  return static_cast<DumpDepthPacketProcessor*>(getDepthPacketProcessor())->getP0Tables();
}

const float* DumpPacketPipeline::getDepthXTable(size_t* length) {
  *length = DepthPacketProcessor::TABLE_SIZE;
  return static_cast<DumpDepthPacketProcessor*>(getDepthPacketProcessor())->getXTable();
}

const float* DumpPacketPipeline::getDepthZTable(size_t* length) {
  *length = DepthPacketProcessor::TABLE_SIZE;
  return static_cast<DumpDepthPacketProcessor*>(getDepthPacketProcessor())->getZTable();
}

const short* DumpPacketPipeline::getDepthLookupTable(size_t* length) {
  *length = DepthPacketProcessor::LUT_SIZE;
  return static_cast<DumpDepthPacketProcessor*>(getDepthPacketProcessor())->getLookupTable();
}

} /* namespace libfreenect2 */
