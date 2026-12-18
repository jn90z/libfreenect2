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

#ifndef RESPONSE_H_
#define RESPONSE_H_

#include <vector>
#include <sstream>
#include <iomanip>
#include <stdint.h>
#include <algorithm>
#include <cstddef>
#include <cstring>
#include <memory>
#include <new>
#include <type_traits>
#include <cmath>
#include <libfreenect2/config.h>
#include <libfreenect2/libfreenect2.hpp>

namespace libfreenect2
{
namespace protocol
{

// The device protocol uses little-endian 32-bit words.
inline uint32_t readUint32LE(const unsigned char *bytes)
{
  return uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
         (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
}

enum class CompletionStatus { NotCompletion, WrongSequence, Matched };
constexpr size_t completion_length = 16;
constexpr uint32_t completion_magic = 0x0A6FE000;

inline CompletionStatus classifyCompletion(const std::vector<unsigned char> &data,
                                           uint32_t sequence)
{
  if (data.size() != completion_length || readUint32LE(data.data()) != completion_magic)
    return CompletionStatus::NotCompletion;
  return readUint32LE(data.data() + 4) == sequence
      ? CompletionStatus::Matched : CompletionStatus::WrongSequence;
}

// Copy complete, trivially copyable reply records into actual C++ objects.
// The camera's float/table layout remains the existing little-endian format.
template<class T>
inline bool copyResponse(const unsigned char *data, size_t size, T &out)
{
  static_assert(std::is_trivially_copyable<T>::value, "wire response must be trivially copyable");
  if (!data || size < sizeof(T))
    return false;
  std::memcpy(&out, data, sizeof(T));
  return true;
}

class SerialNumberResponse
{
private:
  std::string serial_;
public:
  SerialNumberResponse(const std::vector<unsigned char> &data)
  {
    // Consume only complete UTF-16 code units. Sensor serials are ASCII.
    for (size_t i = 0; i + 1 < data.size(); i += 2)
    {
      if (data[i] == 0)
        break;
      serial_.push_back(static_cast<char>(data[i]));
    }
  }

  std::string toString()
  {
    return serial_;
  }
};

class FirmwareVersionResponse
{
private:
  struct FWSubsystemVersion
  {
    uint32_t maj_min;
    uint32_t revision;
    uint32_t build;
    uint32_t reserved0;

    FWSubsystemVersion()
    {
      maj_min = 0;
      revision = 0;
      build = 0;
    }
  };

  std::vector<FWSubsystemVersion> versions_;
public:
  FirmwareVersionResponse(const std::vector<unsigned char> &data)
  {
    const size_t n = (std::min)(size_t(7), data.size() / sizeof(FWSubsystemVersion));
    for (size_t i = 0; i < n; ++i)
    {
      const unsigned char *p = data.data() + i * sizeof(FWSubsystemVersion);
      FWSubsystemVersion version;
      version.maj_min = readUint32LE(p);
      version.revision = readUint32LE(p + 4);
      version.build = readUint32LE(p + 8);
      version.reserved0 = readUint32LE(p + 12);
      versions_.push_back(version);
    }
  }

  std::string toString()
  {
    std::stringstream version_string;
    // the main blob's index
    size_t i = 3;
    if (i < versions_.size())
    {
      const FWSubsystemVersion &ver = versions_[i];
      version_string << (ver.maj_min >> 16) << "." << (ver.maj_min & 0xffff) << "." << ver.revision << "." << ver.build;
    }

    return version_string.str();
  }
};

class Status0x090000Response
{
private:
  uint32_t status_;
public:
  Status0x090000Response(const std::vector<unsigned char> &data)
  {
    status_ = data.size() >= sizeof(uint32_t) ? readUint32LE(data.data()) : 0u;
  }

  uint32_t toNumber()
  {
    return status_;
  }
};

class GenericResponse
{
private:
  std::string dump_;
public:
  GenericResponse(const std::vector<unsigned char> &data)
  {
    int length = data.size();
    std::stringstream dump;
    dump << length << " bytes of raw data" << std::endl;

    int lines = length >> 4;
    if (length % 16 != 0) lines += 1;

    for (int i = 0; i < lines; i++)
    {
      dump << "0x" << std::hex << std::setfill('0') << std::setw(4) << (i*16) << ":  ";
      for (int j = 0; j < 16; j++)
      {
        if (j < length) dump << std::hex << std::setfill('0') << std::setw(2) << int(data[i*16+j]) << " ";
        else dump << "   ";
      }
      dump << "   ";
      for (int j = 0; (j < 16) && (j < length); j++)
      {
        unsigned char c = data[i*16+j];
        dump << (((c<32)||(c>128))?'.':c);
      }
      dump << std::endl;
      length -= 16;
    }

    dump_ = dump.str();
  }

  std::string toString()
  {
    return dump_;
  }
};

// probably some combination of color camera intrinsics + depth coefficient tables
LIBFREENECT2_PACK(struct RgbCameraParamsResponse
{
  // unknown, always seen as 1 so far
  uint8_t table_id;

  // color -> depth mapping parameters
  float color_f;
  float color_cx;
  float color_cy;

  float shift_d;
  float shift_m;

  float mx_x3y0; // xxx
  float mx_x0y3; // yyy
  float mx_x2y1; // xxy
  float mx_x1y2; // yyx
  float mx_x2y0; // xx
  float mx_x0y2; // yy
  float mx_x1y1; // xy
  float mx_x1y0; // x
  float mx_x0y1; // y
  float mx_x0y0; // 1

  float my_x3y0; // xxx
  float my_x0y3; // yyy
  float my_x2y1; // xxy
  float my_x1y2; // yyx
  float my_x2y0; // xx
  float my_x0y2; // yy
  float my_x1y1; // xy
  float my_x1y0; // x
  float my_x0y1; // y
  float my_x0y0; // 1

  // perhaps related to xtable/ztable in the deconvolution code.
  // data seems to be arranged into two tables of 28*23, which
  // matches the depth image aspect ratio of 512*424 very closely
  float table1[28 * 23 * 4];
  float table2[28 * 23];

  RgbCameraParamsResponse(const std::vector<unsigned char> &data)
  {
    // A short reply is never partially decoded. CommandTransaction checks
    // minimum lengths before callers use the camera parameters.
    if (!copyResponse(data.data(), data.size(), *this))
      std::memset(this, 0, sizeof(*this));
  }

  Freenect2Device::ColorCameraParams toColorCameraParams()
  {
    Freenect2Device::ColorCameraParams params;
    params.fx = color_f;
    params.fy = color_f;
    params.cx = color_cx;
    params.cy = color_cy;

    params.shift_d = shift_d;
    params.shift_m = shift_m;

    params.mx_x3y0 = mx_x3y0; // xxx
    params.mx_x0y3 = mx_x0y3; // yyy
    params.mx_x2y1 = mx_x2y1; // xxy
    params.mx_x1y2 = mx_x1y2; // yyx
    params.mx_x2y0 = mx_x2y0; // xx
    params.mx_x0y2 = mx_x0y2; // yy
    params.mx_x1y1 = mx_x1y1; // xy
    params.mx_x1y0 = mx_x1y0; // x
    params.mx_x0y1 = mx_x0y1; // y
    params.mx_x0y0 = mx_x0y0; // 1

    params.my_x3y0 = my_x3y0; // xxx
    params.my_x0y3 = my_x0y3; // yyy
    params.my_x2y1 = my_x2y1; // xxy
    params.my_x1y2 = my_x1y2; // yyx
    params.my_x2y0 = my_x2y0; // xx
    params.my_x0y2 = my_x0y2; // yy
    params.my_x1y1 = my_x1y1; // xy
    params.my_x1y0 = my_x1y0; // x
    params.my_x0y1 = my_x0y1; // y
    params.my_x0y0 = my_x0y0; // 1
    return params;
  }
});


// depth camera intrinsic & distortion parameters
LIBFREENECT2_PACK(struct DepthCameraParamsResponse
{
  // intrinsics (this is pretty certain)
  float fx;
  float fy;
  float unknown0; // assumed to be always zero
  float cx;
  float cy;

  // radial distortion (educated guess based on calibration data from Kinect SDK)
  float k1;
  float k2;
  float p1; // always seen as zero so far, so purely a guess
  float p2; // always seen as zero so far, so purely a guess
  float k3;

  float unknown1[13]; // assumed to be always zero

  DepthCameraParamsResponse(const std::vector<unsigned char> &data)
  {
    // A short reply is never partially decoded. CommandTransaction checks
    // minimum lengths before callers use the camera parameters.
    if (!copyResponse(data.data(), data.size(), *this))
      std::memset(this, 0, sizeof(*this));
  }

  Freenect2Device::IrCameraParams toIrCameraParams()
  {
    Freenect2Device::IrCameraParams params;
    params.fx = fx;
    params.fy = fy;
    params.cx = cx;
    params.cy = cy;
    params.k1 = k1;
    params.k2 = k2;
    params.k3 = k3;
    params.p1 = p1;
    params.p2 = p2;
    return params;
  }
});

// Reject malformed calibration before it is used to construct lookup tables.
inline bool validIrCalibration(const Freenect2Device::IrCameraParams &p)
{
  const float values[] = {p.fx, p.fy, p.cx, p.cy, p.k1, p.k2, p.k3, p.p1, p.p2};
  for (float value : values)
    if (!std::isfinite(value))
      return false;
  return p.fx > 0.0f && p.fy > 0.0f;
}

inline bool validColorCalibration(const Freenect2Device::ColorCameraParams &p)
{
  const float values[] = {p.fx, p.fy, p.cx, p.cy, p.shift_d, p.shift_m,
      p.mx_x3y0, p.mx_x0y3, p.mx_x2y1, p.mx_x1y2, p.mx_x2y0, p.mx_x0y2, p.mx_x1y1, p.mx_x1y0, p.mx_x0y1, p.mx_x0y0,
      p.my_x3y0, p.my_x0y3, p.my_x2y1, p.my_x1y2, p.my_x2y0, p.my_x0y2, p.my_x1y1, p.my_x1y0, p.my_x0y1, p.my_x0y0};
  for (float value : values)
    if (!std::isfinite(value))
      return false;
  return p.fx > 0.0f && p.fy > 0.0f && p.shift_d != 0.0f;
}

// "P0" coefficient tables, input to the deconvolution code
// Natural alignment matches the wire layout; verify it below.
struct P0TablesResponse
{
  uint32_t headersize;
  uint32_t unknown1;
  uint32_t unknown2;
  uint32_t tablesize;
  uint32_t unknown3;
  uint32_t unknown4;
  uint32_t unknown5;
  uint32_t unknown6;

  uint16_t unknown7;
  uint16_t p0table0[512*424]; // row[0] == row[511] == 0x2c9a
  uint16_t unknown8;

  uint16_t unknown9;
  uint16_t p0table1[512*424]; // row[0] == row[511] == 0x08ec
  uint16_t unknownA;

  uint16_t unknownB;
  uint16_t p0table2[512*424]; // row[0] == row[511] == 0x42e8
  uint16_t unknownC;

  // Additional trailing bytes on the wire are intentionally ignored here.
};
static_assert(offsetof(P0TablesResponse, p0table0) == 34, "P0 table 0 wire offset");
static_assert(offsetof(P0TablesResponse, p0table1) == 38 + 512 * 424 * 2, "P0 table 1 wire offset");
static_assert(offsetof(P0TablesResponse, p0table2) == 42 + 2 * 512 * 424 * 2, "P0 table 2 wire offset");
static_assert(sizeof(P0TablesResponse) == 44 + 3 * 512 * 424 * 2, "P0 response wire size");

inline std::unique_ptr<P0TablesResponse> decodeP0Tables(const unsigned char *data, size_t length)
{
  if (!data || length < sizeof(P0TablesResponse))
    return nullptr;
  // Heap storage avoids placing a 1.3 MB structure on the Windows stack.
  std::unique_ptr<P0TablesResponse> out(new (std::nothrow) P0TablesResponse);
  if (out)
    copyResponse(data, length, *out);
  return out;
}

// RGB camera settings reply for a single setting change.
// Equivalent of NUISENSOR_RGB_CHANGE_STREAM_SETTING_REPLY in NuiSensorLib.h
LIBFREENECT2_PACK(struct ColorSettingResponse
{
  uint32_t NumStatus;
  uint32_t CommandListStatus;
  // Result of the first command -- we only send one at a time for now.
  // Equivalent of a fixed-length array of NUISENSOR_RGB_CHANGE_STREAM_SETTING_REPLY_STATUS in NuiSensorLib.h
  uint32_t Status;
  uint32_t Data;
});

} /* namespace protocol */
} /* namespace libfreenect2 */
#endif /* RESPONSE_H_ */
