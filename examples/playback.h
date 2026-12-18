#pragma once
// A tiny transport state machine. The UI and decode worker share it under
// one mutex; no file I/O or rendering occurs while that mutex is held.
#include "recording.h"
#include <optional>

namespace kinect_viewer
{
namespace recording
{
struct IndexEntry
{
  std::streamoff offset;
  uint64_t delta_us;
};
enum class IndexStatus { complete, incomplete, cancelled, limit };
struct RecordingIndex
{
  std::vector<IndexEntry> entries;
  IndexStatus status = IndexStatus::incomplete;
};
constexpr size_t index_limit = 1000000;

// Called immediately after readHeader. Index record boundaries without
// inflating pixels. Checksummed v2 payloads are validated when read/seeked.
template<class Cancelled>
RecordingIndex buildIndex(std::istream &in, Version version, Cancelled cancelled,
                          size_t max_entries = index_limit)
{
  RecordingIndex index;
  max_entries = (std::min)(max_entries, index_limit);
  if (!littleEndian() || !validVersion(version)) return index;
  const auto first = in.tellg();
  if (first == std::streampos(-1)) return index;
  in.seekg(0, std::ios::end);
  const auto end = in.tellg();
  if (end == std::streampos(-1) || end < first) return index;
  in.seekg(first);
  while (in)
  {
    if (cancelled()) { index.status = IndexStatus::cancelled; return index; }
    const auto offset = in.tellg();
    if (offset == std::streampos(-1) || offset >= end) return index;
    uint8_t marker = 0;
    if (!get(in, &marker, 1)) return index;
    if (marker == 0)
    {
      if (in.tellg() == end) index.status = IndexStatus::complete;
      return index;
    }
    if (marker != 1) return index;
    if (index.entries.size() >= max_entries) { index.status = IndexStatus::limit; return index; }
    uint64_t delta = 0;
    if (!get(in, &delta, sizeof(delta))) return index;
    for (unsigned stream = 0; stream < 3; ++stream)
    {
      uint32_t metadata[3]{};
      if (!get(in, metadata, sizeof(metadata)) ||
          (stream == 0 ? metadata[0] != Frame::BGRX && metadata[0] != Frame::RGBX : metadata[0] != Frame::Float))
        return index;
      const size_t raw = stream == 0 ? color_bytes : depth_bytes;
      uint32_t stored = static_cast<uint32_t>(raw);
      if (version == Version::v2 &&
          (!get(in, &stored, sizeof(stored)) || stored < 5 || stored > ZSTD_compressBound(raw))) return index;
      const auto payload = in.tellg();
      if (payload == std::streampos(-1) || payload > end ||
          static_cast<std::streamoff>(stored) > end - payload) return index;
      in.seekg(static_cast<std::streamoff>(stored), std::ios::cur);
      if (!in) return index;
    }
    index.entries.push_back({static_cast<std::streamoff>(offset), delta});
  }
  return index;
}
inline ReadResult readIndexedSet(std::istream &in, const IndexEntry &entry, FrameSet &set,
                                 Version version, Codec &codec)
{
  in.clear();
  in.seekg(entry.offset, std::ios::beg);
  return in ? readSet(in, set, version, &codec) : ReadResult::invalid;
}
}

struct PlaybackCursor
{
  size_t count = 0;
  size_t current = 0;
  bool has_frame = false;
  bool paused = false;
  bool partial = false;
  uint64_t generation = 0;
  std::optional<size_t> requested;

  void begin(size_t frames, bool incomplete)
  {
    *this = {};
    count = frames;
    partial = incomplete;
    if (count) requested = 0;
  }
  size_t position() const { return requested.value_or(current); }
  std::optional<size_t> next() const
  {
    if (requested) return requested;
    if (!count || paused || !has_frame || current >= count-1) return std::nullopt;
    return current+1;
  }
  void seek(size_t frame)
  {
    if (!count) return;
    requested = (std::min)(frame, count-1);
    paused = true;
    ++generation;
  }
  void step(bool forward)
  {
    if (!count) return;
    const size_t p = position();
    seek(forward ? (p < count-1 ? p+1 : p) : (p ? p-1 : 0));
  }
  void toggle()
  {
    if (!count) return;
    paused = !paused;
    ++generation;
    if (!paused && !requested && has_frame && current == count-1) requested = 0;
  }
  bool publish(size_t frame, uint64_t expected_generation)
  {
    if (generation != expected_generation || frame >= count || next() != frame) return false;
    current = frame;
    requested.reset();
    has_frame = true;
    if (current == count-1) paused = true;
    return true;
  }
};
}
