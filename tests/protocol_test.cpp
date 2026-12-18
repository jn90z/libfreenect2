#include <libfreenect2/protocol/command_transaction.h>
#include <limits>
#include <iostream>
#include <cstring>

using namespace libfreenect2::protocol;

static void put32(std::vector<unsigned char> &bytes, size_t offset, uint32_t value)
{
  for (unsigned i = 0; i < 4; ++i)
    bytes[offset + i] = static_cast<unsigned char>(value >> (8 * i));
}

static std::vector<unsigned char> completion(uint32_t sequence)
{
  std::vector<unsigned char> bytes(completion_length);
  put32(bytes, 0, completion_magic);
  put32(bytes, 4, sequence);
  return bytes;
}

enum class Fault { None, WrongSequence, Short, Negative, TooLong, Error, Premature };
static Fault fault;
static unsigned reads;

static int LIBUSB_CALL fakeTransfer(libusb_device_handle*, unsigned char endpoint,
    unsigned char *data, int length, int *transferred, unsigned int)
{
  if (endpoint == 0x02)
  {
    *transferred = length;
    return LIBUSB_SUCCESS;
  }
  ++reads;
  if (reads == 1)
  {
    if (fault == Fault::Negative) { *transferred = -1; return LIBUSB_SUCCESS; }
    if (fault == Fault::TooLong) { *transferred = length + 1; return LIBUSB_SUCCESS; }
    if (fault == Fault::Error) { *transferred = 0; return LIBUSB_ERROR_IO; }
    if (fault == Fault::Short) { *transferred = 2; return LIBUSB_SUCCESS; }
    if (fault == Fault::Premature)
    {
      auto bytes = completion(99);
      if (length < static_cast<int>(bytes.size())) return LIBUSB_ERROR_OVERFLOW;
      std::memcpy(data, bytes.data(), bytes.size());
      *transferred = static_cast<int>(bytes.size());
      return LIBUSB_SUCCESS;
    }
    std::memset(data, 0, length);
    *transferred = length;
    return LIBUSB_SUCCESS;
  }
  auto bytes = completion(fault == Fault::WrongSequence ? 99 : 42);
  if (length < static_cast<int>(bytes.size())) return LIBUSB_ERROR_OVERFLOW;
  std::memcpy(data, bytes.data(), bytes.size());
  *transferred = static_cast<int>(bytes.size());
  return LIBUSB_SUCCESS;
}

int main()
{
  // No real libusb handle is dereferenced by the injected transport.
  int handle_storage = 0;
  CommandTransaction transaction(reinterpret_cast<libusb_device_handle*>(&handle_storage),
                                 0x81, 0x02, &fakeTransfer);
  CommandTransaction::Result result;
  ReadStatus0x090000Command status(42);
  for (Fault f : {Fault::None, Fault::WrongSequence, Fault::Short, Fault::Negative,
                  Fault::TooLong, Fault::Error})
  {
    fault = f;
    reads = 0;
    result.assign(16, 0xaa);
    const bool success = transaction.execute(status, result);
    if (success != (f == Fault::None) ||
        (success ? result.size() != 4 : !result.empty()))
      return 1;
  }
  fault = Fault::Premature;
  reads = 0;
  ReadData0x26Command longer(42);
  if (transaction.execute(longer, result) || !result.empty()) return 2;
  if (classifyCompletion(completion(42), 42) != CompletionStatus::Matched ||
      classifyCompletion(completion(99), 42) != CompletionStatus::WrongSequence ||
      classifyCompletion({}, 42) != CompletionStatus::NotCompletion) return 3;

  if (SerialNumberResponse({'1', 0, '2', 0, '3'}).toString() != "12" ||
      !FirmwareVersionResponse(std::vector<unsigned char>{}).toString().empty() ||
      Status0x090000Response({1, 2, 3}).toNumber() != 0) return 4;
  std::vector<unsigned char> firmware(64);
  put32(firmware, 48, 0x00020003);
  put32(firmware, 52, 4);
  put32(firmware, 56, 5);
  if (FirmwareVersionResponse(firmware).toString() != "2.3.4.5") return 5;
  if (validIrCalibration(DepthCameraParamsResponse(std::vector<unsigned char>{}).toIrCameraParams()) ||
      validColorCalibration(RgbCameraParamsResponse(std::vector<unsigned char>{}).toColorCameraParams())) return 6;
  libfreenect2::Freenect2Device::IrCameraParams ir{};
  ir.fx = ir.fy = 365;
  if (!validIrCalibration(ir)) return 7;
  ir.k1 = std::numeric_limits<float>::quiet_NaN();
  if (validIrCalibration(ir)) return 8;

  // Intentionally unaligned wire buffer; the decoded coefficient arrays
  // must be naturally aligned and contain the same raw coefficient words.
  std::vector<unsigned char> wire(sizeof(P0TablesResponse) + 1);
  const size_t offset = 1 + offsetof(P0TablesResponse, p0table1);
  wire[offset] = 0x34;
  wire[offset + 1] = 0x12;
  if (decodeP0Tables(wire.data() + 1, sizeof(P0TablesResponse) - 1) ||
      decodeP0Tables(nullptr, sizeof(P0TablesResponse))) return 9;
  auto decoded = decodeP0Tables(wire.data() + 1, wire.size() - 1);
  if (!decoded || decoded->p0table1[0] != 0x1234 ||
      reinterpret_cast<uintptr_t>(&decoded->p0table1[0]) % alignof(uint16_t)) return 10;
  std::cout << "Command transaction and calibration responses passed\n";
  return 0;
}
