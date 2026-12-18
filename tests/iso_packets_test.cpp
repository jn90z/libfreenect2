#include <libfreenect2/usb/iso_packets.h>
#include <memory>
#include <vector>
#include <utility>
#include <iostream>

class Recorder : public libfreenect2::DataCallback
{
public:
  unsigned char *base;
  unsigned lost = 0;
  void onDataLost() override { ++lost; }
  std::vector<std::pair<size_t, size_t>> calls;
  explicit Recorder(unsigned char *buffer) : base(buffer) {}
  void onDataReceived(unsigned char *data, size_t length) override
  {
    calls.emplace_back(static_cast<size_t>(data - base), length);
  }
};

int main()
{
  unsigned char buffer[20] = {};
  Recorder recorder(buffer);
  std::unique_ptr<libusb_transfer, decltype(&libusb_free_transfer)> transfer(
      libusb_alloc_transfer(5), &libusb_free_transfer);
  if (!transfer) return 1;
  transfer->buffer = buffer;
  transfer->length = sizeof(buffer);
  transfer->num_iso_packets = 5;
  transfer->status = LIBUSB_TRANSFER_COMPLETED;
  libusb_set_iso_packet_lengths(transfer.get(), 4);
  auto *packets = transfer->iso_packet_desc;
  packets[0].status = LIBUSB_TRANSFER_COMPLETED;
  packets[0].actual_length = 2;
  packets[1].status = LIBUSB_TRANSFER_ERROR;
  packets[1].actual_length = 0;
  packets[2].status = LIBUSB_TRANSFER_COMPLETED;
  packets[2].actual_length = 4;
  packets[3].status = LIBUSB_TRANSFER_COMPLETED;
  packets[3].actual_length = 5; // Invalid length: never deliver.
  packets[4].status = LIBUSB_TRANSFER_COMPLETED;
  packets[4].actual_length = 0; // Valid zero-length synchronization packet.
  libfreenect2::usb::dispatchIsoPackets(*transfer, &recorder);
  if (recorder.calls != std::vector<std::pair<size_t, size_t>>{{0,2},{8,4},{16,0}} || recorder.lost != 2)
    return 2;

  recorder.calls.clear();
  recorder.lost = 0;
  transfer->length = 9; // A truncated transfer must not read beyond capacity.
  libfreenect2::usb::dispatchIsoPackets(*transfer, &recorder);
  if (recorder.calls != std::vector<std::pair<size_t, size_t>>{{0,2}} || recorder.lost != 2)
    return 3;
  recorder.calls.clear();
  recorder.lost = 0;
  transfer->length = sizeof(buffer);
  transfer->status = LIBUSB_TRANSFER_TIMED_OUT;
  libfreenect2::usb::dispatchIsoPackets(*transfer, &recorder);
  if (recorder.lost != 1 || !recorder.calls.empty()) return 4;
  std::cout << "Isochronous packet bounds and offsets passed\n";
  return 0;
}
