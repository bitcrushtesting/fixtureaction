#include "api.h"
#include "clock.h"
#include "stm32_hal.h"
#include "tusb.h"
#include "uart.h"

extern "C" void usb_serial_number(char out[25]);

namespace {

// Give up on a host that does not read.
constexpr uint32_t kSendTimeoutMs = 200;

fixa::Engine* engine = nullptr;

// The native USB port, and the virtual COM port of the ST-LINK.
enum Port { kUsb, kStLink };
fixa::LineBuffer lines[2];
Port active = kUsb;  // gets the events: the one that asked last

// The watchdog resets the board, which releases every output, if the main loop
// hangs for two seconds.
void WatchdogStart() {
  IWDG->KR = 0xCCCC;
  IWDG->KR = 0x5555;
  IWDG->PR = 3;  // 32 kHz / 32
  IWDG->RLR = 2000;
  while (IWDG->SR != 0) {
  }
  IWDG->KR = 0xAAAA;
}

void Poll() {
  IWDG->KR = 0xAAAA;
  tud_task();
  engine->Tick();
}

bool Connected(Port port) { return port == kStLink || tud_cdc_connected(); }

void Send(Port port, std::string text) {
  if (text.empty() || !Connected(port)) return;
  text += '\n';
  uint32_t progress = Millis();
  for (size_t sent = 0; sent < text.size();) {
    const char* data = text.data() + sent;
    const size_t left = text.size() - sent;
    const size_t n = port == kStLink ? UartWrite(data, left) : tud_cdc_write(data, left);
    if (port == kUsb) tud_cdc_write_flush();
    sent += n;
    if (n > 0) progress = Millis();
    Poll();
    if (!Connected(port) || Millis() - progress > kSendTimeoutMs) {
      if (port == kUsb) tud_cdc_write_clear();
      return;
    }
  }
}

int Read(Port port) {
  if (port == kStLink) return UartRead();
  return tud_cdc_available() ? tud_cdc_read_char() : -1;
}

// At most one line, so a flood of requests cannot starve the engine.
void Serve(Port port, fixa::Api& api) {
  fixa::LineBuffer& buffer = lines[port];
  for (int c; (c = Read(port)) >= 0;) {
    if (!buffer.Feed(static_cast<char>(c))) continue;
    active = port;
    std::string response =
        buffer.overflow() ? fixa::OverflowResponse() : api.Handle(buffer.line());
    buffer.Clear();
    Send(port, std::move(response));
    return;
  }
}

}  // namespace

extern "C" void USB_UCPD1_2_IRQHandler() { tusb_int_handler(0, true); }

// An unplugged cable shows up as a suspended bus.
extern "C" void tud_suspend_cb(bool) {
  if (engine != nullptr) engine->MakeSafe("usb");
}
extern "C" void tud_umount_cb() {
  if (engine != nullptr) engine->MakeSafe("usb");
}
// A new client must not inherit half a line of the previous one.
extern "C" void tud_cdc_line_state_cb(uint8_t, bool dtr, bool) {
  if (dtr) lines[kUsb].Clear();
}

int main() {
  ClockInit();
  // Static: too big for the stack, and never destroyed.
  static fixa::Stm32Hal hal;
  hal.Init();
  static fixa::Engine the_engine(hal);
  char serial[25];
  usb_serial_number(serial);
  static fixa::Api api(the_engine, serial);
  api.Boot();
  engine = &the_engine;
  UartInit();

  tusb_rhport_init_t init = {};
  init.role = TUSB_ROLE_DEVICE;
  init.speed = TUSB_SPEED_FULL;
  tusb_init(0, &init);
  NVIC_SetPriority(USB_UCPD1_2_IRQn, 2);
  WatchdogStart();

  while (true) {
    Poll();
    Serve(kUsb, api);
    Serve(kStLink, api);
    // Events wait in their queue until somebody listens.
    if (Connected(active)) Send(active, api.NextNotification());
  }
}
