// The firmware's core on a pseudo terminal: the same API without a board.
// Prints the terminal's path on stdout and serves until killed.
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>

#include "api.h"
#include "sim_hal.h"

int main() {
  const int fd = posix_openpt(O_RDWR | O_NOCTTY);
  if (fd < 0 || grantpt(fd) != 0 || unlockpt(fd) != 0) {
    perror("pty");
    return 1;
  }
  const char* path = ptsname(fd);
  // Kept open so that the master survives clients coming and going.
  const int slave = open(path, O_RDWR | O_NOCTTY);
  termios tio{};
  tcgetattr(slave, &tio);
  cfmakeraw(&tio);
  tcsetattr(slave, TCSANOW, &tio);
  fcntl(fd, F_SETFL, O_NONBLOCK);
  printf("%s\n", path);
  fflush(stdout);

  const auto start = std::chrono::steady_clock::now();
  fixa::SimHal hal;
  auto update_time = [&] {
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - start)
                        .count();
    hal.now_ms = static_cast<uint32_t>(us / 1000);
    hal.us = static_cast<uint32_t>(us % 1000);
  };
  hal.idle = update_time;
  fixa::Engine engine(hal);
  fixa::Api api(engine, "SIM");
  api.Boot();
  fixa::LineBuffer lines;
  auto send = [&](std::string text) {
    if (text.empty()) return;
    text += "\n";
    // Like the firmware: give up on a host that does not read.
    for (size_t sent = 0; sent < text.size();) {
      const ssize_t n = write(fd, text.data() + sent, text.size() - sent);
      if (n > 0) {
        sent += n;
        continue;
      }
      pollfd p{fd, POLLOUT, 0};
      if (poll(&p, 1, 200) <= 0) return;
    }
  };
  while (true) {
    pollfd p{fd, POLLIN, 0};
    poll(&p, 1, 1);
    update_time();
    engine.Tick();
    char buffer[512];
    const ssize_t n = read(fd, buffer, sizeof buffer);
    for (ssize_t i = 0; i < n; ++i) {
      if (!lines.Feed(buffer[i])) continue;
      send(lines.overflow() ? fixa::OverflowResponse() : api.Handle(lines.line()));
      lines.Clear();
    }
    while (true) {
      const std::string note = api.NextNotification();
      if (note.empty()) break;
      send(note);
    }
  }
}
