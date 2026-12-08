#include "serial.hpp"
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace {
using Clock = std::chrono::steady_clock;
int remaining_ms(Clock::time_point deadline)
{
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
    return ms > 0 ? static_cast<int>(ms) : 0;
}
}

int open_serial(const std::string& device)
{
    int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    if (fd < 0) return -1;
    termios options{};
    if (tcgetattr(fd, &options) != 0) { ::close(fd); return -1; }
    cfmakeraw(&options);
    cfsetispeed(&options, B115200);
    cfsetospeed(&options, B115200);
    options.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
    options.c_cflag |= CS8 | CLOCAL | CREAD;
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &options) != 0) { ::close(fd); return -1; }
    tcflush(fd, TCIFLUSH);
    return fd;
}

bool send_category(int fd, std::uint32_t sequence, int category)
{
    if (fd < 0 || category < 0 || category > 4) return false;
    const std::string message = "SET," + std::to_string(sequence) + "," +
                                std::to_string(category) + "\n";
    const auto deadline = Clock::now() + std::chrono::milliseconds(500);
    std::size_t sent = 0;
    while (sent < message.size()) {
        int timeout = remaining_ms(deadline);
        if (!timeout) return false;
        pollfd event{fd, POLLOUT, 0};
        int ready = poll(&event, 1, timeout);
        if (ready < 0 && errno == EINTR) continue;
        if (ready <= 0 || (event.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
        ssize_t count = ::write(fd, message.data() + sent, message.size() - sent);
        if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (count <= 0) return false;
        sent += static_cast<std::size_t>(count);
    }
    return true;
}

bool receive_ack(int fd, std::uint32_t sequence, int timeout_ms)
{
    if (fd < 0 || timeout_ms <= 0) return false;
    const std::string expected = "ACK," + std::to_string(sequence);
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    std::string line;
    while (true) {
        int timeout = remaining_ms(deadline);
        if (!timeout) return false;
        pollfd event{fd, POLLIN, 0};
        int ready = poll(&event, 1, timeout);
        if (ready < 0 && errno == EINTR) continue;
        if (ready <= 0 || (event.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
        char byte;
        ssize_t count = ::read(fd, &byte, 1);
        if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (count < 0) return false;
        if (count == 0) continue;
        if (byte == '\r') continue;
        if (byte == '\n') {
            if (line == expected) return true;
            if (line == "ERR") return false;
            line.clear(); // Ignore unrelated/stale ACK lines.
        } else {
            if (line.size() >= 128) return false;
            line += byte;
        }
    }
}

void close_serial(int fd)
{
    if (fd >= 0) ::close(fd);
}
