#pragma once
#include <cstdint>
#include <string>

int open_serial(const std::string& device);
bool send_category(int fd, std::uint32_t sequence, int category);
// Wait for matching ACK; false on timeout, ERR or I/O error.
bool receive_ack(int fd, std::uint32_t sequence, int timeout_ms = 300);
void close_serial(int fd);
