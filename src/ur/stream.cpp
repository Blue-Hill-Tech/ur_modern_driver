/*
 * Copyright 2017, 2018 Simon Rasmussen (refactor)
 *
 * Copyright 2015, 2016 Thomas Timm Andersen (original version)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <cerrno>
#include <endian.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <cstring>

#include "ur_modern_driver/log.h"
#include "ur_modern_driver/ur/stream.h"

bool URStream::write(const uint8_t* buf, size_t buf_len, size_t& written)
{
  std::lock_guard<std::mutex> lock(write_mutex_);
  return TCPSocket::write(buf, buf_len, written);
}

bool URStream::read(uint8_t* buf, size_t buf_len, size_t& total)
{
  std::lock_guard<std::mutex> lock(read_mutex_);

  // A reconnect discards any bytes left over from the previous stream.
  total = 0;
  const size_t header_size = sizeof(int32_t);
  if (buf_len < header_size)
    return false;

  const auto discard = [this]() {
    std::lock_guard<std::mutex> writer(write_mutex_);
    discardConnection();
    return false;
  };
  size_t expected = header_size;
  while (total < expected)
  {
    size_t read = 0;
    if (!TCPSocket::read(buf + total, expected - total, read))
    {
      if (getState() == SocketState::Connected && errno == EINTR)
        continue;
      // An idle receive timeout leaves framing intact. After even one
      // byte, the next read can no longer start at a frame boundary.
      if (!total && getState() == SocketState::Connected && (errno == EAGAIN || errno == EWOULDBLOCK))
        return false;
      return discard();
    }
    TCPSocket::setOptions(getSocketFD());
    total += read;
    // TCP may split even the length field across several reads.
    if (total != header_size)
      continue;

    uint32_t length;
    std::memcpy(&length, buf, sizeof(length));
    expected = be32toh(length);
    if (expected <= header_size || expected > buf_len)
    {
      LOG_ERROR("Invalid packet size %zu for buffer %zu, discarding.", expected, buf_len);
      return discard();
    }
  }
  return true;
}