#include <gtest/gtest.h>
#include <algorithm>
#include <future>
#include <unistd.h>
#include "ur_modern_driver/ur/stream.h"

TEST(URStream, WaitsForTheWholeLengthField)
{
  int fd[2];
  ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, fd));
  std::string host;
  URStream stream(host, 0);
  ASSERT_TRUE(stream.setSocketFD(fd[0]));
  const uint8_t packet[] = { 0, 0, 0, 6, 42, 17 };
  uint8_t buf[32] = { 0, 0, 0, 1 };
  size_t read = 0;
  ASSERT_EQ(1, ::write(fd[1], packet, 1));
  auto receive = std::async(std::launch::async, [&] { return stream.read(buf, sizeof(buf), read); });
  EXPECT_EQ(std::future_status::timeout, receive.wait_for(std::chrono::milliseconds(30)));
  EXPECT_EQ(5, ::write(fd[1], packet + 1, 5));
  ::close(fd[1]);
  ASSERT_TRUE(receive.get());
  EXPECT_EQ(sizeof(packet), read);
  EXPECT_TRUE(std::equal(packet, packet + sizeof(packet), buf));
}

TEST(URStream, DiscardsPartialPacketAcrossReconnect)
{
  std::string host;
  URStream stream(host, 0);
  const uint8_t packet[] = { 0, 0, 0, 6, 42, 17 };
  uint8_t buf[32] = {};
  size_t read = 0;
  for (size_t n : { 5u, 6u })
  {
    int fd[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, fd));
    ASSERT_TRUE(stream.setSocketFD(fd[0]));
    ASSERT_EQ(n, ::write(fd[1], packet, n));
    ::close(fd[1]);
    EXPECT_EQ(n == sizeof(packet), stream.read(buf, sizeof(buf), read));
    if (n < sizeof(packet))
      EXPECT_EQ(-1, stream.getSocketFD());
  }
  EXPECT_EQ(sizeof(packet), read);
  EXPECT_TRUE(std::equal(packet, packet + sizeof(packet), buf));
}

TEST(URStream, InvalidLengthDiscardsTheStreamBeforeTheNextFrame)
{
  std::string host;
  URStream stream(host, 0);
  uint8_t buf[6] = {};
  size_t read = 0;
  for (uint8_t length : { 0, 4, 7, 6 })
  {
    int fd[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, fd));
    ASSERT_TRUE(stream.setSocketFD(fd[0]));
    const uint8_t packet[] = { 0, 0, 0, length, 42, 17 };
    ASSERT_EQ(6, ::write(fd[1], packet, 6));
    ::close(fd[1]);
    EXPECT_EQ(length == sizeof(buf), stream.read(buf, sizeof(buf), read));
    if (length != sizeof(buf))
    {
      EXPECT_EQ(SocketState::Disconnected, stream.getState());
      EXPECT_EQ(-1, stream.getSocketFD());
    }
  }
}

TEST(URStream, PartialHeaderTimeoutRequiresReconnect)
{
  std::string host;
  URStream stream(host, 0);
  int fd[2];
  ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, fd));
  ASSERT_TRUE(stream.setSocketFD(fd[0]));
  const timeval timeout{ 0, 20000 };
  ASSERT_EQ(0, setsockopt(fd[0], SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)));
  uint8_t buf[6] = {};
  size_t read = 0;
  ASSERT_EQ(1, ::write(fd[1], buf, 1));
  EXPECT_FALSE(stream.read(buf, sizeof(buf), read));
  EXPECT_EQ(1u, read);
  EXPECT_EQ(SocketState::Disconnected, stream.getState());
  EXPECT_EQ(-1, stream.getSocketFD());
  ::close(fd[1]);
}
