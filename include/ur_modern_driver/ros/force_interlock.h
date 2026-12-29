#pragma once

#include <cstdlib>
#include <atomic>
#include <cerrno>
#include <string>
#include <set>
#include <fcntl.h>
#include <unistd.h>

namespace force_turn
{
// Each process owns its marker. Never clear another process's interrupted turn.
class Marker
{
  std::string dir_, path_;
  bool syncDir() const
  {
    int fd = open(dir_.c_str(), O_DIRECTORY | O_RDONLY);
    if (fd < 0) return false;
    bool ok = fsync(fd) == 0;
    return close(fd) == 0 && ok;
  }
public:
  static std::string home() { return std::getenv("HOME") ? std::getenv("HOME") : ""; }
  explicit Marker(const std::string& owner, const std::string& dir = home())
    : dir_(dir), path_(dir_ + "/.ur-force-" + owner + ".inhibit") {}
  bool blocked() const { return dir_.empty() || access(path_.c_str(), F_OK) == 0 || errno != ENOENT; }
  bool claim() const
  {
    if (dir_.empty()) return false;
    int fd = open(path_.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0600);
    if (fd < 0) return false;
    bool ok = fsync(fd) == 0;
    return close(fd) == 0 && ok && syncDir();
  }
  bool clear() const { return unlink(path_.c_str()) == 0 && syncDir(); }
};

// Persistent even when a restart has reverted to the disabled defaults.
inline bool restartBlocked(const std::string& dir = Marker::home())
{
  return Marker("pilot", dir).blocked() || Marker("driver", dir).blocked() || Marker("application", dir).blocked();
}

// Only the driver's single ROS callback thread arbitrates command ownership.
struct Interlock
{
  bool enabled = false;
  bool tool_changed = false;
  bool allowToolChange(const std::string& dir = Marker::home())
  {
    if (reserved || restartBlocked(dir)) return false;
    if (enabled) tool_changed = true;
    return true;
  }
  std::atomic<bool> reserved{false};
  std::set<int> hold_outputs;
  bool allowDigital(int pin, double value) const
  {
    return !blocked() || (pin >= 0 && pin < 18 && value == 0 && !hold_outputs.count(pin));
  }
  bool blocked() const
  {
    // Also cover a lost terminal reply or application failure after the driver stopped.
    return reserved || (enabled && Marker("application").blocked());
  }
};
inline Interlock& gate()
{
  static Interlock instance;
  return instance;
}
}
