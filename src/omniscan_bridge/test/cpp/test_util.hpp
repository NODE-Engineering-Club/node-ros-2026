// Helpers shared by the C++ tests.

#pragma once

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "omniscan_bridge/core/ping_protocol.hpp"

namespace omniscan_bridge::test
{

inline pp::Bytes from_hex(const std::string & hex)
{
  pp::Bytes out;
  for (std::size_t i = 0; i + 1 < hex.size(); i += 2) {
    out.push_back(static_cast<std::uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
  }
  return out;
}

/// The payload of an encoded frame: everything between header and checksum.
inline pp::Bytes payload_of(const pp::Bytes & frame)
{
  return pp::Bytes(
    frame.begin() + static_cast<std::ptrdiff_t>(pp::HEADER_SIZE),
    frame.end() - static_cast<std::ptrdiff_t>(pp::CHECKSUM_SIZE));
}

inline pp::Bytes concat(std::initializer_list<pp::Bytes> parts)
{
  pp::Bytes out;
  for (const auto & p : parts) {
    out.insert(out.end(), p.begin(), p.end());
  }
  return out;
}

/// A fresh directory under the system temp dir, removed when it goes out of
/// scope — pytest's `tmp_path`.
class TempDir
{
public:
  TempDir()
  {
    static std::atomic<unsigned> counter{0};
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
      ("omniscan_test_" + std::to_string(stamp) + "_" + std::to_string(counter++));
    std::filesystem::create_directories(path_);
  }
  ~TempDir()
  {
    std::error_code ec;
    std::filesystem::remove_all(path_, ec);
  }
  TempDir(const TempDir &) = delete;
  TempDir & operator=(const TempDir &) = delete;

  std::string write(const std::string & name, const std::string & text) const
  {
    const auto p = path_ / name;
    std::ofstream(p, std::ios::binary) << text;
    return p.string();
  }
  std::string path(const std::string & name) const {return (path_ / name).string();}

private:
  std::filesystem::path path_;
};

}  // namespace omniscan_bridge::test
