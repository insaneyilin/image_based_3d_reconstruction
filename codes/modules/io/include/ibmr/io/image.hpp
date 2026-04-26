#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ibmr {
namespace io {

// Simple row-major image: channels * height * width layout is not used;
// we store interleaved RGB/RGBA or single-channel gray in `data`.
struct Image {
  int width = 0;
  int height = 0;
  int channels = 0;
  std::vector<std::uint8_t> data;
};

// Loads an image as 8-bit. On failure, returns false and leaves `out` cleared.
bool LoadImage(const std::string& path, Image* out);

}  // namespace io
}  // namespace ibmr
