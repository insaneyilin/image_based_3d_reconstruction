#include "ibmr/io/image.hpp"

#include <cstdio>

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

namespace ibmr {
namespace io {

bool LoadImage(const std::string& path, Image* out) {
  if (out == nullptr) {
    return false;
  }
  *out = Image{};
  int w = 0;
  int h = 0;
  int c = 0;
  unsigned char* pixels = stbi_load(path.c_str(), &w, &h, &c, 0);
  if (pixels == nullptr) {
    std::fprintf(stderr, "ibmr::io::LoadImage failed for '%s': %s\n",
                 path.c_str(), stbi_failure_reason());
    return false;
  }
  out->width = w;
  out->height = h;
  out->channels = c;
  const std::size_t nbytes = static_cast<std::size_t>(w) *
                             static_cast<std::size_t>(h) *
                             static_cast<std::size_t>(c);
  out->data.assign(pixels, pixels + nbytes);
  stbi_image_free(pixels);
  return true;
}

}  // namespace io
}  // namespace ibmr
