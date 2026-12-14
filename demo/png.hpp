#pragma once
// Minimal PNG writer for screenshots: 8-bit RGB, no compression (stored deflate blocks).

#include <cstdint>
#include <span>
#include <string>

namespace demo {

/// Writes `height` rows of `width * 3` RGB bytes. With `bottom_up` the first row in `rgb` is the
/// bottom of the image (what glReadPixels returns) and rows are flipped while writing.
bool write_png(const std::string& path, int width, int height, std::span<const std::uint8_t> rgb, bool bottom_up);

}  // namespace demo
