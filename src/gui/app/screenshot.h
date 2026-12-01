#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <gl.h>

#include "helpers/stb_image_write.h"

namespace pendulum::gui {
// Developer tool: renders a frame into an off-screen framebuffer, so a screenshot works even when
// the window is covered, unfocused or the screen is locked, and saves it as a PNG.
class ScreenshotTarget {
  public:
    ScreenshotTarget() = default;
    ScreenshotTarget(const ScreenshotTarget&) = delete;
    ScreenshotTarget& operator=(const ScreenshotTarget&) = delete;
    ScreenshotTarget(ScreenshotTarget&&) = delete;
    ScreenshotTarget& operator=(ScreenshotTarget&&) = delete;
    ~ScreenshotTarget() { release(); }

    // Binds the off-screen framebuffer for the next drawing, creating it for this size.
    void bind(int width_pixels, int height_pixels) {
        if (framebuffer_ == 0 || width_pixels != width_pixels_ || height_pixels != height_pixels_) {
            release();
            create(width_pixels, height_pixels);
        }
        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
    }

    // Copies the off-screen picture to the window so it is visible there too.
    void present() const {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, framebuffer_);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
        glBlitFramebuffer(0, 0, width_pixels_, height_pixels_, 0, 0, width_pixels_, height_pixels_,
                          GL_COLOR_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    // Reads the bound picture and writes it as a PNG; returns false when the file fails.
    [[nodiscard]] bool save_png(const std::string& file_path) const {
        constexpr int kChannelCount = 4;
        const std::size_t row_bytes = static_cast<std::size_t>(width_pixels_) * kChannelCount;
        std::vector<unsigned char> pixels(row_bytes * static_cast<std::size_t>(height_pixels_));
        glBindFramebuffer(GL_READ_FRAMEBUFFER, framebuffer_);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, width_pixels_, height_pixels_, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        // OpenGL rows run bottom to top; PNG rows top to bottom.
        std::vector<unsigned char> flipped(pixels.size());
        for (int row = 0; row < height_pixels_; ++row) {
            const std::size_t source_offset = static_cast<std::size_t>(height_pixels_ - 1 - row) * row_bytes;
            std::memcpy(flipped.data() + static_cast<std::size_t>(row) * row_bytes,
                        pixels.data() + source_offset, row_bytes);
        }
        return stbi_write_png(file_path.c_str(), width_pixels_, height_pixels_, kChannelCount,
                              flipped.data(), static_cast<int>(row_bytes)) != 0;
    }

  private:
    void create(int width_pixels, int height_pixels) {
        width_pixels_ = width_pixels;
        height_pixels_ = height_pixels;
        glGenFramebuffers(1, &framebuffer_);
        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
        glGenRenderbuffers(1, &color_buffer_);
        glBindRenderbuffer(GL_RENDERBUFFER, color_buffer_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, width_pixels, height_pixels);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, color_buffer_);
        glGenRenderbuffers(1, &depth_buffer_);
        glBindRenderbuffer(GL_RENDERBUFFER, depth_buffer_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width_pixels, height_pixels);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_buffer_);
    }

    void release() {
        if (framebuffer_ != 0) {
            glDeleteFramebuffers(1, &framebuffer_);
            glDeleteRenderbuffers(1, &color_buffer_);
            glDeleteRenderbuffers(1, &depth_buffer_);
        }
        framebuffer_ = 0;
        color_buffer_ = 0;
        depth_buffer_ = 0;
    }

    GLuint framebuffer_{0};
    GLuint color_buffer_{0};
    GLuint depth_buffer_{0};
    int width_pixels_{0};
    int height_pixels_{0};
};
} // namespace pendulum::gui
