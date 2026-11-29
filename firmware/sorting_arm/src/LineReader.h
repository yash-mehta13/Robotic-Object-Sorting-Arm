// =============================================================================
//  LineReader.h — assembles UART bytes into newline-terminated command lines.
// =============================================================================
#pragma once

#include "config.h"

namespace arm {

class LineReader {
 public:
  enum Result : uint8_t { kNone, kLine, kOverflow };

  // Feed one received byte. Returns kLine when a complete, non-empty line is
  // available via line(); kOverflow when a line was longer than the buffer
  // (that line is discarded). '\r', '\n' and "\r\n" all terminate a line.
  Result feed(char c) {
    if (c == '\n' || c == '\r') {
      const bool overflowed = overflow_;
      const uint8_t len = len_;
      overflow_ = false;
      len_ = 0;
      if (overflowed) return kOverflow;
      if (len == 0) return kNone;  // blank line or the '\n' of "\r\n"
      buf_[len] = '\0';
      return kLine;
    }
    if (overflow_) return kNone;
    if (len_ >= config::kLineBufferSize - 1) {
      overflow_ = true;
      return kNone;
    }
    buf_[len_++] = c;
    return kNone;
  }

  // Valid until the next call to feed(). Mutable so it can be tokenised in place.
  char* line() { return buf_; }

 private:
  char buf_[config::kLineBufferSize] = {};
  uint8_t len_ = 0;
  bool overflow_ = false;
};

}  // namespace arm
