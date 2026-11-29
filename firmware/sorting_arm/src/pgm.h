// =============================================================================
//  pgm.h — keep string literals in flash on AVR, plain strings elsewhere.
// -----------------------------------------------------------------------------
//  On the ATmega328P every string literal is otherwise copied into the 2 KB of
//  SRAM at start-up. ARM_PSTR() places a literal in program memory instead;
//  the helpers below read it back. On a desktop build they collapse to the
//  ordinary C library calls, so the unit tests exercise identical code.
// =============================================================================
#pragma once

#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define ARM_PSTR(s) PSTR(s)
#else
#define ARM_PSTR(s) (s)
#endif

namespace arm {
namespace pgm {

// strcmp(ram, flash)
inline int strcmpP(const char* ram, const char* flash) {
#if defined(__AVR__)
  return strcmp_P(ram, flash);
#else
  return strcmp(ram, flash);
#endif
}

// Copy a flash string into a RAM buffer (always NUL-terminated).
inline void strcpyP(char* dst, const char* flash, size_t size) {
#if defined(__AVR__)
  strncpy_P(dst, flash, size - 1);
#else
  strncpy(dst, flash, size - 1);
#endif
  dst[size - 1] = '\0';
}

// vsnprintf with the format string in flash.
inline int vsnprintfP(char* dst, size_t size, const char* flashFmt, va_list args) {
#if defined(__AVR__)
  return vsnprintf_P(dst, size, flashFmt, args);
#else
  return vsnprintf(dst, size, flashFmt, args);
#endif
}

}  // namespace pgm
}  // namespace arm
