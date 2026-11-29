// =============================================================================
//  arm_sim — run the real firmware core on a PC, no Arduino required.
// -----------------------------------------------------------------------------
//  Reads protocol commands (one per line) from stdin, feeds them to the same
//  ArmController that runs on the UNO, advances a virtual 1 ms clock and
//  prints every reply. Optionally writes a CSV trace of the commanded joint
//  angles at the 50 Hz control rate (used to plot docs/assets/sort-cycle-trajectory.png).
//
//    make -C firmware sim
//    printf 'VERBOSE ON\nSORT R\n' | firmware/build/arm_sim --trace trace.csv
//
//  Script syntax:
//    <command>      send it, then run until the arm is idle again
//    &<command>     send it and continue immediately (e.g. to STOP mid-cycle)
//    WAIT <ms>      advance the clock
//    # ...          comment
// =============================================================================
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "../sorting_arm/src/ArmController.h"

using namespace arm;

namespace {

struct SimServos : ServoDriver {
  void write(uint8_t, float) override {}
};

struct SimStore : CalibrationStore {
  uint8_t bytes[kCalibBlobSize];
  SimStore() { std::memset(bytes, 0xFF, sizeof(bytes)); }
  bool load(uint8_t* buf, size_t len) override {
    if (len > sizeof(bytes)) return false;
    std::memcpy(buf, bytes, len);
    return true;
  }
  bool save(const uint8_t* buf, size_t len) override {
    if (len > sizeof(bytes)) return false;
    std::memcpy(bytes, buf, len);
    return true;
  }
};

struct SimOutput : Output {
  uint32_t* now = nullptr;
  void writeLine(const char* line) override {
    std::printf("%8.3f s  < %s\n", *now / 1000.0, line);
  }
};

}  // namespace

int main(int argc, char** argv) {
  FILE* trace = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
      trace = std::fopen(argv[++i], "w");
      if (!trace) {
        std::perror("trace");
        return 1;
      }
    } else {
      std::fprintf(stderr, "usage: %s [--trace out.csv] < script\n", argv[0]);
      return 2;
    }
  }

  uint32_t now = 0;
  SimServos servos;
  SimStore store;
  SimOutput out;
  out.now = &now;
  ArmController ctl(servos, store, out);
  if (trace) std::fprintf(trace, "t_ms,base,shoulder,elbow,gripper,mode\n");

  auto tick = [&](uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      ++now;
      ctl.update(now);
      if (trace && now % config::kControlPeriodMs == 0) {
        const Pose& p = ctl.pose();
        std::fprintf(trace, "%u,%.3f,%.3f,%.3f,%.3f,%d\n", static_cast<unsigned>(now), p.j[0],
                     p.j[1], p.j[2], p.j[3], static_cast<int>(ctl.mode()));
      }
    }
  };

  ctl.begin(now);
  char line[256];
  while (std::fgets(line, sizeof(line), stdin)) {
    line[std::strcspn(line, "\r\n")] = '\0';
    char* cmd = line;
    while (*cmd == ' ' || *cmd == '\t') ++cmd;
    if (*cmd == '\0' || *cmd == '#') continue;

    if (std::strncmp(cmd, "WAIT ", 5) == 0) {
      tick(static_cast<uint32_t>(std::strtoul(cmd + 5, nullptr, 10)));
      continue;
    }
    const bool async = (*cmd == '&');
    if (async) ++cmd;

    std::printf("%8.3f s  > %s\n", now / 1000.0, cmd);
    char buf[config::kLineBufferSize];
    std::strncpy(buf, cmd, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    ctl.handleLine(buf, now);

    if (!async) {
      const uint32_t limit = now + 120000;
      while (ctl.mode() != ArmController::Mode::kIdle && now < limit) tick(1);
    }
  }
  // Let any asynchronous motion finish.
  const uint32_t limit = now + 120000;
  while (ctl.mode() != ArmController::Mode::kIdle && now < limit) tick(1);
  if (trace) std::fclose(trace);
  return 0;
}
