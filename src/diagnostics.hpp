#ifndef MARCOS_DIAGNOSTICS_HPP
#define MARCOS_DIAGNOSTICS_HPP

#include <chrono>
#include <cstdint>

// Fixed-size context: no sample data, waveform dumps, or per-run log allocation.
struct diagnostic_context {
    int fd = -1;
    uint64_t connection = 0;
    uint64_t request = 0;
    unsigned packet = 0;
    unsigned type = 0;
    char peer[64] = "-";
    char command[48] = "-";
    char acquisition[65] = "-";
    uint64_t received = 0;
    uint64_t sent = 0;
    std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
};

enum class diagnostic_event {
    startup, accept, worker, allocation, receive, send, send_stalled,
    parse, request_error, request_warning, exception, writer, count
};

// Called only for faults. Bounded files and per-category rate limiting; never throws.
void log_diagnostic(diagnostic_event event, const diagnostic_context* context,
                    int error_number, const char* detail) noexcept;

#endif
