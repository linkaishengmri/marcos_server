#include "diagnostics.hpp"
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <mutex>
#include <sys/stat.h>
#include <unistd.h>

namespace {
constexpr size_t file_limit = 128 * 1024;
constexpr size_t fallback_limit = 16 * 1024;
constexpr const char* event_names[] = {
    "startup", "accept", "worker", "allocation", "receive", "send", "send_stalled",
    "parse", "request_error", "request_warning", "exception", "writer"
};
struct rate_state {
    bool emitted = false;
    int error = 0;
    uint64_t suppressed = 0;
    std::chrono::steady_clock::time_point last;
};
std::mutex log_mutex;
rate_state rates[static_cast<size_t>(diagnostic_event::count)];
size_t fallback_bytes = 0;

void clean_text(char* target, size_t capacity, const char* source) {
    size_t i = 0;
    for (; source && source[i] && i + 1 < capacity; ++i) {
        unsigned char c = static_cast<unsigned char>(source[i]);
        target[i] = c < 32 || c == 127 || c == '"' ? '_' : c;
    }
    target[i] = '\0';
}

void resources(long& rss, long& vm, long& threads, long& fds, long& available) {
    char line[256];
    if (FILE* file = fopen("/proc/self/status", "r")) {
        while (fgets(line, sizeof(line), file)) {
            if (sscanf(line, "VmRSS: %ld", &rss) == 1) continue;
            if (sscanf(line, "VmSize: %ld", &vm) == 1) continue;
            sscanf(line, "Threads: %ld", &threads);
        }
        fclose(file);
    }
    if (DIR* dir = opendir("/proc/self/fd")) {
        fds = -1; // Exclude this diagnostic directory descriptor.
        while (dirent* entry = readdir(dir)) if (entry->d_name[0] != '.') ++fds;
        closedir(dir);
    }
    if (FILE* file = fopen("/proc/meminfo", "r")) {
        while (fgets(line, sizeof(line), file))
            if (sscanf(line, "MemAvailable: %ld", &available) == 1) break;
        fclose(file);
    }
}

bool append_record(const char* line, size_t length) {
    const char* path = getenv("MARCOS_ERROR_LOG");
    if (!path || !*path) path = "/tmp/marcos_server_errors.log";
    char backup[1024];
    if (snprintf(backup, sizeof(backup), "%s.1", path) >= static_cast<int>(sizeof(backup)))
        return false;
    struct stat status;
    if (stat(path, &status) == 0 && status.st_size + length > file_limit) {
        if (rename(path, backup) != 0) return false;
    }
    FILE* file = fopen(path, "a");
    if (!file) return false;
    bool ok = fwrite(line, 1, length, file) == length;
    if (fclose(file) != 0) ok = false;
    return ok;
}
}

void log_diagnostic(diagnostic_event event, const diagnostic_context* context,
                    int error_number, const char* detail) noexcept {
    const int saved_errno = errno;
    try {
        std::lock_guard<std::mutex> guard(log_mutex);
        auto now = std::chrono::steady_clock::now();
        auto& rate = rates[static_cast<size_t>(event)];
        // Include changed errno immediately, even within the suppression window.
        if (rate.emitted && rate.error == error_number && now - rate.last < std::chrono::seconds(60)) {
            ++rate.suppressed;
        } else {
            long rss = -1, vm = -1, threads = -1, fds = -1, available = -1;
            resources(rss, vm, threads, fds, available);
            char message[321], command[48], acquisition[65], error[96];
            clean_text(message, sizeof(message), detail);
            clean_text(command, sizeof(command), context ? context->command : "-");
            clean_text(acquisition, sizeof(acquisition), context ? context->acquisition : "-");
            clean_text(error, sizeof(error), error_number ? strerror(error_number) : "-");
            time_t wall = time(nullptr);
            tm utc{};
            gmtime_r(&wall, &utc);
            char timestamp[32];
            strftime(timestamp, sizeof(timestamp), "%Y-%m-%dT%H:%M:%SZ", &utc);
            auto elapsed = context ? std::chrono::duration_cast<std::chrono::milliseconds>(now - context->started).count() : 0;
            char line[1536];
            int size_written = snprintf(line, sizeof(line),
                "%s pid=%ld event=%s errno=%d(%s) conn=%llu fd=%d peer=%s request=%llu packet=%u type=%u"
                " command=%s acquisition=%s elapsed_ms=%lld rx_bytes=%llu tx_bytes=%llu"
                " rss_kib=%ld vm_kib=%ld threads=%ld fds=%ld mem_available_kib=%ld suppressed=%llu detail=\"%s\"\n",
                timestamp, static_cast<long>(getpid()), event_names[static_cast<size_t>(event)], error_number, error,
                static_cast<unsigned long long>(context ? context->connection : 0), context ? context->fd : -1,
                context ? context->peer : "-",
                static_cast<unsigned long long>(context ? context->request : 0), context ? context->packet : 0,
                context ? context->type : 0, command, acquisition, static_cast<long long>(elapsed),
                static_cast<unsigned long long>(context ? context->received : 0),
                static_cast<unsigned long long>(context ? context->sent : 0), rss, vm, threads, fds, available,
                static_cast<unsigned long long>(rate.suppressed), message);
            if (size_written > 0) {
                size_t length = static_cast<size_t>(size_written);
                if (length >= sizeof(line)) { length = sizeof(line) - 1; line[length - 1] = '\n'; }
                if (!append_record(line, length) && fallback_bytes + length <= fallback_limit) {
                    // An unwritable/full filesystem must not recursively generate logs.
                    fwrite(line, 1, length, stderr);
                    fflush(stderr);
                    fallback_bytes += length;
                }
            }
            rate.emitted = true;
            rate.error = error_number;
            rate.last = now;
            rate.suppressed = 0;
        }
    } catch (...) {
        // Logging must not turn a recoverable failure into a process exit.
    }
    errno = saved_errno;
}
