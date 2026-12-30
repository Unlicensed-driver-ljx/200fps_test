#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "capture_only.h"
#include "Camera/xdma.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cstdlib>
#include <cstdint>
#include <limits>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <dirent.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <QApplication>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QTimer>

namespace {
constexpr uint32_t FRAME_BYTES = 512u * 512u * 2u;
struct Record {
    uint64_t time_ns;
    uint16_t counter;
    uint16_t delta;
};
struct Options {
    uint64_t frames = 0;
    unsigned timeout_seconds = 0;
    bool explicit_timeout = false;
    std::string csv;
};

std::atomic<bool> active{false};
std::atomic<bool> stop_requested{false};
std::atomic<bool> target_reached{false};
std::atomic<bool> timed_out{false};
std::atomic<bool> cleanup_started{false};
std::atomic<bool> finished{false};
std::atomic<uint64_t> record_count{0};
std::atomic<uint64_t> seen_frames{0};
std::atomic<uint64_t> waiting_for_counter{0};
std::atomic<uint64_t> plus_one{0};
std::atomic<uint64_t> skipped{0};
std::atomic<uint64_t> backwards{0};
std::atomic<uint64_t> repeated{0};
std::atomic<uint64_t> malformed{0};
std::atomic<uint64_t> clock_errors{0};
std::atomic<uint32_t> counter_offset{0};
std::atomic<bool> counter_ready{false};
volatile sig_atomic_t received_signal = 0;
std::mutex monitor_mutex;
std::condition_variable monitor_wakeup;

// 预览只给人看，不参与序号统计。取帧线程大约 30 毫秒拷一帧过来，
// 主线程再画到窗口。读板卡的 CPU6 不参与画图。
std::atomic<int> preview_on{0};
std::mutex preview_mutex;
uint8_t preview_frame[FRAME_BYTES];
std::atomic<uint64_t> preview_seq{0};
int64_t preview_last_ns = 0;

int64_t mono_ns()
{
    timespec ts {};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

// 调用者：qtracker_capture_only_frame，也就是原来的取帧线程。只这一条线程写预览缓冲。
// 拿不到锁就放弃这一张画面，下一帧再试。取帧线程不能在这里等：窗口线程是普通优先级，
// 它占着锁又被 CPU6/7 上的采集线程挤开时，取帧会停十几毫秒，4 帧队列就满。
void preview_publish(const uint8_t *data)
{
    if (!preview_on.load(std::memory_order_relaxed)) return;
    const int64_t now = mono_ns();
    if (preview_last_ns != 0 && now - preview_last_ns < 33000000LL) return;
    std::unique_lock<std::mutex> guard(preview_mutex, std::try_to_lock);
    if (!guard.owns_lock()) return;
    preview_last_ns = now;
    std::memcpy(preview_frame, data, FRAME_BYTES);
    preview_seq.fetch_add(1, std::memory_order_release);
}

// 窗口线程保持普通优先级，但离开 CPU4、CPU6、CPU7。这三颗核上有 FIFO 99 的取帧、采集和拷贝。
void pin_preview_thread()
{
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(0, &set);
    CPU_SET(1, &set);
    CPU_SET(2, &set);
    CPU_SET(3, &set);
    CPU_SET(5, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) {
        std::fprintf(stderr, "[CAPTURE-ONLY] 预览线程没能离开 CPU4/6/7: %s\n", std::strerror(errno));
    }
}

// 调用者：主线程的窗口定时器。把 16 位图收成能看的 8 位灰度。
QImage preview_image()
{
    static uint8_t local[FRAME_BYTES];
    {
        std::lock_guard<std::mutex> guard(preview_mutex);
        std::memcpy(local, preview_frame, FRAME_BYTES);
    }
    const auto *src = reinterpret_cast<const uint16_t *>(local);
    constexpr int pixels = 512 * 512;
    // 左上角常有一个很亮的标记。用它当最大亮度会把其余画面压成全黑，
    // 所以按抽样的 2% 和 98% 来拉伸。
    uint16_t sample[8192];
    int n = 0;
    for (int i = 0; i < pixels && n < 8192; i += 32) sample[n++] = src[i];
    std::sort(sample, sample + n);
    uint16_t lo = sample[n / 50];
    uint16_t hi = sample[n - 1 - n / 50];
    if (hi <= lo + 32) {
        const uint16_t mid = sample[n / 2];
        lo = mid > 128 ? static_cast<uint16_t>(mid - 128) : 0;
        hi = static_cast<uint16_t>(lo + 256);
    }
    static bool logged = false;
    if (!logged) {
        logged = true;
        std::printf("[CAPTURE-ONLY] 预览拉伸 %u..%u 中心像素=%u\n",
                    static_cast<unsigned>(lo), static_cast<unsigned>(hi),
                    static_cast<unsigned>(src[256 * 512 + 256]));
        std::fflush(stdout);
    }
    const uint32_t span = static_cast<uint32_t>(hi - lo);
    QImage image(512, 512, QImage::Format_Grayscale8);
    const int stride = image.bytesPerLine();
    uint8_t *dst = image.bits();
    for (int y = 0; y < 512; ++y) {
        uint8_t *row = dst + y * stride;
        const uint16_t *pix = src + y * 512;
        for (int x = 0; x < 512; ++x) {
            const uint32_t v = pix[x];
            row[x] = static_cast<uint8_t>(v <= lo ? 0u : v >= hi ? 255u : (v - lo) * 255u / span);
        }
    }
    return image;
}

// Immutable after active.store(true, release), except the following hook-owned
// previous-value state. Only the one production consumer executes the hook.
Record *records = nullptr;
uint64_t requested_frames = 0;
bool hook_have_previous = false;
uint16_t hook_previous = 0;

void on_signal(int sig) { received_signal = sig; }

bool number(const char *s, uint64_t *out)
{
    if (!s || !*s) return false;
    uint64_t n = 0;
    for (const unsigned char *p = reinterpret_cast<const unsigned char *>(s); *p; ++p) {
        if (*p < '0' || *p > '9') return false;
        const unsigned digit = *p - '0';
        if (n > (std::numeric_limits<uint64_t>::max() - digit) / 10u) return false;
        n = n * 10u + digit;
    }
    *out = n;
    return true;
}

bool parse(int argc, char **argv, Options *options)
{
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--capture-only") == 0) continue;
        if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            if (!number(argv[++i], &options->frames)) return false;
        } else if (std::strcmp(argv[i], "--timeout") == 0 && i + 1 < argc) {
            uint64_t value = 0;
            if (!number(argv[++i], &value) || value > 86400u) return false;
            options->timeout_seconds = static_cast<unsigned>(value);
            options->explicit_timeout = true;
        } else if (std::strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            options->csv = argv[++i];
            if (options->csv.empty()) return false;
        } else {
            std::fprintf(stderr, "[CAPTURE-ONLY] unknown or incomplete option: %s\n", argv[i]);
            return false;
        }
    }
    if (options->frames && !options->explicit_timeout) options->timeout_seconds = 90;
    if (options->frames && options->timeout_seconds == 0) return false;
    // Continuous mode deliberately has bounded memory and counters only.
    if (!options->frames && !options->csv.empty()) return false;
    return options->frames <= 1000000u
        && options->frames <= std::numeric_limits<size_t>::max() / sizeof(Record);
}

bool other_xdma_client()
{
    DIR *procs = opendir("/proc");
    if (!procs) {
        std::fprintf(stderr, "[CAPTURE-ONLY] cannot inspect /proc: %s\n", std::strerror(errno));
        return true;
    }
    bool found = false;
    unsigned inaccessible = 0;
    dirent *ent;
    while ((ent = readdir(procs)) != nullptr) {
        if (ent->d_name[0] < '0' || ent->d_name[0] > '9') continue;
        const long pid = std::strtol(ent->d_name, nullptr, 10);
        if (pid == static_cast<long>(getpid())) continue;
        char directory[96];
        std::snprintf(directory, sizeof(directory), "/proc/%ld/fd", pid);
        DIR *fds = opendir(directory);
        if (!fds) {
            if (errno == EACCES || errno == EPERM) ++inaccessible;
            continue; // Processes may also exit while /proc is being scanned.
        }
        dirent *fdent;
        while ((fdent = readdir(fds)) != nullptr) {
            if (fdent->d_name[0] == '.') continue;
            char link_path[384], target[512];
            std::snprintf(link_path, sizeof(link_path), "%s/%s", directory, fdent->d_name);
            const ssize_t n = readlink(link_path, target, sizeof(target) - 1);
            if (n < 0) {
                if (errno == EACCES || errno == EPERM) ++inaccessible;
                continue;
            }
            target[n] = 0;
            if (std::strncmp(target, "/dev/xdma0_", 11) == 0) {
                std::fprintf(stderr, "[CAPTURE-ONLY] competing client pid=%ld fd=%s device=%s\n",
                             pid, fdent->d_name, target);
                found = true;
                break;
            }
        }
        closedir(fds);
    }
    closedir(procs);
    if (inaccessible) {
        std::fprintf(stderr, "[CAPTURE-ONLY] incomplete competing-client check: %u inaccessible /proc entries; run with sufficient permissions\n",
                     inaccessible);
        found = true;
    }
    return found;
}

int open_exclusive_csv(Options *options)
{
    if (!options->frames) return -1;
    if (options->csv.empty()) {
        char directory[] = "/tmp/qtracker-capture-XXXXXX";
        char *created = mkdtemp(directory);
        if (!created) return -1;
        options->csv = std::string(created) + "/frames.csv";
    }
    return open(options->csv.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
}

bool write_csv(int fd, uint64_t n)
{
    FILE *file = fdopen(fd, "w");
    if (!file) {
        close(fd);
        return false;
    }
    bool okay = std::fprintf(file,
        "record_index,consumer_monotonic_ns,dt_ms,counter16,delta_mod65536\n") >= 0;
    for (uint64_t i = 0; i < n && okay; ++i) {
        const double dt = i ? (records[i].time_ns - records[i - 1].time_ns) / 1e6 : 0.0;
        okay = std::fprintf(file, "%llu,%llu,%.6f,%u,%u\n",
            static_cast<unsigned long long>(i),
            static_cast<unsigned long long>(records[i].time_ns), dt,
            static_cast<unsigned>(records[i].counter), static_cast<unsigned>(records[i].delta)) >= 0;
    }
    if (std::ferror(file)) okay = false;
    if (std::fclose(file) != 0) okay = false;
    return okay;
}

void print_progress()
{
    std::printf("[CAPTURE-ONLY] progress records=%llu seen=%llu counter_ready=%d plus_one=%llu "
                "forward_missing=%llu duplicates=%llu backwards=%llu malformed=%llu fifo_drop=%u dma_fail=%u dma_us_peak=%u reg=%d copy_us_peak=%u\n",
        static_cast<unsigned long long>(record_count.load()),
        static_cast<unsigned long long>(seen_frames.load()), counter_ready.load() ? 1 : 0,
        static_cast<unsigned long long>(plus_one.load()), static_cast<unsigned long long>(skipped.load()),
        static_cast<unsigned long long>(repeated.load()), static_cast<unsigned long long>(backwards.load()),
        static_cast<unsigned long long>(malformed.load()), xdma_cl_fifo_drop_total(),
        xdma_cl_dma_fail_total(), xdma_cl_dma_us_peak(), xdma_cl_reg_on(),
        xdma_cl_reg_copy_us_peak());
}
} // namespace

bool qtracker_capture_only_active()
{
    return active.load(std::memory_order_acquire);
}

void qtracker_capture_only_frame(const uint8_t *data, uint32_t bytes)
{
    if (!active.load(std::memory_order_acquire)) return;
    seen_frames.fetch_add(1, std::memory_order_relaxed);
    const uint64_t index = record_count.load(std::memory_order_relaxed);
    if (requested_frames && index >= requested_frames) return;
    if (!data || bytes != FRAME_BYTES) {
        malformed.fetch_add(1, std::memory_order_relaxed);
        stop_requested.store(true, std::memory_order_release);
        monitor_wakeup.notify_one();
        return;
    }
    preview_publish(data);
    if (!counter_ready.load(std::memory_order_relaxed)) {
        uint32_t offset = 0;
        const int ready = xdma_cl_counter_location(&offset);
        if (ready == 0) {
            waiting_for_counter.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        if (ready != 1 || offset > bytes - 2u) {
            malformed.fetch_add(1, std::memory_order_relaxed);
            stop_requested.store(true, std::memory_order_release);
            monitor_wakeup.notify_one();
            return;
        }
        counter_offset.store(offset, std::memory_order_relaxed);
        counter_ready.store(true, std::memory_order_release);
    }
    uint16_t value = 0;
    std::memcpy(&value, data + counter_offset.load(std::memory_order_relaxed), sizeof(value));
    const uint16_t delta = hook_have_previous ? static_cast<uint16_t>(value - hook_previous) : 0;
    if (hook_have_previous) {
        if (delta == 1) plus_one.fetch_add(1, std::memory_order_relaxed);
        else if (delta == 0) repeated.fetch_add(1, std::memory_order_relaxed);
        else if (delta < 0x8000u) skipped.fetch_add(delta - 1u, std::memory_order_relaxed);
        else backwards.fetch_add(1, std::memory_order_relaxed);
    }
    hook_previous = value;
    hook_have_previous = true;
    if (requested_frames) {
        timespec ts {};
        if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
            clock_errors.fetch_add(1, std::memory_order_relaxed);
            stop_requested.store(true, std::memory_order_release);
            monitor_wakeup.notify_one();
            return;
        }
        records[index].time_ns = static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
        records[index].counter = value;
        records[index].delta = delta;
    }
    record_count.store(index + 1, std::memory_order_release);
    if (requested_frames && index + 1 == requested_frames) {
        target_reached.store(true, std::memory_order_release);
        stop_requested.store(true, std::memory_order_release);
        monitor_wakeup.notify_one();
    }
}

int qtracker_capture_only_main(int argc, char **argv)
{
    Options options;
    if (!parse(argc, argv, &options)) {
        std::fprintf(stderr, "Usage: cl_preview [--frames N] [--timeout SECONDS] [--csv NEW_PATH]\n"
            "N=0: continuous counters until SIGINT/SIGTERM; no CSV. N=1..1000000: save all N audit records; default timeout 90 s.\n"
            "Timeout is 0..86400; finite runs require a positive timeout. Existing CSV files are refused.\n");
        return 2;
    }
    setvbuf(stdout, nullptr, _IOLBF, 0);
    setvbuf(stderr, nullptr, _IOLBF, 0);
    int policy = -1;
    sched_param param {};
    int rc = pthread_getschedparam(pthread_self(), &policy, &param);
    if (rc == 0 && (policy != SCHED_OTHER || param.sched_priority != 0)) {
        sched_param ordinary {};
        rc = pthread_setschedparam(pthread_self(), SCHED_OTHER, &ordinary);
        if (rc == 0) rc = pthread_getschedparam(pthread_self(), &policy, &param);
    }
    if (rc != 0 || policy != SCHED_OTHER || param.sched_priority != 0) {
        std::fprintf(stderr, "[CAPTURE-ONLY] main must use SCHED_OTHER/0 rc=%d(%s) policy=%d priority=%d\n",
                     rc, rc == 0 ? "unexpected actual policy" : std::strerror(rc), policy, param.sched_priority);
        return 3;
    }
    const int lock_fd = open("/tmp/g4040-cl-capture.lock", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0666);
    if (lock_fd < 0) {
        std::fprintf(stderr, "[CAPTURE-ONLY] cannot open device lock: %s\n", std::strerror(errno));
        return 3;
    }
    // The lock file contains no data; permit cooperating invocations by other users.
    struct stat lock_stat {};
    if (fstat(lock_fd, &lock_stat) != 0 || !S_ISREG(lock_stat.st_mode)
        || ((lock_stat.st_mode & 0666) != 0666 && fchmod(lock_fd, 0666) != 0)
        || flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
        std::fprintf(stderr, "[CAPTURE-ONLY] device lock unavailable or another capture owns it: %s\n", std::strerror(errno));
        close(lock_fd);
        return 3;
    }
    if (other_xdma_client()) {
        close(lock_fd);
        return 3;
    }
    const int csv_fd = open_exclusive_csv(&options);
    if (options.frames && csv_fd < 0) {
        std::fprintf(stderr, "[CAPTURE-ONLY] cannot exclusively create CSV %s: %s\n",
                     options.csv.c_str(), std::strerror(errno));
        close(lock_fd);
        return 4;
    }
    requested_frames = options.frames;
    if (options.frames) {
        records = new (std::nothrow) Record[static_cast<size_t>(options.frames)];
        if (!records) {
            std::fprintf(stderr, "[CAPTURE-ONLY] cannot allocate %llu audit records\n",
                         static_cast<unsigned long long>(options.frames));
            close(csv_fd);
            close(lock_fd);
            return 4;
        }
        // Prefault the entire bounded audit array before any capture worker starts.
        std::memset(records, 0, static_cast<size_t>(options.frames) * sizeof(Record));
    }
    if (setenv("QTRACKER_SDI", "0", 1) != 0 || unsetenv("QTRACKER_SAVE_FRAMES") != 0) {
        std::fprintf(stderr, "[CAPTURE-ONLY] cannot set capture-only environment: %s\n", std::strerror(errno));
        delete[] records;
        records = nullptr;
        if (csv_fd >= 0) close(csv_fd);
        close(lock_fd);
        return 4;
    }
    struct sigaction sa {}, old_int {}, old_term {};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    if (sigaction(SIGINT, &sa, &old_int) != 0 || sigaction(SIGTERM, &sa, &old_term) != 0) {
        std::fprintf(stderr, "[CAPTURE-ONLY] cannot install signal handlers: %s\n", std::strerror(errno));
        delete[] records;
        records = nullptr;
        if (csv_fd >= 0) close(csv_fd);
        close(lock_fd);
        return 4;
    }

    std::printf("[CAPTURE-ONLY] start pid=%ld geometry=512x512 bits=16 taps=1 mode=0 fifo_frames=4 "
                "frames=%llu timeout_s=%u csv=%s main_policy=OTHER main_priority=0 sdi=off raw_save=off\n",
        static_cast<long>(getpid()), static_cast<unsigned long long>(options.frames),
        options.timeout_seconds, options.frames ? options.csv.c_str() : "none");
    const auto started = std::chrono::steady_clock::now();
    std::thread watchdog([&]() {
        bool stopping = false;
        auto stopping_at = started;
        while (!finished.load(std::memory_order_acquire)) {
            const auto now = std::chrono::steady_clock::now();
            if (options.timeout_seconds && !cleanup_started.load() && !target_reached.load()
                && now - started >= std::chrono::seconds(options.timeout_seconds)) {
                timed_out.store(true, std::memory_order_release);
                stop_requested.store(true, std::memory_order_release);
                monitor_wakeup.notify_one();
            }
            if (received_signal || stop_requested.load() || cleanup_started.load()) {
                if (!stopping) { stopping = true; stopping_at = now; }
                if (now - stopping_at >= std::chrono::seconds(20)) {
                    std::fprintf(stderr, "[CAPTURE-ONLY] cleanup exceeded 20 s; emergency exit=124\n");
                    std::fflush(nullptr);
                    std::_Exit(124);
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });

    const char *preview_env = std::getenv("QTRACKER_PREVIEW");
    const char *display_env = std::getenv("DISPLAY");
    const bool want_preview = preview_env != nullptr && std::strcmp(preview_env, "1") == 0
        && display_env != nullptr && display_env[0] != '\0';
    preview_on.store(want_preview ? 1 : 0, std::memory_order_relaxed);
    active.store(true, std::memory_order_release);
    GetCameraParam(512, 512, 1, 16, 0, 4);
    const int prepare_rc = capture_proc();
    auto next_progress = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    if (prepare_rc == 0 && want_preview) {
        // 窗口只在主线程跑。采集线程继续原来的取帧，不进这个界面。
        pin_preview_thread();
        int qt_argc = 1;
        char app_name[] = "cl_preview";
        char *qt_argv[] = {app_name, nullptr};
        QApplication app(qt_argc, qt_argv);
        QLabel view;
        view.setWindowTitle(QStringLiteral("CameraLink 画面（只显示，不跟踪）"));
        view.setAlignment(Qt::AlignCenter);
        view.resize(1024, 1024);
        view.show();
        view.raise();
        view.activateWindow();
        uint64_t shown = 0;
        QTimer timer;
        QObject::connect(&timer, &QTimer::timeout, [&]() {
            if (received_signal || stop_requested.load(std::memory_order_acquire)) {
                app.quit();
                return;
            }
            const uint64_t seq = preview_seq.load(std::memory_order_acquire);
            if (seq != 0 && seq != shown) {
                shown = seq;
                view.setPixmap(QPixmap::fromImage(preview_image()).scaled(
                    1024, 1024, Qt::KeepAspectRatio, Qt::FastTransformation));
                view.setWindowTitle(QStringLiteral("CameraLink 画面（只显示，不跟踪）  已刷新 %1").arg(seq));
            }
            if (std::chrono::steady_clock::now() >= next_progress) {
                print_progress();
                next_progress = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            }
        });
        timer.start(33);
        std::printf("[CAPTURE-ONLY] 预览窗口已开，大约每秒 30 张，不跑跟踪和网络\n");
        app.exec();
    } else if (prepare_rc == 0) {
        while (!stop_requested.load(std::memory_order_acquire) && !received_signal) {
            std::unique_lock<std::mutex> guard(monitor_mutex);
            monitor_wakeup.wait_for(guard, std::chrono::milliseconds(50));
            guard.unlock();
            if (std::chrono::steady_clock::now() >= next_progress) {
                print_progress();
                next_progress = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            }
        }
    }
    stop_requested.store(true, std::memory_order_release);
    cleanup_started.store(true, std::memory_order_release);
    xdma_capture_request_shutdown();
    closecameralink_recv();
    active.store(false, std::memory_order_release);
    // A failed XDMA open may precede semaphore initialization. capture_proc()
    // already handles its later failure paths; do not finalize uninitialized semaphores.
    if (prepare_rc == 0) xdma_capture_finalize_shutdown();
    // No consumer can still write records after closecameralink_recv() joined it.
    const uint64_t n = record_count.load(std::memory_order_acquire);
    const uint32_t fifo_drop = xdma_cl_fifo_drop_total();
    const uint32_t dma_fail = xdma_cl_dma_fail_total();
    const uint32_t dma_peak = xdma_cl_dma_us_peak();
    const int reg_on = xdma_cl_reg_on();
    const uint32_t copy_peak = xdma_cl_reg_copy_us_peak();
    const bool workers_clean = xdma_capture_workers_clean() == 1;
    bool csv_ok = true;
    if (options.frames) csv_ok = write_csv(csv_fd, n);
    const bool sequence_ok = n > 0 && plus_one.load() == n - 1
        && skipped.load() == 0 && repeated.load() == 0 && backwards.load() == 0;
    const bool complete = !options.frames || (target_reached.load() && n == options.frames);
    const bool clean = prepare_rc == 0 && complete && sequence_ok && fifo_drop == 0 && dma_fail == 0
        && malformed.load() == 0 && clock_errors.load() == 0 && workers_clean && csv_ok && !timed_out.load();
    int exit_code = clean ? 0 : 6;
    if (prepare_rc != 0) exit_code = 4;
    else if (timed_out.load()) exit_code = 5;
    else if (options.frames && !complete && received_signal) exit_code = 128 + received_signal;
    else if (!csv_ok || !workers_clean) exit_code = 7;
    if (workers_clean && prepare_rc == 0) xdma_app_stop();
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    std::printf("[CAPTURE-ONLY] result status=%s exit_code=%d prepare_rc=%d requested=%llu records=%llu "
                "seen=%llu counter_wait_frames=%llu counter_ready=%d counter_byte_offset=%u "
                "plus_one=%llu forward_missing=%llu duplicates=%llu backwards=%llu malformed=%llu clock_errors=%llu "
                "fifo_drop=%u dma_fail=%u dma_us_peak=%u reg=%d copy_us_peak=%u workers_clean=%d csv_ok=%d signal=%d timeout=%d elapsed_s=%.6f\n",
        clean ? (options.frames ? "PASS" : "STOPPED_CLEAN") : "FAIL", exit_code, prepare_rc,
        static_cast<unsigned long long>(options.frames), static_cast<unsigned long long>(n),
        static_cast<unsigned long long>(seen_frames.load()), static_cast<unsigned long long>(waiting_for_counter.load()),
        counter_ready.load() ? 1 : 0, counter_offset.load(), static_cast<unsigned long long>(plus_one.load()),
        static_cast<unsigned long long>(skipped.load()), static_cast<unsigned long long>(repeated.load()),
        static_cast<unsigned long long>(backwards.load()), static_cast<unsigned long long>(malformed.load()),
        static_cast<unsigned long long>(clock_errors.load()), fifo_drop, dma_fail, dma_peak,
        reg_on, copy_peak,
        workers_clean ? 1 : 0, csv_ok ? 1 : 0, received_signal, timed_out.load() ? 1 : 0, elapsed);
    delete[] records;
    records = nullptr;
    finished.store(true, std::memory_order_release);
    watchdog.join();
    sigaction(SIGINT, &old_int, nullptr);
    sigaction(SIGTERM, &old_term, nullptr);
    close(lock_fd);
    return exit_code;
}
