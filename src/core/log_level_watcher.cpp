#include "core/log_level_watcher.h"

#include <poll.h>
#include <sys/inotify.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <thread>
#include <utility>

#include <spdlog/spdlog.h>

#include "core/config.h"
#include "core/log.h"

namespace plane::core {
namespace {

constexpr std::uint32_t kWatchMask =
    IN_CLOSE_WRITE | IN_MOVED_TO | IN_ATTRIB | IN_DELETE | IN_MOVED_FROM | IN_DELETE_SELF | IN_MOVE_SELF;

int poll_timeout(std::chrono::milliseconds timeout) {
    if (timeout.count() <= 0) {
        return 0;
    }
    return timeout.count() > std::numeric_limits<int>::max() ? std::numeric_limits<int>::max()
                                                             : static_cast<int>(timeout.count());
}

}  // namespace

LogLevelWatcher::LogLevelWatcher(std::string config_path) : config_path_(std::move(config_path)) {
    const std::filesystem::path path(config_path_);
    directory_path_ = path.parent_path().empty() ? "." : path.parent_path().string();
    filename_ = path.filename().string();
}

LogLevelWatcher::~LogLevelWatcher() { stop(); }

bool LogLevelWatcher::start() {
    stop();
    inotify_fd_ = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    if (inotify_fd_ < 0) {
        SPDLOG_ERROR("日志级别热加载启动失败: 配置文件={} 原因={}", config_path_, std::strerror(errno));
        return false;
    }
    watch_descriptor_ = inotify_add_watch(inotify_fd_, directory_path_.c_str(), kWatchMask);
    if (watch_descriptor_ < 0) {
        const std::string detail = std::strerror(errno);
        close(inotify_fd_);
        inotify_fd_ = -1;
        SPDLOG_ERROR("日志级别热加载启动失败: 配置目录={} 原因={}", directory_path_, detail);
        return false;
    }

    // 先建立 watch 再读取配置，避免启动加载与监控建立之间丢失修改事件。
    reload();
    SPDLOG_INFO("日志级别热加载已启用: 配置文件={}", config_path_);
    return true;
}

void LogLevelWatcher::stop() {
    if (inotify_fd_ < 0) {
        return;
    }
    if (watch_descriptor_ >= 0) {
        inotify_rm_watch(inotify_fd_, watch_descriptor_);
    }
    close(inotify_fd_);
    inotify_fd_ = -1;
    watch_descriptor_ = -1;
}

void LogLevelWatcher::wait_for_change(std::chrono::milliseconds timeout) {
    const int timeout_ms = poll_timeout(timeout);
    if (!active()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms));
        return;
    }

    pollfd descriptor{inotify_fd_, POLLIN, 0};
    const int result = poll(&descriptor, 1, timeout_ms);
    if (result == 0 || (result < 0 && errno == EINTR)) {
        return;
    }
    if (result < 0) {
        disable(std::string("等待配置变化失败: ") + std::strerror(errno));
        return;
    }
    if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        disable("配置监控文件描述符失效");
        return;
    }
    if ((descriptor.revents & POLLIN) != 0) {
        process_events();
    }
}

bool LogLevelWatcher::active() const { return inotify_fd_ >= 0 && watch_descriptor_ >= 0; }

bool LogLevelWatcher::reload() {
    auto level = current_log_level();
    std::string error;
    if (!load_log_level(config_path_, level, error)) {
        report_reload_error(error);
        return false;
    }
    last_reload_error_.clear();
    set_log_level(level);
    return true;
}

void LogLevelWatcher::process_events() {
    bool reload_requested = false;
    bool file_removed = false;
    bool watch_invalid = false;
    alignas(inotify_event) char buffer[4096];
    while (true) {
        const ssize_t length = read(inotify_fd_, buffer, sizeof(buffer));
        if (length < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            if (errno == EINTR) {
                continue;
            }
            disable(std::string("读取配置变化事件失败: ") + std::strerror(errno));
            return;
        }
        if (length == 0) {
            disable("配置监控事件流已关闭");
            return;
        }

        for (const char* cursor = buffer; cursor < buffer + length;) {
            const auto* event = reinterpret_cast<const inotify_event*>(cursor);
            cursor += sizeof(inotify_event) + event->len;
            if ((event->mask & IN_Q_OVERFLOW) != 0) {
                reload_requested = true;
                continue;
            }
            if (event->wd != watch_descriptor_) {
                continue;
            }
            if ((event->mask & (IN_DELETE_SELF | IN_MOVE_SELF | IN_IGNORED)) != 0) {
                watch_invalid = true;
                continue;
            }
            if (event->len == 0 || filename_ != event->name) {
                continue;
            }
            if ((event->mask & (IN_CLOSE_WRITE | IN_MOVED_TO | IN_ATTRIB)) != 0) {
                reload_requested = true;
            }
            if ((event->mask & (IN_DELETE | IN_MOVED_FROM)) != 0) {
                file_removed = true;
            }
        }
    }

    if (watch_invalid) {
        disable("配置目录已被删除或移动");
        return;
    }
    if (reload_requested) {
        reload();
    } else if (file_removed) {
        report_reload_error("配置文件已被删除或移动");
    }
}

void LogLevelWatcher::report_reload_error(const std::string& detail) {
    if (detail == last_reload_error_) {
        return;
    }
    last_reload_error_ = detail;
    SPDLOG_WARN("日志级别热加载失败，保留当前级别: 配置文件={} 原因={}", config_path_, detail);
}

void LogLevelWatcher::disable(const std::string& detail) {
    SPDLOG_ERROR("日志级别热加载已停用: 配置文件={} 原因={}", config_path_, detail);
    stop();
}

}  // namespace plane::core
