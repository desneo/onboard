#pragma once

#include <chrono>
#include <string>

namespace plane::core {

/// 通过 Linux inotify 监听运行配置，并在文件完整保存后热更新日志级别。
class LogLevelWatcher {
   public:
    explicit LogLevelWatcher(std::string config_path);
    ~LogLevelWatcher();

    LogLevelWatcher(const LogLevelWatcher&) = delete;
    LogLevelWatcher& operator=(const LogLevelWatcher&) = delete;

    /// 启动目录监控并同步读取一次当前配置；监控建立失败时返回 false。
    bool start();

    /// 停止监控并释放文件描述符。
    void stop();

    /// 阻塞等待配置事件或超时；未启动时退化为等时长休眠。
    void wait_for_change(std::chrono::milliseconds timeout);

    bool active() const;

   private:
    bool reload();
    void process_events();
    void report_reload_error(const std::string& detail);
    void disable(const std::string& detail);

    std::string config_path_;
    std::string directory_path_;
    std::string filename_;
    std::string last_reload_error_;
    int inotify_fd_ = -1;
    int watch_descriptor_ = -1;
};

}  // namespace plane::core
