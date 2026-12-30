#include "target/target_store.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <ctime>
#include <string>
#include <utility>

#include "communication/communication_events.h"
#include "core/time_utils.h"

namespace plane::target {
namespace {

constexpr std::int64_t kMissingTargetIntervalMs = 2000;

bool valid_geo_point(const plane::common::GeoPoint& value) {
    return std::isfinite(value.latitude) && std::isfinite(value.longitude) && std::isfinite(value.height) &&
           std::isfinite(value.altitude) && value.latitude >= -90.0 && value.latitude <= 90.0 &&
           value.longitude >= -180.0 && value.longitude <= 180.0;
}

std::string geo_text(const plane::common::GeoPoint& value) {
    return fmt::format("{{latitude={:.6f} longitude={:.6f} height={:.1f} altitude={:.1f}}}", value.latitude,
                       value.longitude, value.height, value.altitude);
}

std::string reception_time_text(std::chrono::system_clock::time_point received_time) {
    const auto unix_ms = std::chrono::duration_cast<std::chrono::milliseconds>(received_time.time_since_epoch());
    const std::time_t seconds = std::chrono::system_clock::to_time_t(received_time);
    std::tm local_time{};
    localtime_r(&seconds, &local_time);
    char date[32]{};
    char offset[8]{};
    std::strftime(date, sizeof(date), "%Y-%m-%d %H:%M:%S", &local_time);
    std::strftime(offset, sizeof(offset), "%z", &local_time);
    return fmt::format("{}.{:03d}{}", date, unix_ms.count() % 1000, offset);
}

}  // namespace

TargetStore::TargetStore(plane::core::EventBus& event_bus, const plane::core::AppConfig& config)
    : event_bus_(event_bus), config_(config) {}

TargetStore::~TargetStore() { stop(); }

std::string TargetStore::name() const { return "目标管理"; }

bool TargetStore::init() {
    SPDLOG_INFO("模块初始化完成: {}", name());
    return true;
}

bool TargetStore::start() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) return true;
        running_ = true;
        monitor_thread_ = std::thread([this]() { monitor_loop(); });
    }
    if (!target_sub_) {
        target_sub_ = event_bus_.subscribe_scoped<plane::common::GcsTarget>(
            plane::communication::events::kGcsTargetReceived,
            [this](const plane::common::GcsTarget& target) { on_gcs_target(target); });
    }
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void TargetStore::stop() {
    target_sub_.reset();
    std::thread monitor_thread;
    {
        std::lock_guard<std::mutex> notice_lock(notice_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        running_ = false;
        required_target_.reset();
        monitor_thread = std::move(monitor_thread_);
    }
    monitor_cv_.notify_all();
    if (monitor_thread.joinable()) monitor_thread.join();
    std::lock_guard<std::mutex> lock(mutex_);
    gcs_latest_.clear();
    gcs_history_.clear();
    receptions_.clear();
}

void TargetStore::release() {}

std::vector<plane::common::GcsTarget> TargetStore::gcs_targets() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<plane::common::GcsTarget> result;
    result.reserve(gcs_latest_.size());
    for (const auto& item : gcs_latest_) {
        result.push_back(item.second);
    }
    return result;
}

bool TargetStore::gcs_target(const std::string& track_id, plane::common::GcsTarget& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = gcs_latest_.find(track_id);
    if (it == gcs_latest_.end()) {
        return false;
    }
    out = it->second;
    return true;
}

std::vector<plane::common::GcsTarget> TargetStore::gcs_target_history(const std::string& track_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = gcs_history_.find(track_id);
    if (it == gcs_history_.end()) {
        return {};
    }
    std::vector<plane::common::GcsTarget> result;
    result.reserve(it->second.size());
    for (const auto& item : it->second) {
        result.push_back(item.target);
    }
    return result;
}

std::optional<std::int64_t> TargetStore::gcs_target_last_received_ms(const std::string& track_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto reception = receptions_.find(track_id);
    if (reception == receptions_.end()) return std::nullopt;
    return reception->second.received_ms;
}

std::uint64_t TargetStore::gcs_target_revision() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return gcs_target_revision_;
}

GcsTargetUpdates TargetStore::gcs_target_updates_after(const std::string& track_id,
                                                       std::uint64_t after_revision) const {
    std::lock_guard<std::mutex> lock(mutex_);
    GcsTargetUpdates result;
    const auto history = gcs_history_.find(track_id);
    if (history == gcs_history_.end()) {
        return result;
    }
    result.history.reserve(history->second.size());
    for (const auto& item : history->second) {
        if (item.revision <= after_revision) {
            continue;
        }
        result.history.push_back(item.target);
        result.last_received_ms = item.received_ms;
    }
    return result;
}

std::uint64_t TargetStore::prepare_task_targets(const std::string& requested_track_id,
                                                const std::vector<plane::common::GcsTarget>& target_history,
                                                std::optional<std::uint64_t> queued_start_revision) {
    struct AcceptedTargetLog {
        plane::common::GcsTarget target;
        std::size_t history_size = 0;
        std::uint64_t revision = 0;
    };

    std::uint64_t start_revision = 0;
    std::vector<AcceptedTargetLog> accepted;
    std::vector<std::string> warnings;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        start_revision = queued_start_revision ? std::min(*queued_start_revision, gcs_target_revision_)
                                               : gcs_target_revision_;
        if (!running_ || target_history.empty()) {
            return start_revision;
        }
        const auto now = plane::core::now_ms();
        const auto received_time = std::chrono::system_clock::now();
        std::unordered_map<std::string, std::vector<plane::common::GcsTarget>> valid_batches;
        std::vector<std::string> track_order;
        std::unordered_map<std::string, std::int64_t> batch_latest_timestamp;
        accepted.reserve(target_history.size());
        for (const auto& target : target_history) {
            if (target.trackId.empty() || target.timestamp_ms <= 0 || !valid_geo_point(target.geoPos)) {
                warnings.push_back(fmt::format("忽略非法 GCS 目标: trackId={} timestamp_ms={} geoPos={}",
                                               target.trackId, target.timestamp_ms, geo_text(target.geoPos)));
                continue;
            }
            if (!requested_track_id.empty() && target.trackId != requested_track_id) {
                warnings.push_back(fmt::format(
                    "忽略航迹不匹配的任务预置 GCS 目标: trackId={} targetTrackId={} timestamp_ms={} geoPos={}",
                    target.trackId, requested_track_id, target.timestamp_ms, geo_text(target.geoPos)));
                continue;
            }
            const auto batch_it = batch_latest_timestamp.find(target.trackId);
            if (batch_it != batch_latest_timestamp.end() && target.timestamp_ms <= batch_it->second) {
                warnings.push_back(fmt::format(
                    "忽略乱序或重复 GCS 目标: trackId={} timestamp_ms={} latest.timestamp_ms={} geoPos={}",
                    target.trackId, target.timestamp_ms, batch_it->second, geo_text(target.geoPos)));
                continue;
            }
            if (batch_it == batch_latest_timestamp.end()) {
                track_order.push_back(target.trackId);
            }
            batch_latest_timestamp[target.trackId] = target.timestamp_ms;
            valid_batches[target.trackId].push_back(target);
        }

        const std::size_t max_history =
            config_.midcourse_target_history_size > 0
                ? static_cast<std::size_t>(config_.midcourse_target_history_size)
                : 1;
        for (const auto& track_id : track_order) {
            const auto& batch = valid_batches[track_id];
            auto& history = gcs_history_[track_id];
            std::vector<TargetHistoryItem> newer_live_items;
            if (queued_start_revision.has_value()) {
                const std::int64_t batch_last_ts = batch.back().timestamp_ms;
                for (const auto& item : history) {
                    if (item.revision > *queued_start_revision && item.target.timestamp_ms > batch_last_ts) {
                        newer_live_items.push_back(item);
                    }
                }
            }
            // 用本次任务预置历史替换任务前旧缓存，同时合并任务入队后新到达的更新实时帧。
            history.clear();
            for (const auto& target : batch) {
                const std::uint64_t revision = ++gcs_target_revision_;
                history.push_back(TargetHistoryItem{target, revision, now});
                if (history.size() > max_history) {
                    history.pop_front();
                }
                accepted.push_back(AcceptedTargetLog{target, history.size(), revision});
            }
            for (const auto& live_item : newer_live_items) {
                history.push_back(live_item);
                if (history.size() > max_history) {
                    history.pop_front();
                }
            }
            if (!history.empty()) {
                gcs_latest_[track_id] = history.back().target;
            }
            if (newer_live_items.empty()) {
                auto& state = receptions_[track_id];
                state.received_ms = now;
                state.received_time = received_time;
            }
        }
    }
    if (!accepted.empty()) {
        monitor_cv_.notify_all();
    }
    for (const auto& warning : warnings) {
        SPDLOG_WARN("{}", warning);
    }
    for (const auto& item : accepted) {
        SPDLOG_INFO("GCS 目标更新: trackId={} timestamp_ms={} history_size={} revision={} geoPos={}",
                    item.target.trackId, item.target.timestamp_ms, item.history_size, item.revision,
                    geo_text(item.target.geoPos));
    }
    return start_revision;
}

void TargetStore::set_required_gcs_target(std::optional<std::string> track_id) {
    {
        std::lock_guard<std::mutex> notice_lock(notice_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!track_id) {
            required_target_.reset();
        } else if (running_ && (!required_target_ || required_target_->track_id != *track_id)) {
            required_target_ = RequiredTarget{std::move(*track_id), plane::core::now_ms(), std::nullopt};
        }
    }
    monitor_cv_.notify_all();
}

void TargetStore::lock_required_gcs_target(const std::string& track_id) {
    {
        std::lock_guard<std::mutex> notice_lock(notice_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        if (required_target_ && required_target_->track_id.empty() && !track_id.empty()) {
            required_target_->track_id = track_id;
        }
    }
    monitor_cv_.notify_all();
}

std::optional<std::int64_t> TargetStore::required_target_deadline_locked() const {
    if (!required_target_) return std::nullopt;
    std::string track_id = required_target_->track_id;
    if (track_id.empty()) {
        if (gcs_latest_.size() > 1) return std::nullopt;
        if (!gcs_latest_.empty()) track_id = gcs_latest_.begin()->first;
    }
    std::int64_t deadline = required_target_->started_ms + kMissingTargetIntervalMs;
    const auto reception = receptions_.find(track_id);
    if (reception != receptions_.end()) {
        deadline = std::max(deadline, reception->second.received_ms + kMissingTargetIntervalMs);
    }
    if (required_target_->last_notice_ms) {
        deadline = std::max(deadline, *required_target_->last_notice_ms + kMissingTargetIntervalMs);
    }
    return deadline;
}

std::optional<TargetStore::MissingNotice> TargetStore::take_missing_notice_locked(std::int64_t now) {
    const auto deadline = required_target_deadline_locked();
    if (!running_ || !deadline || now < *deadline) return std::nullopt;
    MissingNotice notice;
    notice.track_id = required_target_->track_id;
    if (notice.track_id.empty() && !gcs_latest_.empty()) notice.track_id = gcs_latest_.begin()->first;
    const auto reception = receptions_.find(notice.track_id);
    if (reception == receptions_.end()) {
        notice.age_ms = now - required_target_->started_ms;
    } else {
        notice.received_time = reception->second.received_time;
        notice.timestamp_ms = gcs_latest_.at(notice.track_id).timestamp_ms;
        notice.age_ms = now - reception->second.received_ms;
    }
    if (notice.track_id.empty()) notice.track_id = "<自动>";
    required_target_->last_notice_ms = now;
    return notice;
}

void TargetStore::report_required_target() {
    std::lock_guard<std::mutex> notice_lock(notice_mutex_);
    std::optional<MissingNotice> notice;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        notice = take_missing_notice_locked(plane::core::now_ms());
    }
    if (!notice) return;
    SPDLOG_INFO("等待所需目标更新: trackId={} 上次接收时间={} timestamp_ms={} 未更新时长={}毫秒", notice->track_id,
                notice->received_time ? reception_time_text(*notice->received_time) : "从未收到",
                notice->timestamp_ms ? std::to_string(*notice->timestamp_ms) : "<无>", notice->age_ms);
}

void TargetStore::monitor_loop() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (running_) {
        const auto deadline = required_target_deadline_locked();
        if (!deadline) {
            monitor_cv_.wait(lock);
            continue;
        }
        const auto remaining_ms = *deadline - plane::core::now_ms();
        if (remaining_ms > 0) {
            monitor_cv_.wait_for(lock, std::chrono::milliseconds(remaining_ms));
            continue;
        }
        lock.unlock();
        report_required_target();
        lock.lock();
    }
}

void TargetStore::on_gcs_target(const plane::common::GcsTarget& target) {
    if (target.trackId.empty() || target.timestamp_ms <= 0 || !valid_geo_point(target.geoPos)) {
        SPDLOG_WARN("忽略非法 GCS 目标: trackId={} timestamp_ms={} geoPos={}", target.trackId,
                    target.timestamp_ms, geo_text(target.geoPos));
        return;
    }
    std::size_t history_size = 0;
    std::uint64_t revision = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_) return;
        const auto latest = gcs_latest_.find(target.trackId);
        if (latest != gcs_latest_.end() && target.timestamp_ms <= latest->second.timestamp_ms) {
            SPDLOG_WARN(
                "忽略乱序或重复 GCS 目标: trackId={} timestamp_ms={} latest.timestamp_ms={} geoPos={}",
                target.trackId, target.timestamp_ms, latest->second.timestamp_ms, geo_text(target.geoPos));
            return;
        }
        const auto now = plane::core::now_ms();
        auto& state = receptions_[target.trackId];
        state.received_ms = now;
        state.received_time = std::chrono::system_clock::now();
        gcs_latest_[target.trackId] = target;
        auto& history = gcs_history_[target.trackId];
        revision = ++gcs_target_revision_;
        history.push_back(TargetHistoryItem{target, revision, now});
        const std::size_t max_history =
            config_.midcourse_target_history_size > 0
                ? static_cast<std::size_t>(config_.midcourse_target_history_size)
                : 1;
        if (history.size() > max_history) {
            history.pop_front();
        }
        history_size = history.size();
    }
    monitor_cv_.notify_all();
    SPDLOG_INFO("GCS 目标更新: trackId={} timestamp_ms={} history_size={} revision={} geoPos={}", target.trackId,
                target.timestamp_ms, history_size, revision, geo_text(target.geoPos));
}

}  // namespace plane::target
