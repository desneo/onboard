#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"

int main() {
    char path[] = "/tmp/plane-config-simulation-XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) return 1;
    close(fd);
    struct Cleanup {
        const char* path;
        std::string profile_path;
        std::string seeker_dir;
        std::string algorithm_path;
        ~Cleanup() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
            std::filesystem::remove(profile_path, ec);
            std::filesystem::remove_all(seeker_dir, ec);
            std::filesystem::remove(algorithm_path, ec);
        }
    } cleanup{path, std::string(path) + ".ini", std::string(path) + ".seekers", std::string(path) + ".midcourse.ini"};
    std::filesystem::create_directories(cleanup.seeker_dir);

    const std::vector<std::string> first{"10.0.0.2", "192.168.1.100", "192.168.1.100"};
    const auto write_profile = [&](const std::string& content) {
        std::ofstream file(cleanup.profile_path);
        file << content;
        return static_cast<bool>(file);
    };
    const auto write_seeker = [&](const std::string& model, const std::string& content) {
        std::filesystem::create_directories(cleanup.seeker_dir);
        std::ofstream file(cleanup.seeker_dir + "/" + model + ".ini");
        file << content;
        return static_cast<bool>(file);
    };
    const auto write_algorithm = [&](const std::string& content) {
        std::ofstream file(cleanup.algorithm_path);
        file << content;
        return static_cast<bool>(file);
    };
    struct RequiredOptions {
        std::optional<std::string> seeker_config_dir;
        std::optional<std::string> pod_state_report_hz = "5";
        std::optional<std::string> tree_update_rate_hz = "20";
        std::optional<std::string> target_history_size = "20";
        std::optional<std::string> target_timeout_ms = "5000";
    };
    const auto default_options = [&]() {
        RequiredOptions options;
        options.seeker_config_dir = cleanup.seeker_dir;
        return options;
    };
    const auto write_main = [&](const std::string& content, std::optional<RequiredOptions> custom = std::nullopt) {
        const RequiredOptions options = custom.value_or(default_options());
        std::ofstream file(path);
        file << "[deployment]\nprofile = " << cleanup.profile_path << '\n';
        if (options.seeker_config_dir) {
            file << "seeker_config_dir = " << *options.seeker_config_dir << '\n';
        }
        if (options.pod_state_report_hz) {
            file << "[camera]\npod_state_report_hz = " << *options.pod_state_report_hz << '\n';
        }
        if (options.tree_update_rate_hz) {
            file << "[behavior_tree]\ntree_update_rate_hz = " << *options.tree_update_rate_hz << '\n';
        }
        file << "[midcourse]\n";
        if (options.target_history_size) {
            file << "target_history_size = " << *options.target_history_size << '\n';
        }
        if (options.target_timeout_ms) {
            file << "target_timeout_ms = " << *options.target_timeout_ms << '\n';
        }
        file << content;
        return static_cast<bool>(file);
    };
    const plane::core::AppConfig defaults;
    const auto strapdown = plane::core::seeker_type_for_pod_model("jielian_a2416a");
    const auto aisheng_d75 = plane::core::seeker_type_for_pod_model("aisheng-d75");
    const auto aisheng_d65 = plane::core::seeker_type_for_pod_model("aisheng-d65");
    const auto zhongke = plane::core::seeker_type_for_pod_model("zhongke_d80");
    if (strapdown != plane::common::SeekerType::Strapdown ||
        aisheng_d75 != plane::common::SeekerType::TwoAxisGimbal ||
        aisheng_d65 != plane::common::SeekerType::TwoAxisGimbal ||
        zhongke != plane::common::SeekerType::TwoAxisGimbal ||
        plane::core::seeker_type_for_pod_model("aisheng_asd2") != plane::common::SeekerType::Unknown ||
        plane::core::seeker_type_for_pod_model("aisheng-D75") != plane::common::SeekerType::Unknown ||
        plane::core::seeker_type_for_pod_model("aisheng-D65") != plane::common::SeekerType::Unknown ||
        plane::core::seeker_type_for_pod_model("two_axis") != plane::common::SeekerType::Unknown ||
        plane::core::seeker_type_for_pod_model("") != plane::common::SeekerType::Unknown) {
        return 62;
    }
    if (!defaults.plane_id.empty() || !defaults.board_ip.empty() || !defaults.pod_local_ip.empty() ||
        !defaults.seeker_config_dir.empty() || !defaults.seeker_config_file.empty() ||
        defaults.pod_status_forward_enabled || !defaults.pod_status_forward_url.empty() ||
        !defaults.fc_link_type.empty() || !defaults.fc_udp_url.empty() || !defaults.fc_serial_device.empty() ||
        defaults.fc_serial_baud != 0 || defaults.log_flush_interval_ms != 1000 || defaults.pod_state_report_hz != 0 ||
        defaults.bt_update_rate_hz != 0 || defaults.bt_mission_start_timeout_ms != 3000 ||
        defaults.bt_tick_period_s() != 0.0 || defaults.midcourse_target_timeout_ms != 0 ||
        defaults.midcourse_target_history_size != 0 ||
        defaults.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::HandoverReady ||
        defaults.midcourse_reattack_following_on_failure ||
        defaults.midcourse_config_file != "lib/midcourse_algorithm.ini" ||
        !defaults.midcourse_enter_on_handover || defaults.px4_terminal_status_validity_ms != 200 ||
        defaults.px4_terminal_start_timeout_ms != 200 || defaults.px4_terminal_status_timeout_ms != 1000 ||
        defaults.px4_terminal_stop_timeout_ms != 4000 ||
        defaults.fc_smooth_hover_enter_xy_speed_m_s != 8.0 ||
        defaults.fc_smooth_hover_enter_z_speed_m_s != 2.5 ||
        defaults.fc_smooth_hover_enter_tilt_deg != 18.0 ||
        defaults.fc_smooth_hover_exit_xy_speed_m_s != 5.0 ||
        defaults.fc_smooth_hover_exit_z_speed_m_s != 1.0 ||
        defaults.fc_smooth_hover_exit_tilt_deg != 12.0 ||
        defaults.fc_smooth_hover_settle_ms != 100 ||
        defaults.fc_smooth_hover_decel_xy_m_s2 != 5.5 ||
        defaults.fc_smooth_hover_decel_descent_m_s2 != 4.0 ||
        defaults.fc_smooth_hover_decel_climb_m_s2 != 2.0 ||
        defaults.fc_smooth_hover_max_duration_ms != 10000) {
        return 28;
    }

    struct Case {
        const char* url;
        bool expected;
    };
    const Case cases[] = {
        // 14030-14039 不再作为 SITL 端口。
        {"udpin://127.0.0.1:14030", false},
        {"udpin://:14039", false},
        {"udpin://127.0.0.1:14029", false},
        {"udpin://127.0.0.1:14040", false},
        // 14280-14289 仅保留旧配置兼容识别。
        {"udpout://127.0.0.1:14280", true},
        {"udpin://:14289", true},
        {"udpout://127.0.0.1:14279", false},
        {"udpout://127.0.0.1:14290", false},
        // 14580-14589 是当前 SITL 默认端口。
        {"udpout://127.0.0.1:14580", true},
        {"udpout://127.0.0.1:14583", true},
        {"udpin://:14589", true},
        {"udpout://127.0.0.1:14579", false},
        {"udpout://127.0.0.1:14590", false},
        {"serial:///dev/ttyS0:57600", false},
        {"serial:///dev/ttyUSB0:115200", false},
    };
    for (const auto& test : cases) {
        if (!write_main("") ||
            !write_profile(std::string("[uav1]\nboard_ip = 192.168.1.100\nfc_url = ") + test.url + '\n')) {
            return 2;
        }
        plane::core::AppConfig config;
        config.is_sim = !test.expected;
        if (!plane::core::load_config(path, config, &first) || config.is_sim != test.expected) return 3;
    }

    auto custom_options = default_options();
    custom_options.target_history_size = "30";
    custom_options.target_timeout_ms = "6500";
    const std::string valid_seeker_ini =
        "[seeker]\nmount_yaw_deg = 10\nmount_pitch_deg = 75\n"
        "az_min_deg = -50\naz_max_deg = 45\nel_min_deg = -40\nel_max_deg = 30\n"
        "az_rate_max_deg_s = 30\nel_rate_max_deg_s = 25\nstate_timeout_s = 0.3\n";
    if (!write_profile("[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n"
                       "pod_model = aisheng-d75\n") ||
        !write_seeker("aisheng-d75", valid_seeker_ini) ||
        !write_algorithm("[midcourse_algorithm]\ncontrol_output_mode = Attitude # 行内注释兼容\n")) {
        return 63;
    }
    if (!write_main("[logging]\nflush_interval_ms = 250\n"
                    "[midcourse]\ninit_timeout_ms = 12345\nhandover_signal = following\n"
                    "reattack_following_on_failure = true\nenter_on_handover = false\n"
                    "algorithm_config_file = " +
                        cleanup.algorithm_path +
                        "\n[px4_terminal]\n"
                        "status_validity_ms = 321\nstart_timeout_ms = 322\n"
                        "status_timeout_ms = 1234\nstop_timeout_ms = 323\n",
                    custom_options)) {
        return 4;
    }
    plane::core::AppConfig config;
    if (!plane::core::load_config(path, config, &first)) return 5;
    const std::string expected_aisheng_file = cleanup.seeker_dir + "/aisheng-d75.ini";
    if (config.log_flush_interval_ms != 250 || config.midcourse_init_timeout_ms != 12345 ||
        config.midcourse_target_history_size != 30 || config.midcourse_target_timeout_ms != 6500 ||
        config.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::Following ||
        !config.midcourse_reattack_following_on_failure ||
        config.midcourse_config_file != cleanup.algorithm_path ||
        config.seeker_config_dir != cleanup.seeker_dir ||
        config.seeker_config_file != expected_aisheng_file ||
        config.midcourse_enter_on_handover ||
        config.px4_terminal_status_validity_ms != 321 ||
        config.px4_terminal_start_timeout_ms != 322 ||
        config.px4_terminal_status_timeout_ms != 1234 ||
        config.px4_terminal_stop_timeout_ms != 323) {
        return 6;
    }

    // 导引头 INI 必须包含 [seeker] 节（不再接受旧的 [aisheng-d75] 节）；缺失文件或缺失 seeker_config_dir 均失败回退。
    if (!write_seeker("aisheng-d75", "[aisheng-d75]\nmount_yaw_deg = 0\n") ||
        plane::core::load_config(path, config, &first) || config.seeker_config_file != expected_aisheng_file) {
        return 64;
    }
    std::filesystem::remove(expected_aisheng_file);
    if (plane::core::load_config(path, config, &first) || config.seeker_config_file != expected_aisheng_file) {
        return 65;
    }
    if (!write_seeker("aisheng-d75", valid_seeker_ini)) return 66;
    auto missing_seeker_dir_options = custom_options;
    missing_seeker_dir_options.seeker_config_dir.reset();
    if (!write_main("", missing_seeker_dir_options) || plane::core::load_config(path, config, &first) ||
        config.seeker_config_dir != cleanup.seeker_dir) {
        return 67;
    }

    // 显式配置的 algorithm_config_file 必须可读且含 [midcourse_algorithm] 节；plane.ini 禁止再包含 [midcourse_algorithm] 或 gimbal_config_file。
    if (!write_algorithm("[other_section]\ncontrol_output_mode = Velocity\n") ||
        !write_main("algorithm_config_file = " + cleanup.algorithm_path + '\n', custom_options) ||
        plane::core::load_config(path, config, &first) || config.midcourse_config_file != cleanup.algorithm_path) {
        return 71;
    }
    if (!write_algorithm("[midcourse_algorithm]\ncontrol_output_mode = Velocity\n") ||
        !write_main("[midcourse_algorithm]\ncontrol_output_mode = Velocity\n", custom_options) ||
        plane::core::load_config(path, config, &first)) {
        return 72;
    }
    {
        std::ofstream file(path);
        file << "[deployment]\nprofile = " << cleanup.profile_path << "\ngimbal_config_file = config/gimbal.ini\n"
             << "[camera]\npod_state_report_hz = 5\n[behavior_tree]\ntree_update_rate_hz = 20\n"
             << "[midcourse]\ntarget_history_size = 20\ntarget_timeout_ms = 5000\n";
    }
    if (plane::core::load_config(path, config, &first)) {
        return 73;
    }

    // 艾晟 D65 型号自动解析 aisheng-d65.ini。
    if (!write_profile("[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n"
                       "pod_model = aisheng-d65\n") ||
        !write_seeker("aisheng-d65", valid_seeker_ini) ||
        !write_main("", custom_options) ||
        !plane::core::load_config(path, config, &first) ||
        config.seeker_config_file != cleanup.seeker_dir + "/aisheng-d65.ini") {
        return 78;
    }

    // 中科型号自动解析 zhongke_d80.ini。
    if (!write_profile("[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n"
                       "pod_model = zhongke_d80\n") ||
        !write_seeker("zhongke_d80", valid_seeker_ini) ||
        !write_main("[logging]\nflush_interval_ms = 250\n"
                    "[midcourse]\nhandover_signal = following\nenter_on_handover = false\n"
                    "[px4_terminal]\n"
                    "status_validity_ms = 321\nstart_timeout_ms = 322\n"
                    "status_timeout_ms = 1234\nstop_timeout_ms = 323\n",
                    custom_options) ||
        !plane::core::load_config(path, config, &first) ||
        config.seeker_config_file != cleanup.seeker_dir + "/zhongke_d80.ini") {
        return 79;
    }

    for (const std::string invalid : {"1", "0", "True", "False", "on", "off", "yes", "abc", ""}) {
        if (!write_main("[midcourse]\nenter_on_handover = " + invalid + '\n')) return 58;
        if (plane::core::load_config(path, config, &first) ||
            config.midcourse_enter_on_handover ||
            config.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::Following ||
            config.px4_terminal_status_validity_ms != 321 ||
            config.px4_terminal_start_timeout_ms != 322 ||
            config.px4_terminal_status_timeout_ms != 1234 ||
            config.px4_terminal_stop_timeout_ms != 323) {
            return 59;
        }
    }
    for (const std::string invalid : {"1", "0", "True", "False", "on", "off", "yes", "abc", ""}) {
        if (!write_main("[midcourse]\nreattack_following_on_failure = " + invalid + '\n')) return 91;
        if (plane::core::load_config(path, config, &first) ||
            config.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::Following ||
            config.midcourse_enter_on_handover) {
            return 92;
        }
    }
    for (const std::string invalid : {"1", "0", "HandoverReady", "Following", "FOLLOWING", "true", "false", "abc", ""}) {
        if (!write_main("[midcourse]\nhandover_signal = " + invalid + '\n')) return 68;
        if (plane::core::load_config(path, config, &first) ||
            config.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::Following ||
            config.midcourse_enter_on_handover) {
            return 69;
        }
    }
    for (const std::string invalid : {"0", "-1", "abc", "5.0", "5000ms", "2147483648", ""}) {
        auto options = custom_options;
        options.target_timeout_ms = invalid;
        if (!write_main("", options)) return 40;
        const auto previous_plane_id = config.plane_id;
        if (plane::core::load_config(path, config, &first) || config.midcourse_target_timeout_ms != 6500 ||
            config.plane_id != previous_plane_id) {
            return 41;
        }
    }

    for (const std::string invalid : {"0", "4", "31", "-1", "abc", "5.0", "30frames", "2147483648", ""}) {
        auto options = custom_options;
        options.target_history_size = invalid;
        if (!write_main("", options)) return 44;
        const auto previous_plane_id = config.plane_id;
        if (plane::core::load_config(path, config, &first) || config.midcourse_target_history_size != 30 ||
            config.midcourse_target_timeout_ms != 6500 || config.plane_id != previous_plane_id) {
            return 45;
        }
    }
    for (const std::string invalid : {"0", "-1", "abc", "1.5", "1000ms", "2147483648", ""}) {
        if (!write_main("[logging]\nflush_interval_ms = " + invalid + '\n')) return 42;
        const auto previous_plane_id = config.plane_id;
        if (plane::core::load_config(path, config, &first) || config.log_flush_interval_ms != 250 ||
            config.midcourse_target_timeout_ms != 6500 || config.plane_id != previous_plane_id) {
            return 43;
        }
    }
    for (const char* key : {"status_validity_ms", "start_timeout_ms", "status_timeout_ms", "stop_timeout_ms"}) {
        for (const std::string invalid : {"0", "-1", "abc", "1.5", "200ms", "2147483648", ""}) {
            if (!write_main(std::string("[px4_terminal]\n") + key + " = " + invalid + '\n')) return 56;
            if (plane::core::load_config(path, config, &first) ||
                config.px4_terminal_status_validity_ms != 321 ||
                config.px4_terminal_start_timeout_ms != 322 ||
                config.px4_terminal_status_timeout_ms != 1234 ||
                config.px4_terminal_stop_timeout_ms != 323) {
                return 57;
            }
        }
    }
    if (!write_main("") || !plane::core::load_config(path, config, &first) ||
        !config.midcourse_enter_on_handover || config.midcourse_reattack_following_on_failure ||
        config.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::HandoverReady ||
        config.midcourse_config_file != "lib/midcourse_algorithm.ini") {
        return 61;
    }
    if (!write_main("[midcourse]\nhandover_signal = following\nreattack_following_on_failure = true\n"
                    "enter_on_handover = false\n") ||
        !plane::core::load_config(path, config, &first) || config.midcourse_enter_on_handover ||
        !config.midcourse_reattack_following_on_failure ||
        config.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::Following) {
        return 60;
    }
    if (!write_main("[midcourse]\nhandover_signal = handover_ready\nreattack_following_on_failure = false\n"
                    "enter_on_handover = true\n") ||
        !plane::core::load_config(path, config, &first) || !config.midcourse_enter_on_handover ||
        config.midcourse_reattack_following_on_failure ||
        config.midcourse_handover_signal != plane::core::MidcourseHandoverSignal::HandoverReady) {
        return 70;
    }
    auto minimum_history_options = default_options();
    minimum_history_options.target_history_size = "5";
    if (!write_main("", minimum_history_options) ||
        !plane::core::load_config(path, config, &first) || config.midcourse_target_history_size != 5) {
        return 46;
    }

    // 捷联型号不需要 seeker_config_dir 或导引头 INI 文件。
    std::filesystem::remove_all(cleanup.seeker_dir);
    RequiredOptions pod_options;
    pod_options.pod_state_report_hz = "8";
    if (!write_main("", pod_options)) return 7;
    const std::string uav1 =
        "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n"
        "pod_local_ip = 192.168.1.200\n"
        "pod_model = jielian_a2416a\npod_video_url = rtsp://192.168.1.56:8554/jielian_a2416a\n"
        "pod_control_url = udp://192.168.1.56:8001\n"
        "pod_status_forward_enabled = true\npod_status_forward_url = udp://192.168.1.56:9000\n";
    const std::string uav2 =
        "[uav2]\nboard_ip = 192.168.1.9\nfc_url = udpin://:14581\n"
        "pod_video_url = rtsp://192.168.1.56:8555/jielian_a2416a\n"
        "pod_status_forward_enabled = false\npod_status_forward_url =\n";
    const std::string uav3 =
        "[uav3]\nboard_ip = 192.168.1.102\nfc_url = serial:///dev/ttyS0:57600\n"
        "pod_status_forward_enabled = true\npod_status_forward_url = serial:///dev/ttyS1:230400\n";
    if (!write_profile("[groundstation]\nip = 192.168.1.41\n" + uav1 + uav3 + uav2)) return 8;
    if (!plane::core::load_config(path, config, &first) || config.plane_id != "uav1" ||
        config.board_ip != "192.168.1.100" || config.pod_local_ip != "192.168.1.200" ||
        config.fc_link_type != "udp" ||
        config.fc_udp_url != "udpout://192.168.1.56:14580" || !config.is_sim ||
        !config.fc_serial_device.empty() || config.fc_serial_baud != 0 ||
        config.pod_model != "jielian_a2416a" || config.pod_video_url != "rtsp://192.168.1.56:8554/jielian_a2416a" ||
        config.pod_control_url != "udp://192.168.1.56:8001" || config.pod_state_report_hz != 8 ||
        !config.pod_status_forward_enabled ||
        config.pod_status_forward_url != "udp://192.168.1.56:9000" ||
        config.midcourse_target_history_size != 20 || config.midcourse_target_timeout_ms != 5000 ||
        config.log_flush_interval_ms != 1000 ||
        !config.seeker_config_dir.empty() || !config.seeker_config_file.empty() ||
        config.zenoh_listen != "tcp/192.168.1.100:7447" ||
        config.zenoh_connect != "tcp/192.168.1.41:7447,tcp/192.168.1.9:7447,tcp/192.168.1.102:7447") {
        return 9;
    }
    const std::string invalid_pod_local_ip =
        "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n"
        "pod_local_ip = invalid\npod_model = jielian_a2416a\npod_control_url = udp://192.168.1.56:8001\n";
    if (!write_profile(invalid_pod_local_ip) || !plane::core::load_config(path, config, &first) ||
        config.pod_local_ip != "invalid" || config.pod_status_forward_enabled ||
        !config.pod_status_forward_url.empty()) {
        return 47;
    }
    if (!write_seeker("aisheng-d75", valid_seeker_ini)) return 80;
    auto tcp_pod_options = pod_options;
    tcp_pod_options.seeker_config_dir = cleanup.seeker_dir;
    if (!write_main("", tcp_pod_options)) return 81;
    const std::string tcp_aisheng_profile =
        "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n"
        "pod_local_ip = 192.168.1.120\npod_model = aisheng-d75\n"
        "pod_control_url = tcp://192.168.1.56:8001\n";
    if (!write_profile(tcp_aisheng_profile) || !plane::core::load_config(path, config, &first) ||
        config.pod_model != "aisheng-d75" || config.pod_local_ip != "192.168.1.120" ||
        config.pod_control_url != "tcp://192.168.1.56:8001" ||
        config.seeker_config_file != expected_aisheng_file) {
        return 48;
    }
    const std::vector<std::string> second{"192.168.1.9"};
    if (!write_profile(uav1 + uav2 + uav3) || !plane::core::load_config(path, config, &second) ||
        config.plane_id != "uav2" || config.board_ip != "192.168.1.9" ||
        config.fc_udp_url != "udpin://:14581" || !config.is_sim ||
        config.pod_video_url != "rtsp://192.168.1.56:8555/jielian_a2416a" || !config.pod_local_ip.empty() ||
        !config.pod_model.empty() || !config.pod_control_url.empty() ||
        config.pod_status_forward_enabled || !config.pod_status_forward_url.empty() ||
        !config.seeker_config_file.empty() ||
        config.zenoh_listen != "tcp/192.168.1.9:7447" ||
        config.zenoh_connect != "tcp/192.168.1.100:7447,tcp/192.168.1.102:7447") {
        return 10;
    }
    const std::vector<std::string> third{"192.168.1.102"};
    if (!write_profile(uav1 + "[groundstation]\nip = 192.168.1.200\n" + uav2 + uav3) ||
        !plane::core::load_config(path, config, &third) || config.plane_id != "uav3" ||
        config.fc_link_type != "serial" || config.fc_serial_device != "/dev/ttyS0" ||
        config.fc_serial_baud != 57600 || !config.fc_udp_url.empty() || config.is_sim ||
        !config.pod_video_url.empty() || !config.pod_status_forward_enabled ||
        config.pod_status_forward_url != "serial:///dev/ttyS1:230400" ||
        config.zenoh_listen != "tcp/192.168.1.102:7447" ||
        config.zenoh_connect != "tcp/192.168.1.200:7447,tcp/192.168.1.9:7447,tcp/192.168.1.100:7447") {
        return 11;
    }
    if (!write_profile(uav1 + "[groundstation]\nip = 192.168.1.220, 192.168.1.200\n" + uav2 + uav3) ||
        !plane::core::load_config(path, config, &third) || config.plane_id != "uav3" ||
        config.zenoh_listen != "tcp/192.168.1.102:7447" ||
        config.zenoh_connect !=
            "tcp/192.168.1.220:7447,tcp/192.168.1.200:7447,tcp/192.168.1.9:7447,tcp/192.168.1.100:7447") {
        return 191;
    }
    if (!write_profile(uav1 + "[groundstation]\nip = 192.168.1.40,192.168.1.41\n") ||
        !plane::core::load_config(path, config, &first) || config.plane_id != "uav1" ||
        config.zenoh_listen != "tcp/192.168.1.100:7447" ||
        config.zenoh_connect != "tcp/192.168.1.40:7447,tcp/192.168.1.41:7447") {
        return 192;
    }
    if (!write_profile(uav1 + "[groundstation]\nip = 192.168.1.200\n" + uav2 + uav3) ||
        !plane::core::load_config(path, config, &third) || config.plane_id != "uav3") {
        return 193;
    }
    const std::vector<std::string> unknown{"192.168.1.103"};
    const std::vector<std::string> multiple{"192.168.1.100", "192.168.1.9"};
    if (plane::core::load_config(path, config, &unknown) || plane::core::load_config(path, config, &multiple)) {
        return 12;
    }
    const std::string invalid_profiles[] = {
        uav1 + uav1,
        uav1 + "[other]\nboard_ip = 192.168.1.100\nfc_url = udp://:14540\n",
        uav1 + "[other]\nboard_ip = invalid\nfc_url = udp://:14540\n",
        uav1 + "[other]\nboard_ip = 192.168.1.104\n",
        uav1 + "[other]\nboard_ip = 192.168.1.104\nfc_url = udpout://192.1.56:14580junk\n",
        uav1 + "[other]\nboard_ip = 192.168.1.104\nfc_url = udpout://192.168.1.56:invalid\n",
        uav1 + "[other]\nboard_ip = 192.168.1.104\nfc_url = serial:///dev/ttyS0:0\n",
        uav1 + "[groundstation]\nip = station.local\n",
        uav1 + "[groundstation]\nip = 224.0.0.224\n",
        uav1 + "[groundstation]\nip = 255.255.255.255\n",
        uav1 + "[groundstation]\nip = 0.0.0.0\n",
        uav1 + "[groundstation]\nip = 127.0.0.1\n",
        uav1 + uav2 + "[groundstation]\nip = 192.168.1.9\n",
        uav1 + "[groundstation]\nip = 192.168.1.40,\n",
        uav1 + "[groundstation]\nip = ,192.168.1.41\n",
        uav1 + "[groundstation]\nip = 192.168.1.40, , 192.168.1.41\n",
        uav1 + "[groundstation]\nip = 192.168.1.40, 192.168.1.40\n",
        uav1 + "[groundstation]\nip = 192.168.1.40, 224.0.0.1\n",
        uav1 + "[groundstation]\nip = 192.168.1.40, 127.0.0.1\n",
        uav1 + uav2 + "[groundstation]\nip = 192.168.1.40, 192.168.1.9\n",
        uav1 + "[groundstation]\nips = 192.168.1.40, 192.168.1.41\n",
    };
    for (const auto& invalid : invalid_profiles) {
        if (!write_profile(invalid) || plane::core::load_config(path, config, &first) || config.plane_id != "uav3" ||
            !config.pod_status_forward_enabled ||
            config.pod_status_forward_url != "serial:///dev/ttyS1:230400") {
            return 13;
        }
    }
    const std::string forward_base =
        "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n";
    const std::string invalid_forward_options[] = {
        "pod_status_forward_enabled = true\n",
        "pod_status_forward_enabled = 1\npod_status_forward_url = udp://192.168.1.56:9000\n",
        "pod_status_forward_enabled = True\npod_status_forward_url = udp://192.168.1.56:9000\n",
        "pod_status_forward_enabled = on\npod_status_forward_url = udp://192.168.1.56:9000\n",
        "pod_status_forward_enabled =\npod_status_forward_url = udp://192.168.1.56:9000\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = udp://192.168.1.56:0\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = udp://192.168.1.56:65536\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = udp://localhost:9000\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = udp://224.0.0.1:9000\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = udp://127.0.0.1:9000\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = serial://dev/ttyS1:230400\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = serial:///dev/ttyS1:12345\n",
        "pod_status_forward_enabled = true\npod_status_forward_url = tcp://192.168.1.56:9000\n",
    };
    for (const auto& invalid : invalid_forward_options) {
        if (!write_profile(forward_base + invalid) || plane::core::load_config(path, config, &first) ||
            config.plane_id != "uav3" || !config.pod_status_forward_enabled ||
            config.pod_status_forward_url != "serial:///dev/ttyS1:230400") {
            return 49;
        }
    }
    if (!write_profile(uav1 + "[groundstation]\nip =\n" + uav3) ||
        !plane::core::load_config(path, config, &first) || config.zenoh_connect != "tcp/192.168.1.102:7447") {
        return 25;
    }
    if (!write_profile(uav1 + "[groundstation]\nip =\n") || !plane::core::load_config(path, config, &first) ||
        config.zenoh_listen != "tcp/192.168.1.100:7447" || !config.zenoh_connect.empty()) {
        return 26;
    }
    const auto retained = config;
    std::filesystem::remove(cleanup.profile_path);
    if (plane::core::load_config(path, config, &first) || config.plane_id != retained.plane_id ||
        config.fc_udp_url != retained.fc_udp_url) {
        return 14;
    }
    for (const auto& content : {
             std::string("[system]\nlog_dir = changed\n"),
             std::string("[deployment]\n[system]\nlog_dir = changed\n"),
             std::string("[deployment]\nprofile =\n[system]\nlog_dir = changed\n"),
             std::string("[deployment]\nprofile = \t\n[system]\nlog_dir = changed\n"),
             std::string("[deployment]\nprofile = ") + cleanup.profile_path +
                 "\nprofile = " + cleanup.profile_path + '\n',
         }) {
        {
            std::ofstream file(path);
            file << content;
            if (!file) return 15;
        }
        if (plane::core::load_config(path, config, &first) || config.plane_id != retained.plane_id ||
            config.log_dir != retained.log_dir || config.fc_udp_url != retained.fc_udp_url ||
            config.bt_tick_period_s() != retained.bt_tick_period_s()) {
            return 16;
        }
    }
    if (!write_profile(uav1)) return 27;
    for (const auto* invalid : {"0", "-1", "5.5", "8Hz", "", "9999999999999999999"}) {
        auto options = default_options();
        options.pod_state_report_hz = invalid;
        if (!write_main("", options)) return 17;
        if (plane::core::load_config(path, config, &first) || config.pod_state_report_hz != 8) return 18;
    }
    auto tree_options = default_options();
    tree_options.tree_update_rate_hz = "40";
    if (!write_main("", tree_options)) return 23;
    if (!plane::core::load_config(path, config, &first) || config.bt_update_rate_hz != 40 ||
        config.bt_tick_period_s() != 0.025) {
        return 24;
    }
    for (const auto* invalid : {"0", "-1", "12.5", "20Hz", "", "9999999999999999999"}) {
        auto options = default_options();
        options.tree_update_rate_hz = invalid;
        if (!write_main("", options)) return 31;
        if (plane::core::load_config(path, config, &first) || config.bt_update_rate_hz != 40 ||
            config.bt_tick_period_s() != 0.025) {
            return 32;
        }
    }
    if (!write_main("[behavior_tree]\nmission_start_timeout_ms = 4500\n", tree_options) ||
        !plane::core::load_config(path, config, &first) || config.bt_mission_start_timeout_ms != 4500) {
        return 71;
    }
    for (const auto* invalid : {"0", "-100", "3.5", "3000ms", "", "9999999999999999999"}) {
        if (!write_main(std::string("[behavior_tree]\nmission_start_timeout_ms = ") + invalid + '\n', tree_options)) {
            return 72;
        }
        if (plane::core::load_config(path, config, &first) || config.bt_mission_start_timeout_ms != 4500) {
            return 73;
        }
    }
    if (!write_main("", tree_options) || !plane::core::load_config(path, config, &first) ||
        config.bt_mission_start_timeout_ms != 3000 || config.fc_telemetry_rate_hz != 30) {
        return 74;
    }
    if (!write_main("[flight_control]\ntelemetry_rate_hz = 50\n", tree_options) ||
        !plane::core::load_config(path, config, &first) || config.fc_telemetry_rate_hz != 50) {
        return 75;
    }
    for (const auto* invalid : {"0", "-10", "30.5", "30Hz", "", "9999999999999999999"}) {
        if (!write_main(std::string("[flight_control]\ntelemetry_rate_hz = ") + invalid + '\n', tree_options)) {
            return 76;
        }
        if (plane::core::load_config(path, config, &first) || config.fc_telemetry_rate_hz != 50) {
            return 77;
        }
    }
    if (!write_main("", tree_options) || !plane::core::load_config(path, config, &first) ||
        config.fc_telemetry_rate_hz != 30 || config.fc_high_rate_attitude_hz != 100 ||
        plane::core::effective_fc_attitude_rate_hz(config) != 30 ||
        config.anti_uav_guidance_mode != plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal ||
        config.e2e_auto_track_distance_m != 200.0 || config.e2e_timeout_ms != 300000 ||
        config.e2e_terminal_timeout_ms != 60000 || config.e2e_optical_loss_timeout_ms != 2000) {
        return 78;
    }
    if (!write_main("[flight_control]\nhigh_rate_attitude_hz = 120\n", tree_options) ||
        !plane::core::load_config(path, config, &first) || config.fc_high_rate_attitude_hz != 120 ||
        plane::core::effective_fc_attitude_rate_hz(config) != 30) {
        return 84;
    }
    for (const auto* invalid : {"0", "-10", "100.5", "100Hz", "", "9999999999999999999"}) {
        if (!write_main(std::string("[flight_control]\nhigh_rate_attitude_hz = ") + invalid + '\n', tree_options)) {
            return 85;
        }
        if (plane::core::load_config(path, config, &first) || config.fc_high_rate_attitude_hz != 120) {
            return 86;
        }
    }
    {
        plane::core::AppConfig rate_cfg;
        rate_cfg.fc_telemetry_rate_hz = 30;
        rate_cfg.fc_high_rate_attitude_hz = 120;
        rate_cfg.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal;
        if (plane::core::effective_fc_attitude_rate_hz(rate_cfg) != 30) return 87;
        for (const auto mode : {plane::core::AntiUavGuidanceMode::E2e, plane::core::AntiUavGuidanceMode::MidcourseE2e,
                                plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal}) {
            rate_cfg.anti_uav_guidance_mode = mode;
            if (plane::core::effective_fc_attitude_rate_hz(rate_cfg) != 120) return 88;
        }
        rate_cfg.fc_telemetry_rate_hz = 150;
        rate_cfg.fc_high_rate_attitude_hz = 80;
        for (const auto mode : {plane::core::AntiUavGuidanceMode::E2e, plane::core::AntiUavGuidanceMode::MidcourseE2e,
                                plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal}) {
            rate_cfg.anti_uav_guidance_mode = mode;
            if (plane::core::effective_fc_attitude_rate_hz(rate_cfg) != 150) return 89;
        }
    }

    // 校验 [anti-uav].guidance_mode 与 [e2e] 配置解析与非法值拦截。
    const std::string fake_e2e_ini = cleanup.seeker_dir + "/e2e_stub.ini";
    {
        std::ofstream out(fake_e2e_ini);
        out << "[e2e]\nseeker = aisheng-d75\n";
    }
    const std::string invalid_e2e_no_section = cleanup.seeker_dir + "/e2e_invalid.ini";
    {
        std::ofstream out(invalid_e2e_no_section);
        out << "{\"seeker\": \"aisheng-d75\"}\n";
    }
    const std::string valid_midcourse_e2e_extra =
        "[anti-uav]\nguidance_mode = midcourse_e2e\n[e2e]\nconfig_file = " + fake_e2e_ini + '\n';
    if (!write_main(valid_midcourse_e2e_extra, tree_options) || !plane::core::load_config(path, config, &first) ||
        config.anti_uav_guidance_mode != plane::core::AntiUavGuidanceMode::MidcourseE2e ||
        config.e2e_config_file != fake_e2e_ini) {
        return 78;
    }
    const std::string fake_terminal_dir = cleanup.seeker_dir + "/terminal_cfg";
    std::filesystem::create_directories(fake_terminal_dir);
    {
        std::ofstream out(fake_terminal_dir + "/terminal_strapdown.ini");
        out << "[terminal_algorithm]\nseeker_type = strapdown\n";
    }
    {
        std::ofstream out(fake_terminal_dir + "/terminal_two_axis_gimbal.ini");
        out << "[terminal_algorithm]\nseeker_type = two_axis_gimbal\n";
    }
    const std::string valid_midcourse_terminal_extra =
        "[anti-uav]\nguidance_mode = midcourse_onboard_terminal\n[onboard_terminal]\nconfig_dir = " +
        fake_terminal_dir + "\ncontrol_rate_hz = 50\ntimeout_ms = 45000\n";
    if (!write_main(valid_midcourse_terminal_extra, tree_options) ||
        !plane::core::load_config(path, config, &first) ||
        config.anti_uav_guidance_mode != plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal ||
        config.onboard_terminal_config_dir != fake_terminal_dir ||
        config.onboard_terminal_config_file != (fake_terminal_dir + "/terminal_strapdown.ini") ||
        config.onboard_terminal_control_rate_hz != 50 || config.onboard_terminal_timeout_ms != 45000) {
        return 83;
    }
    if (!write_profile(tcp_aisheng_profile) || !plane::core::load_config(path, config, &first) ||
        config.anti_uav_guidance_mode != plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal ||
        config.onboard_terminal_config_file != (fake_terminal_dir + "/terminal_two_axis_gimbal.ini")) {
        return 84;
    }
    const std::string unsupported_pod_profile =
        "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n"
        "pod_model = two_axis\n";
    if (!write_profile(unsupported_pod_profile) || plane::core::load_config(path, config, &first)) {
        return 85;
    }
    if (!write_profile(uav1)) return 86;
    const std::string valid_e2e_extra = "[anti-uav]\nguidance_mode = e2e\n[e2e]\nconfig_file = " + fake_e2e_ini +
                                        "\nauto_track_distance_m = 180.5\ntimeout_ms = 240000\n"
                                        "terminal_timeout_ms = 45000\noptical_loss_timeout_ms = 1500\n"
                                        "warmup_duration_ms = 1500\nv_max_m_s = 32.5\ngaze_assist_enable = false\n"
                                        "caged_pitch_deg = -45.0\n";
    if (!write_main(valid_e2e_extra, tree_options) || !plane::core::load_config(path, config, &first) ||
        config.anti_uav_guidance_mode != plane::core::AntiUavGuidanceMode::E2e ||
        config.e2e_config_file != fake_e2e_ini || config.e2e_auto_track_distance_m != 180.5 ||
        config.e2e_timeout_ms != 240000 || config.e2e_terminal_timeout_ms != 45000 ||
        config.e2e_optical_loss_timeout_ms != 1500 || config.e2e_warmup_duration_ms != 1500 ||
        config.e2e_v_max_m_s != 32.5 || config.e2e_gaze_assist_enable || config.e2e_caged_pitch_deg != -45.0) {
        return 79;
    }
    if (!write_main("[anti-uav]\nguidance_mode = e2e\n[e2e]\nconfig_file = " + invalid_e2e_no_section + '\n',
                    tree_options) ||
        plane::core::load_config(path, config, &first)) {
        return 79;
    }
    for (const auto* invalid_extra : {
             "[anti-uav]\nguidance_mode = midcourse\n",
             "[anti-uav]\nguidance_mode = midcourse_terminal\n",
             "[anti-uav]\nguidance_mode = e2e_check\n",
             "[anti-uav]\nguidance_mode = unknown\n",
             "[terminal_guidance]\nenter_on_handover = false\n",
             "[px4_terminal]\nenter_on_handover = false\n",
             "[terminal_alg]\nconfig_dir = lib\n",
             "[system]\nunknown_key = 1\n",
             "[e2e]\nauto_track_distance_m = 0\n",
             "[e2e]\nauto_track_distance_m = -10\n",
             "[e2e]\ntimeout_ms = 0\n",
             "[e2e]\ntimeout_ms = -1000\n",
             "[e2e]\nterminal_timeout_ms = 0\n",
             "[e2e]\nterminal_timeout_ms = -500\n",
             "[e2e]\noptical_loss_timeout_ms = 0\n",
             "[e2e]\noptical_loss_timeout_ms = -200\n",
             "[e2e]\nv_max_m_s = 10.0\n",
             "[e2e]\nv_max_m_s = 80.0\n",
             "[e2e]\ngaze_assist_enable = yes\n",
             "[e2e]\ncaged_pitch_deg = -100.0\n",
             "[anti-uav]\nguidance_mode = e2e\n[e2e]\nconfig_file = /nonexistent/path/e2e.ini\n",
             "[anti-uav]\nguidance_mode = e2e\n[e2e]\nconfig_file = /tmp\n",
             "[terminal_algorithm]\nseeker_type = strapdown\n",
             "[onboard_terminal]\nalgorithm_config_file = lib/terminal_strapdown.ini\n",
             "[onboard_terminal]\nconfig_dir = \n",
             "[onboard_terminal]\nconfig_dir = /nonexistent/terminal_dir\n",
             "[onboard_terminal]\ncontrol_rate_hz = 0\n",
             "[onboard_terminal]\ncontrol_rate_hz = 501\n",
             "[onboard_terminal]\ntimeout_ms = 0\n",
             "[system]\nsafe_height_m = 0\n",
             "[system]\nsafe_height_m = -1\n",
             "[system]\nsafe_height_m = nan\n",
             "[system]\nstate_report_period_ms = 0\n",
             "[communication]\nack_timeout_ms = 0\n",
             "[communication]\nack_max_retries = -1\n",
             "[communication]\nrx_queue_max = 0\n",
             "[flight_control]\nheartbeat_timeout_ms = 0\n",
             "[flight_control]\nroute_speed_m_s = 0\n",
             "[flight_control]\nroute_speed_m_s = inf\n",
             "[flight_control]\nsmooth_hover_enter_xy_speed_m_s = 0\n",
             "[flight_control]\nsmooth_hover_exit_xy_speed_m_s = 8.0\n",
             "[flight_control]\nsmooth_hover_exit_z_speed_m_s = 2.5\n",
             "[flight_control]\nsmooth_hover_enter_tilt_deg = 90.0\n",
             "[flight_control]\nsmooth_hover_exit_tilt_deg = 18.0\n",
             "[flight_control]\nsmooth_hover_settle_ms = -1\n",
             "[flight_control]\nsmooth_hover_decel_xy_m_s2 = 0\n",
             "[flight_control]\nsmooth_hover_decel_descent_m_s2 = -2\n",
             "[flight_control]\nsmooth_hover_decel_climb_m_s2 = 0\n",
             "[flight_control]\nsmooth_hover_decel_z_m_s2 = 4.0\n",
             "[flight_control]\nsmooth_hover_max_duration_ms = 0\n",
             "[flight_control]\nrc_smooth_takeover_enabled = yes\n",
             "[flight_control]\nrc_smooth_takeover_channel = 0\n",
             "[flight_control]\nrc_smooth_takeover_channel = 19\n",
             "[flight_control]\nrc_smooth_takeover_high_us = 2300\n",
             "[flight_control]\nrc_smooth_takeover_low_us = 700\n",
             "[flight_control]\nrc_smooth_takeover_high_us = 1500\nrc_smooth_takeover_low_us = 1500\n",
             "[flight_control]\nrc_smooth_takeover_high_us = 1400\nrc_smooth_takeover_low_us = 1600\n",
             "[flight_control]\nrc_smooth_takeover_debounce_ms = -1\n",
             "[behavior_tree]\nnode_timeout_ms = 0\n",
             "[behavior_tree]\nheight_adjust_tolerance_m = 0\n",
             "[behavior_tree]\nheight_adjust_tolerance_m = -0.1\n",
             "[safety]\nalert_voltage_threshold_v = -1\n",
             "[geofence]\nenabled = yes\n",
             "[geofence]\nmax_height_m = 0\n",
             "[geofence]\nmax_height_m = -10\n",
             "[geofence]\nmax_height_m = nan\n",
             "[geofence]\nmax_height_m = abc\n",
             "[geofence]\nunknown_key = 1\n",
             "[midcourse]\ninit_timeout_ms = 0\n",
             "[flight_control]\ngps_time_sync_enabled = maybe\n",
             "[flight_control]\ngps_time_sync_sock_path = relative/chrony.sock\n",
             "[flight_control]\ngps_time_sync_sock_path = /run/chrony/aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa.sock\n",
             "[flight_control]\ngps_time_sync_rate_hz = 0\n",
             "[flight_control]\ngps_time_sync_rate_hz = 11\n",
         }) {
        if (!write_main(invalid_extra, tree_options)) return 80;
        if (plane::core::load_config(path, config, &first) ||
            config.anti_uav_guidance_mode != plane::core::AntiUavGuidanceMode::E2e) {
            return 81;
        }
    }
    if (!write_main("[flight_control]\n"
                    "smooth_hover_enter_xy_speed_m_s = 6.5\n"
                    "smooth_hover_enter_z_speed_m_s = 2.5\n"
                    "smooth_hover_enter_tilt_deg = 18.0\n"
                    "smooth_hover_exit_xy_speed_m_s = 1.5\n"
                    "smooth_hover_exit_z_speed_m_s = 0.6\n"
                    "smooth_hover_exit_tilt_deg = 8.0\n"
                    "smooth_hover_settle_ms = 0\n"
                    "smooth_hover_decel_xy_m_s2 = 2.5\n"
                    "smooth_hover_decel_descent_m_s2 = 3.5\n"
                    "smooth_hover_decel_climb_m_s2 = 1.8\n"
                    "smooth_hover_max_duration_ms = 12000\n"
                    "rc_smooth_takeover_enabled = true\n"
                    "rc_smooth_takeover_channel = 8\n"
                    "rc_smooth_takeover_high_us = 1750\n"
                    "rc_smooth_takeover_low_us = 1250\n"
                    "rc_smooth_takeover_debounce_ms = 80\n"
                    "gps_time_sync_enabled = false\n"
                    "gps_time_sync_sock_path = /run/chrony/custom-gps.sock\n"
                    "gps_time_sync_rate_hz = 10\n",
                    tree_options) ||
        !plane::core::load_config(path, config, &first) ||
        config.fc_smooth_hover_enter_xy_speed_m_s != 6.5 ||
        config.fc_smooth_hover_enter_z_speed_m_s != 2.5 ||
        config.fc_smooth_hover_enter_tilt_deg != 18.0 ||
        config.fc_smooth_hover_exit_xy_speed_m_s != 1.5 ||
        config.fc_smooth_hover_exit_z_speed_m_s != 0.6 ||
        config.fc_smooth_hover_exit_tilt_deg != 8.0 ||
        config.fc_smooth_hover_settle_ms != 0 ||
        config.fc_smooth_hover_decel_xy_m_s2 != 2.5 ||
        config.fc_smooth_hover_decel_descent_m_s2 != 3.5 ||
        config.fc_smooth_hover_decel_climb_m_s2 != 1.8 ||
        config.fc_smooth_hover_max_duration_ms != 12000 ||
        !config.fc_rc_smooth_takeover_enabled ||
        config.fc_rc_smooth_takeover_channel != 8 ||
        config.fc_rc_smooth_takeover_high_us != 1750 ||
        config.fc_rc_smooth_takeover_low_us != 1250 ||
        config.fc_rc_smooth_takeover_debounce_ms != 80 ||
        config.fc_gps_time_sync_enabled ||
        config.fc_gps_time_sync_sock_path != "/run/chrony/custom-gps.sock" ||
        config.fc_gps_time_sync_rate_hz != 10) {
        return 83;
    }
    if (!write_main("", tree_options) || !plane::core::load_config(path, config, &first) ||
        config.fc_rc_smooth_takeover_enabled || config.fc_rc_smooth_takeover_channel != 7 ||
        config.fc_rc_smooth_takeover_high_us != 1700 || config.fc_rc_smooth_takeover_low_us != 1300 ||
        config.fc_rc_smooth_takeover_debounce_ms != 60 ||
        !config.fc_gps_time_sync_enabled ||
        config.fc_gps_time_sync_sock_path != "/run/chrony/plane-gps.sock" ||
        config.fc_gps_time_sync_rate_hz != 5 ||
        config.anti_uav_guidance_mode != plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal ||
        config.e2e_timeout_ms != 300000 || config.e2e_terminal_timeout_ms != 60000 ||
        config.e2e_optical_loss_timeout_ms != 2000 || !config.geofence_enabled ||
        config.geofence_max_height_m != 250.0) {
        return 82;
    }
    if (!write_main("[geofence]\nenabled = false\nmax_height_m = 180.5\n", tree_options) ||
        !plane::core::load_config(path, config, &first) || config.geofence_enabled ||
        config.geofence_max_height_m != 180.5) {
        return 84;
    }
    if (!write_main("", tree_options) || !plane::core::load_config(path, config, &first) ||
        !config.geofence_enabled || config.geofence_max_height_m != 250.0) {
        return 85;
    }
    for (const auto member : {&RequiredOptions::pod_state_report_hz, &RequiredOptions::tree_update_rate_hz,
                              &RequiredOptions::target_history_size, &RequiredOptions::target_timeout_ms}) {
        auto options = custom_options;
        options.pod_state_report_hz = "8";
        options.tree_update_rate_hz = "40";
        (options.*member).reset();
        if (!write_main("", options)) return 33;
        plane::core::AppConfig fresh;
        if (plane::core::load_config(path, fresh, &first) || fresh.pod_state_report_hz != 0 ||
            fresh.bt_update_rate_hz != 0 || fresh.midcourse_target_history_size != 0 ||
            fresh.midcourse_target_timeout_ms != 0) {
            return 34;
        }
        if (plane::core::load_config(path, config, &first) || config.pod_state_report_hz != 5 ||
            config.bt_update_rate_hz != 40 || config.midcourse_target_history_size != 20 ||
            config.midcourse_target_timeout_ms != 5000 || config.bt_tick_period_s() != 0.025) {
            return 35;
        }
    }
    return 0;
}
