#!/usr/bin/env python3

import argparse
import configparser
import dataclasses
import errno
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("fleetctl", ROOT / "tools" / "fleetctl.py")
assert SPEC and SPEC.loader
fleetctl = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = fleetctl
SPEC.loader.exec_module(fleetctl)


class FleetCtlTest(unittest.TestCase):
    def test_gcs_link_transition_sequence_requires_alternating_states(self):
        text = "\n".join(
            (
                "地面站链路状态: 已连接",
                "地面站链路状态: 已断开",
                "地面站链路状态: 已连接",
            )
        )
        transitions = fleetctl.gcs_link_transition_sequence(text)
        self.assertEqual(["已连接", "已断开", "已连接"], transitions)
        self.assertTrue(fleetctl.valid_gcs_link_transition_sequence(transitions))
        self.assertFalse(fleetctl.valid_gcs_link_transition_sequence([]))
        self.assertFalse(fleetctl.valid_gcs_link_transition_sequence(["已断开"]))
        self.assertFalse(fleetctl.valid_gcs_link_transition_sequence(["已连接", "已连接"]))

    def configuration(self, plane, main="", profile=None, fc_url="udpout://192.168.1.40:14580"):
        if profile is None:
            profile = (
                f"[{plane.plane_id}]\nboard_ip = {plane.host}\nfc_url = {fc_url}\n"
                "pod_model = jielian_a2416a\npod_video_url = rtsp://pod/live?a=1&b=2\n"
                "pod_control_url = udp://pod:8001\npod_status_forward_enabled = false\n"
            )
        main = "[deployment]\nprofile = config/profiles/site.ini\nseeker_config_dir = config/seekers\n" + main
        settings = fleetctl.deployment_settings("config/profiles/site.ini", profile, {plane.host})
        return fleetctl.PlaneConfiguration(main, "config/profiles/site.ini", profile, tuple(settings))

    def test_log_keys_keep_original_code_and_px4_names(self):
        sources = "\n".join(
            path.read_text(encoding="utf-8")
            for root in (ROOT / "src", ROOT / "tools" / "gcs_sim")
            for path in root.rglob("*")
            if path.suffix in {".cpp", ".h"}
        )
        for translated_key in (
            "最大水平速度米每秒=",
            "最大爬升速度米每秒=",
            "最大下降速度米每秒=",
            "最大水平加速度米每二次方秒=",
            "飞机ID=",
            "地面站ID=",
            "发送方ID=",
            "任务ID=",
            "航迹ID=",
            "时间戳毫秒=",
            "安全高度米=",
            "滚转角度=",
        ):
            self.assertNotIn(translated_key, sources)
        self.assertIn("MPC_XY_VEL_MAX={:.2f}", sources)
        self.assertIn("MPC_Z_VEL_MAX_UP={:.2f}", sources)
        self.assertIn("MPC_Z_VEL_MAX_DN={:.2f}", sources)
        self.assertIn("MPC_ACC_HOR_MAX={:.2f}", sources)
        self.assertNotIn("MidcourseLimits", sources)
        self.assertNotIn("midcourse_limits", sources)
        self.assertIn("FlightControlParams", sources)
        self.assertIn("飞控系统参数已缓存", sources)
        self.assertIn("[%^%l%$] [%t] %s:%# %v", sources)
        self.assertNotIn("[线程%t]", sources)

    def test_repository_default_sitl_uses_d65_platform_seeker(self):
        main = configparser.ConfigParser(interpolation=None)
        main.read(ROOT / fleetctl.PLANE_CONFIG, encoding="utf-8")
        profile_path = main["deployment"]["profile"]
        self.assertEqual(profile_path, "config/profiles/sitl_aisheng-d65.ini")
        self.assertEqual(main["anti-uav"]["guidance_mode"], "midcourse_px4_terminal")

        profile = configparser.ConfigParser(interpolation=None)
        profile.read(ROOT / profile_path, encoding="utf-8")
        for index in range(1, 5):
            entry = profile[f"uav{index}"]
            self.assertEqual(entry["pod_model"], "aisheng-d65")
            self.assertEqual(entry["fc_url"], f"udpout://192.168.1.56:{14579 + index}")
            self.assertEqual(entry["pod_control_url"], f"tcp://192.168.1.56:{8000 + index}")
            self.assertEqual(entry["pod_video_url"], f"rtsp://192.168.1.56:8554/aisheng_d65_{index}")
            self.assertEqual(entry["pod_status_forward_enabled"], "true")
            self.assertEqual(entry["pod_status_forward_url"], f"udp://192.168.1.56:{8999 + index}")

        fleet = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        self.assertEqual(fleet.simulator.start_command, "./start.sh --aircraft-model rocket_aisheng_d65")

    def test_repository_profiles_select_pod_status_forwarding_by_environment(self):
        sitl_expectations = (
            ("sitl_aisheng-d75.ini", "aisheng-d75", "tcp://192.168.1.56", 8000, "aisheng_d75", "true"),
            ("sitl_aisheng-d65.ini", "aisheng-d65", "tcp://192.168.1.56", 8000, "aisheng_d65", "true"),
            ("sitl_jielian_a2416a.ini", "jielian_a2416a", "tcp://192.168.1.56", 8000, "jielian_a2416a", "true"),
            ("sitl_zhongke_d80.ini", "zhongke_d80", "udp://192.168.1.56", 8879, "zhongke_d80", "true"),
            ("sitl_two_axis.ini", "two_axis", "udp://192.168.1.56", 8769, "two_axis_pod", "false"),
        )
        for filename, model, control_prefix, control_base, stream_prefix, forward_enabled in sitl_expectations:
            with self.subTest(filename=filename):
                profile = configparser.ConfigParser(interpolation=None)
                profile.read(ROOT / fleetctl.PROFILE_DIR / filename, encoding="utf-8")
                self.assertEqual(profile["groundstation"]["ip"], "192.168.1.40, 192.168.1.41")
                for index in range(1, 5):
                    entry = profile[f"uav{index}"]
                    self.assertEqual(entry["pod_model"], model)
                    self.assertEqual(entry["pod_control_url"], f"{control_prefix}:{control_base + index}")
                    self.assertEqual(entry["pod_video_url"], f"rtsp://192.168.1.56:8554/{stream_prefix}_{index}")
                    self.assertEqual(entry["pod_status_forward_enabled"], forward_enabled)
                    if forward_enabled == "true":
                        self.assertEqual(entry["pod_status_forward_url"], f"udp://192.168.1.56:{8999 + index}")
                    else:
                        self.assertEqual(entry["pod_status_forward_url"], "")

        real_profile = configparser.ConfigParser(interpolation=None)
        real_profile.read(ROOT / fleetctl.PROFILE_DIR / "real_test.ini", encoding="utf-8")
        self.assertEqual(real_profile["groundstation"]["ip"], "192.168.1.200, 192.168.1.220")
        self.assertEqual(real_profile["uav4"]["pod_model"], "jielian_a2416a")
        self.assertEqual(real_profile["uav4"]["pod_local_ip"], "192.168.8.123")
        self.assertEqual(real_profile["uav4"]["pod_control_url"], "tcp://192.168.8.2:8001")
        self.assertEqual(real_profile["uav4"]["pod_video_url"], "rtsp://192.168.8.2:554/H264Stream")
        for index in range(1, 5):
            self.assertEqual(real_profile[f"uav{index}"]["pod_status_forward_enabled"], "false")

        swarm_path = ROOT / fleetctl.PROFILE_DIR / "real_swarm.ini"
        swarm_text = swarm_path.read_text(encoding="utf-8")
        swarm_profile = configparser.ConfigParser(interpolation=None)
        swarm_profile.read_string(swarm_text)
        self.assertEqual(swarm_profile["groundstation"]["ip"], "192.168.1.200, 192.168.1.220")
        for index in range(1, 5):
            entry = swarm_profile[f"uav{index}"]
            board_ip = f"192.168.1.{100 + index}"
            self.assertEqual(entry["board_ip"], board_ip)
            self.assertEqual(entry["pod_local_ip"], f"192.168.8.{100 + index}")
            self.assertEqual(entry["fc_url"], "serial:///dev/ttyS1:230400")
            self.assertEqual(entry["pod_model"], "aisheng-d65")
            self.assertEqual(entry["pod_control_url"], f"tcp://192.168.8.{20 + index}:8001")
            self.assertEqual(entry["pod_video_url"], f"rtsp://192.168.8.{20 + index}:554/H264Stream")
            self.assertEqual(entry["pod_status_forward_enabled"], "false")
            self.assertEqual(entry["pod_status_forward_url"], "")
            settings = dict(
                (f"{section}.{key}", value)
                for section, key, value in fleetctl.deployment_settings(
                    "config/profiles/real_swarm.ini", swarm_text, {board_ip}
                )
            )
            self.assertEqual(settings["communication.zenoh_listen"], f"tcp/{board_ip}:7447")
            expected_peers = [
                f"tcp/192.168.1.{100 + peer}:7447" for peer in range(1, 5) if peer != index
            ]
            self.assertEqual(
                settings["communication.zenoh_connect"],
                ",".join(["tcp/192.168.1.200:7447", "tcp/192.168.1.220:7447", *expected_peers]),
            )

    def test_parse_dynamic_endpoints_by_uri_and_port(self):
        output = """
        vehicle B video: rtsp://192.168.1.56:8554/two
        任意文本 udpout://127.0.0.1:14581
        vehicle A udp://0.0.0.0:14580 extra
        video rtsp://192.168.1.56:8554/one
        """
        result = fleetctl.parse_endpoints(output, "192.168.1.56", (14580, 14581))
        self.assertEqual(
            result.flight_urls,
            ("udpout://192.168.1.56:14580", "udpout://192.168.1.56:14581"),
        )

    def test_parse_rejects_empty_duplicate_or_invalid_package_ports(self):
        for ports in ((), (14580, 14580), (0,), (65536,)):
            with self.subTest(ports=ports), self.assertRaises(fleetctl.FleetError):
                fleetctl.parse_endpoints("udpout://192.168.1.56:14580", "192.168.1.56", ports)

    def test_package_flight_ports_are_authoritative_over_sitl_output(self):
        listeners = """
        UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*
        UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*
        """
        ports = fleetctl.validate_flight_listeners((14580, 14581), listeners)
        result = fleetctl.parse_endpoints(
            "udpout://192.168.1.56:14680 udpout://192.168.1.56:14681",
            "192.168.1.56",
            ports,
        )
        self.assertEqual(
            result.flight_urls,
            ("udpout://192.168.1.56:14580", "udpout://192.168.1.56:14581"),
        )
        self.assertIn("udpout://192.168.1.56:14680", result.all_uris)

    def test_configured_flight_ports_must_be_listening(self):
        with self.assertRaises(fleetctl.FleetError):
            fleetctl.validate_flight_listeners((14580, 14581), "0.0.0.0:14580 ")

    def test_start_simulator_uses_package_ports_without_requiring_old_base_port(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        for port, start_count, expected_count in ((14580, None, 1), (14581, 2, 2)):
            with self.subTest(port=port), tempfile.TemporaryDirectory(prefix="fleet package ports ") as directory:
                remote = Mock()
                remote.stream.return_value = (0, "旧端点 udpout://192.168.1.56:14680\n吊舱 udp://192.168.1.56:8001\n")
                remote.run.return_value.stdout = f"UNCONN 0 0 0.0.0.0:{port} 0.0.0.0:*\n"
                endpoints = fleetctl.start_simulator(config, (port,), remote, Path(directory), start_count=start_count)
                self.assertEqual(endpoints.flight_urls, (f"udpout://192.168.1.56:{port}",))
                self.assertIn("udpout://192.168.1.56:14680", endpoints.all_uris)
                self.assertIn(f"-n {expected_count}", remote.stream.call_args.args[1])
                self.assertEqual(json.loads((Path(directory) / "endpoints.json").read_text())["flight_urls"], [f"udpout://192.168.1.56:{port}"])
                remote.run.assert_called_once_with(config.simulator, "ss -H -lun", timeout=15)

    def test_ini_update_preserves_other_sections(self):
        source = "[communication]\nplane_id = old\n\n[flight_control]\nudp_url = old\n"
        updated = fleetctl.set_ini_value(source, "communication", "plane_id", "uav2")
        self.assertIn("plane_id = uav2", updated)
        self.assertIn("[flight_control]\nudp_url = old", updated)

    def test_inventory_rejects_more_planes_than_declared(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        with self.assertRaises(fleetctl.FleetError):
            fleetctl.selected_planes(config, len(config.planes) + 1)

    def test_test_inventory_path_defaults_and_can_be_overridden(self):
        parser = fleetctl.build_parser()
        command = ["preflight", "--count", "1"]
        self.assertEqual(parser.parse_args(command).config, ROOT / "tests" / "fleet.ini")
        self.assertEqual(parser.parse_args(["--config", "site.ini", *command]).config, Path("site.ini"))

    def write_bundle(self, directory, plane, *, main=None, profile=None, fc_url="udpout://192.168.1.40:14580"):
        common = "[system]\nsafe_height_m = 20\nlog_dir = logs\n[camera]\npod_state_report_hz = 7\n"
        configuration = self.configuration(plane, common if main is None else main, profile=profile, fc_url=fc_url)
        bundle = Path(directory) / "bundle"
        (bundle / fleetctl.PROFILE_DIR).mkdir(parents=True)
        (bundle / fleetctl.SEEKER_DIR).mkdir(parents=True)
        (bundle / "config/e2e/config").mkdir(parents=True)
        (bundle / "config/e2e/models").mkdir(parents=True)
        (bundle / "lib").mkdir()
        for filename in ("plane", "runplane.sh", "stopplane.sh", "install-plane-service.sh", "README.md"):
            (bundle / filename).write_text("包内文件 " + filename, encoding="utf-8")
        for preset in (ROOT / fleetctl.PROFILE_DIR).glob("*.ini"):
            (bundle / fleetctl.PROFILE_DIR / preset.name).write_text("包内未选中预置 " + preset.name, encoding="utf-8")
        for seeker in fleetctl.COMMON_SEEKER_SOURCE_DIR.glob("*.ini"):
            (bundle / fleetctl.SEEKER_DIR / seeker.name).write_text(
                seeker.read_text(encoding="utf-8"), encoding="utf-8"
            )
        (bundle / "config/profiles/unused.ini").write_text("包内未选中预置", encoding="utf-8")
        (bundle / "config/zenoh.json5").write_text("{}", encoding="utf-8")
        (bundle / fleetctl.DEFAULT_E2E_CONFIG).write_text("[e2e]\nseeker = jielian_a2416a\n", encoding="utf-8")
        (bundle / "config/e2e/models/test.e2ewgt").write_bytes(b"test")
        (bundle / fleetctl.PLANE_CONFIG).write_text(configuration.main, encoding="utf-8")
        (bundle / configuration.profile_path).write_text(configuration.profile_text, encoding="utf-8")
        (bundle / "lib/test.so").write_text("包内动态库", encoding="utf-8")
        (bundle / fleetctl.DEFAULT_MIDCOURSE_CONFIG).write_text(
            "[midcourse_algorithm]\ncontrol_output_mode = Velocity\n", encoding="utf-8"
        )
        (bundle / fleetctl.DEFAULT_TERMINAL_CONFIG_DIR / fleetctl.TERMINAL_STRAPDOWN_INI).write_text(
            "[terminal_algorithm]\nseeker_type = strapdown\n", encoding="utf-8"
        )
        (bundle / fleetctl.DEFAULT_TERMINAL_CONFIG_DIR / fleetctl.TERMINAL_GIMBAL_INI).write_text(
            "[terminal_algorithm]\nseeker_type = two_axis_gimbal\n", encoding="utf-8"
        )
        return bundle

    def local_remote(self, addresses):
        remote = Mock()
        interfaces = [{"flags": ["UP"], "addr_info": [{"family": "inet", "local": address} for address in addresses]}]
        def run_local(_plane, script, **kwargs):
            if script == "ip -j -4 address show up":
                return subprocess.CompletedProcess([], 0, stdout=json.dumps(interfaces))
            return subprocess.run(["bash", "-c", script], text=True, capture_output=True, check=kwargs.get("check", True))
        def sync(_plane, source, destination, extra=()):
            subprocess.run(["rsync", "-a", *extra, str(source), destination], check=True, capture_output=True, text=True)
        remote.run.side_effect = run_local
        remote.rsync_to.side_effect = sync
        return remote

    def test_package_common_parameters_are_preserved_verbatim(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        main = "# 通用参数\n[system]\nsafe_height_m = 20\nlog_dir = logs\n[communication]\nack_timeout_ms = 800\n"
        configuration = self.configuration(plane, main)
        rendered = fleetctl.configure_plane(configuration, plane, "192.168.1.56")
        self.assertEqual(rendered.main, configuration.main)
        self.assertIn("fc_url = udpout://192.168.1.56:14580", rendered.profile_text)

    def test_fleet_environment_and_dependency_order(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        self.assertEqual(config.board_arch, "aarch64")
        self.assertEqual(config.board_os_version, "22.04")
        self.assertEqual(config.apt_bootstrap_packages, ())
        self.assertEqual(config.apt_packages, ("libzmq5", "chrony"))

    def test_configure_gps_time_sync_chrony_reuses_runplane_single_source_without_ntp(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        remote = Mock()
        fleetctl.configure_gps_time_sync_chrony(plane, remote)
        remote.run_sudo.assert_called_once()
        script = remote.run_sudo.call_args.args[1]
        self.assertIn("plane_chrony_configure --require firefly", script)
        self.assertIn("refclock SOCK ${plane_chrony_sock} refid PGPS poll 1 filter 10", script)
        self.assertIn("include ${plane_chrony_gps_conf}", script)
        self.assertIn("makestep 0.5 3", script)
        self.assertIn("rtcsync", script)
        self.assertNotIn("pool.ntp.org", script)

    def test_install_system_dependencies_only_configures_chrony_for_real_aircraft(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        plane = config.planes[0]
        remote = Mock()
        with patch.object(fleetctl, "configure_apt_proxy"), \
             patch.object(fleetctl, "missing_apt_packages", return_value=()), \
             patch.object(fleetctl, "configure_gps_time_sync_chrony") as configure_chrony:
            fleetctl.install_system_dependencies(config, plane, remote, configure_gps_chrony=False)
            configure_chrony.assert_not_called()
            fleetctl.install_system_dependencies(config, plane, remote, configure_gps_chrony=True)
            configure_chrony.assert_called_once_with(plane, remote)

    def test_verify_command_requires_run_id(self):
        parser = fleetctl.build_parser()
        with self.assertRaises(SystemExit):
            parser.parse_args(["verify", "--count", "2"])
        args = parser.parse_args(["verify", "--count", "2", "--run-id", "20261016-000000"])
        self.assertEqual(args.run_id, "20261016-000000")

    def test_peer_presence_uses_latest_event_across_duplicate_logs(self):
        planes = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[:2]
        online = "[2026-10-27 18:00:01.000] [info] 他机上线: uav2\n"
        offline = "[2026-10-27 18:00:02.000] [info] 他机下线: uav2\n"
        result = fleetctl.analyze_plane(planes[0], planes, online + offline + online)
        self.assertFalse(result.peer_online["uav2"])
        recovered = "[2026-10-27 18:00:03.000] [info] 他机上线: uav2\n"
        result = fleetctl.analyze_plane(planes[0], planes, recovered + online + offline)
        self.assertTrue(result.peer_online["uav2"])

    def test_old_run_cannot_satisfy_current_presence_check(self):
        planes = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[:2]
        text = (
            "[2026-10-27 17:00:00.000] [info] 他机上线: uav2\n"
            "[2026-10-27 17:00:01.000] [info] 飞控连接建立\n"
            "[2026-10-27 18:00:00.000] [info] plane 程序启动: version=0.1.0\n"
        )
        result = fleetctl.analyze_plane(planes[0], planes, text)
        self.assertFalse(result.peer_online["uav2"])
        self.assertFalse(result.flight_connected)

    def test_spdlog_error_level_is_detected(self):
        planes = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[:1]
        text = (
            "[2026-10-30 18:00:00.000] [info] plane 程序启动: version=0.1.0\n"
            "[2026-10-30 18:00:01.000] [error] 飞控连接失败\n"
        )
        result = fleetctl.analyze_plane(planes[0], planes, text)
        self.assertEqual(result.errors, ["[2026-10-30 18:00:01.000] [error] 飞控连接失败"])

    def test_presence_deployment_preserves_common_parameters_and_serial_profile(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[1]
        source = self.configuration(
            plane, "[system]\nsafe_height_m = 25\n[camera]\npod_state_report_hz = 7\n"
            "[midcourse]\nhandover_signal = following\n",
            fc_url="serial:///dev/test:230400",
        )
        result = fleetctl.configure_plane(source, plane, "192.168.1.56")
        self.assertEqual(result.profile_text, source.profile_text)
        self.assertIn("safe_height_m = 25", result.main)
        self.assertIn("pod_state_report_hz = 7", result.main)
        self.assertIn("handover_signal = following", result.main)
        self.assertIn("profile = config/profiles/site.ini", result.main)
        self.assertEqual(result.get("flight_control", "serial_device"), "/dev/test")
        self.assertEqual(result.get("flight_control", "serial_baud"), "230400")
        self.assertNotIn("serial_device", result.main)

    def test_presence_sitl_address_uses_inventory_host_and_preserves_port(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        plane = config.planes[1]
        base = self.configuration(plane, fc_url="udpout://192.168.1.40:14581")
        result = fleetctl.configure_plane(base, plane, config.simulator.host)
        self.assertIn("fc_url = udpout://192.168.1.56:14581", result.profile_text)
        self.assertNotIn("192.168.1.40", result.profile_text)
        self.assertNotIn("udp_url", result.main)
        listener = self.configuration(plane, fc_url="udpin://0.0.0.0:14581")
        result = fleetctl.configure_plane(listener, plane, config.simulator.host)
        self.assertIn("fc_url = udpin://0.0.0.0:14581", result.profile_text)

    def test_sitl_port_ranges_use_1458_and_keep_1428_compatibility(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        for port in (14580, 14589, 14280, 14289):
            with self.subTest(port=port):
                self.assertTrue(fleetctl.is_sitl_port(port))
                self.assertEqual(fleetctl.sitl_remote_port(f"udpout://192.168.1.40:{port}"), port)
        for port in (14030, 14039):
            with self.subTest(port=port):
                self.assertFalse(fleetctl.is_sitl_port(port))
                self.assertIsNone(fleetctl.sitl_remote_port(f"udpout://192.168.1.40:{port}"))
        base = self.configuration(config.planes[1], fc_url="udpout://192.168.1.40:14281")
        result = fleetctl.configure_plane(base, config.planes[1], config.simulator.host)
        self.assertIn("fc_url = udpout://192.168.1.56:14281", result.profile_text)

    def test_bundle_config_ignores_missing_empty_broken_and_legacy_board_configuration(self):
        inventory_plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        for old_config in (None, "", "broken old ini", "[deployment]\nprofile = /nonexistent/site.ini\n"):
            with self.subTest(old_config=old_config), tempfile.TemporaryDirectory(prefix="fleet source ") as directory:
                root = Path(directory)
                plane = dataclasses.replace(inventory_plane, runtime_dir=str(root / "runtime"))
                (Path(plane.runtime_dir) / "config").mkdir(parents=True)
                if old_config is not None:
                    (Path(plane.runtime_dir) / fleetctl.PLANE_CONFIG).write_text(old_config, encoding="utf-8")
                (Path(plane.runtime_dir) / "config/plane.conf").write_text("不应读取旧文件", encoding="utf-8")
                bundle = self.write_bundle(root, plane)
                remote = self.local_remote({plane.host})
                configuration = fleetctl.read_bundle_config(plane, remote, bundle)
                self.assertEqual(configuration.main, (bundle / fleetctl.PLANE_CONFIG).read_text())
                self.assertEqual(configuration.get("system", "safe_height_m"), "20")
                self.assertEqual(configuration.get("system", "board_ip"), plane.host)
                remote.run.assert_called_once_with(plane, "ip -j -4 address show up")
                remote.rsync_to.assert_not_called()

    def test_bundle_config_requires_actual_unique_board_match_and_inventory_identity(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        profile = (
            f"[uav1]\nboard_ip = {plane.host}\nfc_url = serial:///dev/ttyS0:115200\n"
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = udpout://192.168.1.56:14581\n"
        )
        with tempfile.TemporaryDirectory(prefix="fleet identity ") as directory:
            bundle = self.write_bundle(directory, plane, profile=profile)
            for addresses, expected in (({"192.168.1.200"}, "未匹配"), ({plane.host, "192.168.1.101"}, "多个飞机 ID"), ({"192.168.1.101"}, "与测试清单不一致")):
                with self.subTest(addresses=addresses), self.assertRaisesRegex(fleetctl.FleetError, expected):
                    fleetctl.read_bundle_config(plane, self.local_remote(addresses), bundle)
            dns_plane = dataclasses.replace(plane, host="uav1.local")
            configuration = fleetctl.read_bundle_config(dns_plane, self.local_remote({plane.host}), bundle)
            self.assertEqual(configuration.get("system", "board_ip"), plane.host)

    def test_bundle_profile_must_be_present_relative_and_within_package(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        with tempfile.TemporaryDirectory(prefix="fleet profile ") as directory:
            bundle = self.write_bundle(directory, plane)
            outside = Path(directory) / "outside.ini"
            outside.write_text((bundle / "config/profiles/site.ini").read_text(), encoding="utf-8")
            (bundle / "config/profiles/link.ini").symlink_to(outside)
            for value, expected in (("", "缺失或为空"), (str(outside), "包内相对路径"), ("../outside.ini", "超出运行包"), ("config/profiles/link.ini", "超出运行包"), ("missing.ini", "包内文件不存在"), (".", "包内文件不存在")):
                with self.subTest(value=value):
                    (bundle / fleetctl.PLANE_CONFIG).write_text(f"[deployment]\nprofile = {value}\n", encoding="utf-8")
                    remote = self.local_remote({plane.host})
                    with self.assertRaisesRegex(fleetctl.FleetError, expected):
                        fleetctl.read_bundle_config(plane, remote, bundle)
                    remote.run.assert_not_called()

    def test_profile_and_native_configuration_cannot_reference_preserved_logs(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        with tempfile.TemporaryDirectory(prefix="fleet reserved ") as directory:
            bundle = self.write_bundle(directory, plane)
            main = (bundle / fleetctl.PLANE_CONFIG).read_text()
            (bundle / "logs").mkdir()
            (bundle / "logs/site.ini").write_text((bundle / "config/profiles/site.ini").read_text(), encoding="utf-8")
            (bundle / "logs/zenoh.json5").write_text("{}", encoding="utf-8")
            (bundle / "config/profiles/loglink.ini").symlink_to(bundle / "logs/site.ini")
            for section, key, reference in (
                ("deployment", "profile", "logs/site.ini"),
                ("deployment", "profile", "config/../logs/site.ini"),
                ("deployment", "profile", "config/profiles/loglink.ini"),
                ("communication", "zenoh_config_file", "logs/zenoh.json5"),
                ("communication", "zenoh_config_file", "config/../logs/zenoh.json5"),
            ):
                with self.subTest(reference=reference):
                    (bundle / fleetctl.PLANE_CONFIG).write_text(fleetctl.set_ini_value(main, section, key, reference), encoding="utf-8")
                    remote = self.local_remote({plane.host})
                    with self.assertRaisesRegex(fleetctl.FleetError, "不得引用保留的 logs 目录"):
                        fleetctl.prepare_plane_deployment(plane, bundle, remote, Path(directory) / "run", "192.168.1.56")
                    remote.run.assert_not_called()
                    remote.rsync_to.assert_not_called()

    def test_native_configuration_reference_must_be_existing_package_file(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        with tempfile.TemporaryDirectory(prefix="fleet native ") as directory:
            bundle = self.write_bundle(directory, plane)
            main = (bundle / fleetctl.PLANE_CONFIG).read_text()
            outside = Path(directory) / "zenoh.json5"
            outside.write_text("{}", encoding="utf-8")
            for reference, expected in (("missing.json5", "包内文件不存在"), (str(outside), "包内相对路径"), ("../zenoh.json5", "超出运行包")):
                with self.subTest(reference=reference):
                    (bundle / fleetctl.PLANE_CONFIG).write_text(fleetctl.set_ini_value(main, "communication", "zenoh_config_file", reference), encoding="utf-8")
                    remote = self.local_remote({plane.host})
                    with self.assertRaisesRegex(fleetctl.FleetError, expected):
                        fleetctl.prepare_plane_deployment(plane, bundle, remote, Path(directory) / "run", "192.168.1.56")
                    remote.run.assert_not_called()
            (bundle / "config/zenoh.json5").unlink()
            self.assertIn("config/zenoh.json5", fleetctl.bundle_problems(bundle))
            (bundle / fleetctl.DEFAULT_MIDCOURSE_CONFIG).unlink()
            self.assertIn(fleetctl.DEFAULT_MIDCOURSE_CONFIG, fleetctl.bundle_problems(bundle))
            strapdown_rel = f"{fleetctl.DEFAULT_TERMINAL_CONFIG_DIR}/{fleetctl.TERMINAL_STRAPDOWN_INI}"
            gimbal_rel = f"{fleetctl.DEFAULT_TERMINAL_CONFIG_DIR}/{fleetctl.TERMINAL_GIMBAL_INI}"
            (bundle / strapdown_rel).unlink()
            self.assertIn(strapdown_rel, fleetctl.bundle_problems(bundle))
            (bundle / gimbal_rel).unlink()
            self.assertIn(gimbal_rel, fleetctl.bundle_problems(bundle))
            (bundle / "lib/test.so").unlink()
            self.assertIn("lib/（为空）", fleetctl.bundle_problems(bundle))

    def test_seeker_and_midcourse_ini_files_must_be_in_package(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        profile = f"[{plane.plane_id}]\nboard_ip = {plane.host}\nfc_url = udpout://192.168.1.56:14580\n"
        profile += "pod_model = aisheng-d75\n"
        with tempfile.TemporaryDirectory(prefix="fleet seeker ") as directory:
            bundle = self.write_bundle(directory, plane, profile=profile)
            remote = self.local_remote({plane.host})
            seeker_path = bundle / "config/seekers/aisheng-d75.ini"
            valid = "[seeker]\nmount_yaw_deg = 0\nmount_pitch_deg = 90\n"
            valid += ("az_min_deg = -60\naz_max_deg = 60\nel_min_deg = -80\nel_max_deg = 30\n"
                      "az_rate_max_deg_s = 60\nel_rate_max_deg_s = 60\nstate_timeout_s = 0.1\n")
            seeker_path.write_text(valid, encoding="utf-8")
            self.assertEqual(fleetctl.read_bundle_config(plane, remote, bundle).get("camera", "pod_model"),
                             "aisheng-d75")
            seeker_path.write_text("[aisheng-d75]\nmount_yaw_deg = 0\n", encoding="utf-8")
            with self.assertRaisesRegex(fleetctl.FleetError, "缺少 \\[seeker\\] 章节"):
                fleetctl.read_bundle_config(plane, remote, bundle)
            seeker_path.unlink()
            with self.assertRaisesRegex(fleetctl.FleetError, "包内文件不存在"):
                fleetctl.read_bundle_config(plane, remote, bundle)
            seeker_path.write_text(valid, encoding="utf-8")
            (bundle / fleetctl.DEFAULT_MIDCOURSE_CONFIG).write_text("[other]\n", encoding="utf-8")
            with self.assertRaisesRegex(fleetctl.FleetError, "缺少 \\[midcourse_algorithm\\] 章节"):
                fleetctl.read_bundle_config(plane, remote, bundle)

    def test_common_seeker_configs_match_profile_models(self):
        expected = {"aisheng-d75.ini", "aisheng-d65.ini", "zhongke_d80.ini", "jielian_a2416a.ini"}
        actual = {path.name for path in fleetctl.COMMON_SEEKER_SOURCE_DIR.glob("*.ini")}
        self.assertTrue(expected.issubset(actual))

        d75 = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#", ";"))
        d75.read(fleetctl.COMMON_SEEKER_SOURCE_DIR / "aisheng-d75.ini", encoding="utf-8")
        self.assertTrue(d75.has_section("seeker"))
        self.assertEqual(d75.getfloat("optics", "hfov_deg"), 38.0)
        self.assertEqual(d75.getfloat("optics", "vfov_deg"), 22.0)
        self.assertEqual(d75.getfloat("optics", "tele_hfov_deg"), 12.7)
        self.assertEqual(d75.getfloat("optics", "tele_vfov_deg"), 7.0)

        d65 = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#", ";"))
        d65.read(fleetctl.COMMON_SEEKER_SOURCE_DIR / "aisheng-d65.ini", encoding="utf-8")
        self.assertTrue(d65.has_section("seeker"))
        self.assertEqual(d65.getfloat("seeker", "mount_yaw_deg"), 0.0)
        self.assertEqual(d65.getfloat("seeker", "mount_pitch_deg"), 90.0)
        self.assertEqual(d65.getfloat("seeker", "az_min_deg"), -110.0)
        self.assertEqual(d65.getfloat("seeker", "az_max_deg"), 110.0)
        self.assertEqual(d65.getfloat("seeker", "el_min_deg"), -85.0)
        self.assertEqual(d65.getfloat("seeker", "el_max_deg"), 25.0)
        self.assertEqual(d65.getfloat("seeker", "az_rate_max_deg_s"), 60.0)
        self.assertEqual(d65.getfloat("seeker", "el_rate_max_deg_s"), 60.0)
        self.assertEqual(d65.getfloat("seeker", "state_timeout_s"), 0.1)
        self.assertEqual(d65.getfloat("optics", "hfov_deg"), 38.0)
        self.assertEqual(d65.getfloat("optics", "vfov_deg"), 22.0)
        self.assertEqual(d65.getfloat("optics", "tele_hfov_deg"), 12.7)
        self.assertEqual(d65.getfloat("optics", "tele_vfov_deg"), 7.0)

        d80 = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#", ";"))
        d80.read(fleetctl.COMMON_SEEKER_SOURCE_DIR / "zhongke_d80.ini", encoding="utf-8")
        self.assertTrue(d80.has_section("seeker"))
        self.assertEqual(d80.getfloat("optics", "hfov_deg"), 7.03)
        self.assertEqual(d80.getfloat("optics", "vfov_deg"), 3.95)

        jielian = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#", ";"))
        jielian.read(fleetctl.COMMON_SEEKER_SOURCE_DIR / "jielian_a2416a.ini", encoding="utf-8")
        self.assertTrue(jielian.has_section("seeker"))
        self.assertEqual(dict(jielian.items("seeker")), {})
        self.assertEqual(jielian.getfloat("optics", "hfov_deg"), 37.0)
        self.assertEqual(jielian.getfloat("optics", "vfov_deg"), 21.0)
        self.assertTrue(jielian.has_section("mount"))
        mount_pitch = jielian.getfloat("mount", "mount_pitch_deg")
        self.assertGreaterEqual(mount_pitch, 0.0)
        self.assertLessEqual(mount_pitch, 90.0)

    def test_jielian_mount_pitch_read_start_and_reuse_verification(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        jielian_sim = dataclasses.replace(
            config.simulator,
            start_command="./start.sh --aircraft-model rocket_jielian_a2416a",
        )
        jielian_config = dataclasses.replace(config, simulator=jielian_sim)
        plane = config.planes[0]

        with tempfile.TemporaryDirectory(prefix="fleet jielian pitch ") as directory:
            bundle = self.write_bundle(directory, plane)
            seeker_ini = bundle / "config/seekers/jielian_a2416a.ini"
            remote = self.local_remote([plane.host])

            seeker_ini.write_text("[seeker]\n[optics]\nhfov_deg = 37.0\nvfov_deg = 21.0\n[mount]\nmount_pitch_deg = 45.0\n", encoding="utf-8")
            loaded = fleetctl.read_bundle_config(plane, remote, bundle)
            self.assertEqual(loaded.jielian_mount_pitch_deg, 45.0)

            for bad_content, pattern in (
                ("[seeker]\n[optics]\nhfov_deg = 37.0\nvfov_deg = 21.0\n", "缺少 \\[mount\\]\\.mount_pitch_deg"),
                ("[seeker]\n[optics]\nhfov_deg = 37.0\nvfov_deg = 21.0\n[mount]\nmount_pitch_deg = -1\n", "超出合法范围"),
                ("[seeker]\n[optics]\nhfov_deg = 37.0\nvfov_deg = 21.0\n[mount]\nmount_pitch_deg = 95\n", "超出合法范围"),
                ("[seeker]\n[optics]\nhfov_deg = 37.0\nvfov_deg = 21.0\n[mount]\nmount_pitch_deg = abc\n", "不是有效数字"),
            ):
                seeker_ini.write_text(bad_content, encoding="utf-8")
                with self.assertRaisesRegex(fleetctl.FleetError, pattern):
                    fleetctl.read_bundle_config(plane, remote, bundle)

            # start_simulator 自动附带 --mount-pitch-deg
            sim_remote = Mock()
            sim_remote.stream.return_value = (0, "udpout://192.168.1.56:14580\n")
            sim_remote.run.return_value = Mock(stdout="UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\n")
            fleetctl.start_simulator(
                jielian_config, (14580,), sim_remote, Path(directory), start_count=1, mount_pitch_deg=45.0
            )
            self.assertIn("--mount-pitch-deg 45 -n 1", sim_remote.stream.call_args.args[1])

            # 机型不匹配或显式角度冲突直接拒绝
            with self.assertRaisesRegex(fleetctl.FleetError, "应为 rocket_jielian_a2416a"):
                fleetctl.start_simulator(
                    config, (14580,), sim_remote, Path(directory), start_count=1, mount_pitch_deg=45.0
                )
            conflict_config = dataclasses.replace(
                jielian_config,
                simulator=dataclasses.replace(
                    jielian_sim,
                    start_command="./start.sh --aircraft-model rocket_jielian_a2416a --mount-pitch-deg 90",
                ),
            )
            with self.assertRaisesRegex(fleetctl.FleetError, "不一致"):
                fleetctl.start_simulator(
                    conflict_config, (14580,), sim_remote, Path(directory), start_count=1, mount_pitch_deg=45.0
                )

            # 复用既有 SITL 核对运行中角度一致性
            profile = (
                f"[{plane.plane_id}]\nboard_ip = {plane.host}\nfc_url = udpout://192.168.1.56:14580\n"
                "pod_model = jielian_a2416a\npod_control_url = tcp://192.168.1.56:8001\n"
                "pod_status_forward_enabled = true\npod_status_forward_url = udp://192.168.1.56:9000\n"
            )
            cfg_45 = dataclasses.replace(self.configuration(plane, profile=profile), jielian_mount_pitch_deg=45.0)
            check_remote = Mock()

            def fake_run(_sim, command, **_kwargs):
                if command == "ss -uln":
                    return Mock(stdout="UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\nUNCONN 0 0 0.0.0.0:9000 0.0.0.0:*\n")
                if command == "ss -tln":
                    return Mock(stdout="LISTEN 0 128 0.0.0.0:8001 0.0.0.0:*\n")
                return Mock(stdout='{"aircraft_model": "rocket_jielian_a2416a", "mount_pitch_deg": "45"}\n')

            check_remote.run.side_effect = fake_run
            fleetctl.check_sitl_profile_listeners(jielian_config, (cfg_45,), check_remote)

            def fake_run_mismatch(_sim, command, **_kwargs):
                if command == "ss -uln":
                    return Mock(stdout="UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\nUNCONN 0 0 0.0.0.0:9000 0.0.0.0:*\n")
                if command == "ss -tln":
                    return Mock(stdout="LISTEN 0 128 0.0.0.0:8001 0.0.0.0:*\n")
                return Mock(stdout='{"aircraft_model": "rocket_jielian_a2416a", "mount_pitch_deg": "90.0"}\n')

            check_remote.run.side_effect = fake_run_mismatch
            with self.assertRaisesRegex(fleetctl.FleetError, "与运行包 config/seekers/jielian_a2416a.ini 配置的 45° 不一致"):
                fleetctl.check_sitl_profile_listeners(jielian_config, (cfg_45,), check_remote)

    def test_ensure_bundle_runs_package_dependency_check_before_returning(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        with tempfile.TemporaryDirectory(prefix="fleet deps ") as directory:
            root = Path(directory)
            source = self.write_bundle(root, plane)
            (root / "output").mkdir()
            bundle = root / "output/plane"
            source.rename(bundle)
            binary = bundle / "plane"
            binary.write_text("#!/bin/sh\nprintf '缺少测试运行库\\n' >&2\nexit 1\n", encoding="utf-8")
            binary.chmod(0o755)
            with patch.object(fleetctl, "ROOT", root):
                with self.assertRaisesRegex(fleetctl.FleetError, "依赖自检失败: 缺少测试运行库"):
                    fleetctl.ensure_bundle()
                binary.write_text("#!/bin/sh\n[ \"$1\" = '--deps-check' ]\n", encoding="utf-8")
                self.assertEqual(fleetctl.ensure_bundle(), bundle)
                with patch.object(fleetctl.subprocess, "run", side_effect=OSError(errno.ENOEXEC, "Exec format error")):
                    self.assertEqual(fleetctl.ensure_bundle(), bundle)

    def test_ensure_bundle_configures_arm64_outside_workspace(self):
        with tempfile.TemporaryDirectory(prefix="fleet build paths ") as directory:
            root = Path(directory) / "onboard"
            build_dir = Path(directory) / "build"
            bundle = root / "output/plane"
            with patch.object(fleetctl, "ROOT", root), \
                 patch.object(fleetctl, "BUILD_DIR", build_dir), \
                 patch.object(fleetctl, "bundle_problems", side_effect=[["缺少运行包"], []]), \
                 patch.object(fleetctl, "check_bundle_dependencies"), \
                 patch.object(fleetctl.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run:
                self.assertEqual(fleetctl.ensure_bundle(), bundle)
            self.assertEqual(run.call_count, 2)
            self.assertEqual(run.call_args_list[0].args[0], [
                "cmake", "-S", str(root), "-B", str(build_dir), "-DCMAKE_BUILD_TYPE=Release",
                "-DCMAKE_CXX_COMPILER=/usr/bin/aarch64-linux-gnu-g++",
            ])
            self.assertEqual(run.call_args_list[1].args[0], ["cmake", "--build", str(build_dir), "-j8"])

    def test_remote_dependency_check_runs_program_self_check(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        remote = Mock()
        remote.run.return_value = subprocess.CompletedProcess([], 0, stdout="依赖检查通过\n")
        fleetctl.check_remote_dependencies(plane, remote)
        script = remote.run.call_args.args[1]
        self.assertIn("./plane --deps-check", script)

    def test_profile_zenoh_endpoints_sort_peers_and_allow_optional_groundstation(self):
        local_ip = "192.168.1.100"
        single_aircraft = f"[uav1]\nboard_ip = {local_ip}\nfc_url = serial:///dev/ttyS0:115200\n"
        aircraft = single_aircraft + (
            "[uav2]\nboard_ip = 192.168.1.11\nfc_url = serial:///dev/ttyS0:115200\n"
            "[uav3]\nboard_ip = 192.168.1.2\nfc_url = serial:///dev/ttyS0:115200\n"
        )
        peers = "tcp/192.168.1.2:7447,tcp/192.168.1.11:7447"
        for groundstation, expected in (
            ("", peers),
            ("[groundstation]\nip =\n", peers),
            ("[groundstation]\nip = 192.168.1.200\n", f"tcp/192.168.1.200:7447,{peers}"),
            (
                "[groundstation]\nip = 192.168.1.220, 192.168.1.200\n",
                f"tcp/192.168.1.220:7447,tcp/192.168.1.200:7447,{peers}",
            ),
        ):
            with self.subTest(groundstation=groundstation):
                settings = fleetctl.deployment_settings(
                    "profile.ini", groundstation + aircraft, {local_ip}
                )
                self.assertIn(("communication", "zenoh_listen", f"tcp/{local_ip}:7447"), settings)
                self.assertIn(("communication", "zenoh_connect", expected), settings)

        only_one = fleetctl.deployment_settings(
            "profile.ini", single_aircraft, {local_ip}
        )
        self.assertIn(("communication", "zenoh_connect", ""), only_one)

        only_one_multi_gs = fleetctl.deployment_settings(
            "profile.ini",
            "[groundstation]\nip = 192.168.1.40,192.168.1.41\n" + single_aircraft,
            {local_ip},
        )
        self.assertIn(
            ("communication", "zenoh_connect", "tcp/192.168.1.40:7447,tcp/192.168.1.41:7447"),
            only_one_multi_gs,
        )

    def test_profile_zenoh_rejects_invalid_or_conflicting_groundstation(self):
        local_ip = "192.168.1.100"
        peer_ip = "192.168.1.101"
        aircraft = (
            f"[uav1]\nboard_ip = {local_ip}\nfc_url = serial:///dev/ttyS0:115200\n"
            f"[uav2]\nboard_ip = {peer_ip}\nfc_url = serial:///dev/ttyS0:115200\n"
        )
        for groundstation_ip in (
            "groundstation", "::1", "0.1.2.3", "127.0.0.1", "224.0.0.1", "240.0.0.1",
            "255.255.255.255", local_ip, peer_ip,
            "192.168.1.40,", ",192.168.1.41", "192.168.1.40, , 192.168.1.41",
            "192.168.1.40, 192.168.1.40", "192.168.1.40, 224.0.0.1",
            f"192.168.1.40, {peer_ip}",
        ):
            with self.subTest(groundstation_ip=groundstation_ip):
                text = aircraft + f"[groundstation]\nip = {groundstation_ip}\n"
                with self.assertRaisesRegex(fleetctl.FleetError, r"groundstation\.ip"):
                    fleetctl.deployment_settings("profile.ini", text, {local_ip})

        with self.assertRaisesRegex(fleetctl.FleetError, r"groundstation 不支持未知配置项"):
            fleetctl.deployment_settings(
                "profile.ini",
                aircraft + "[groundstation]\nips = 192.168.1.40, 192.168.1.41\n",
                {local_ip},
            )

    def test_metadata_configuration_uses_profile_and_preserves_other_aircraft(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        profile = (
            "# 现场机群\n[groundstation]\nip = 192.168.1.41\n"
            f"[uav1]\nboard_ip = {plane.host}\nfc_url = udpout://192.168.1.40:14580\n"
            "pod_local_ip = 192.168.2.100\n"
            "pod_video_url = rtsp://pod/live?a=1&b=2\npod_control_url = udp://pod:8001\n"
            "pod_status_forward_enabled = true\npod_status_forward_url = udp://192.168.1.40:9000\n"
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = serial:///dev/test:230400\n"
            "pod_model = zhongke_d80\npod_video_url = rtsp://second/live\n"
        )
        settings = fleetctl.deployment_settings(
            "config/profiles/site.ini", profile, {plane.host, "192.168.2.100"}
        )
        source = fleetctl.PlaneConfiguration(
            "[deployment]\nprofile = config/profiles/site.ini\n",
            "config/profiles/site.ini",
            profile,
            tuple(settings),
        )
        result = fleetctl.configure_plane(source, plane, "192.168.1.56")
        expected = profile.replace("udpout://192.168.1.40:14580", "udpout://192.168.1.56:14580")
        expected = expected.replace("udp://192.168.1.40:9000", "udp://192.168.1.56:9000")
        self.assertEqual(result.profile_text, expected)
        self.assertEqual(result.get("camera", "pod_local_ip"), "192.168.2.100")
        self.assertEqual(result.get("camera", "pod_video_url"), "rtsp://pod/live?a=1&b=2")
        self.assertEqual(result.get("camera", "pod_status_forward_enabled"), "true")
        self.assertEqual(result.get("camera", "pod_status_forward_url"), "udp://192.168.1.56:9000")
        self.assertEqual(result.get("system", "board_ip"), plane.host)
        self.assertEqual(result.get("communication", "zenoh_connect"), "tcp/192.168.1.41:7447,tcp/192.168.1.101:7447")
        self.assertNotIn("pod_video_url", result.main)

    def test_profile_validates_pod_status_forward_destination(self):
        local_ip = "192.168.1.100"

        def profile(options):
            return (
                f"[uav1]\nboard_ip = {local_ip}\nfc_url = serial:///dev/ttyS0:115200\n"
                f"{options}"
            )

        settings = fleetctl.deployment_settings(
            "profile.ini",
            profile(
                "pod_status_forward_enabled = true\n"
                "pod_status_forward_url = serial:///dev/ttyS7:230400\n"
            ),
            {local_ip},
        )
        self.assertIn(("camera", "pod_status_forward_enabled", "true"), settings)
        self.assertIn(("camera", "pod_status_forward_url", "serial:///dev/ttyS7:230400"), settings)

        disabled = fleetctl.deployment_settings(
            "profile.ini",
            profile("pod_status_forward_enabled = false\npod_status_forward_url = disabled-value\n"),
            {local_ip},
        )
        self.assertIn(("camera", "pod_status_forward_enabled", "false"), disabled)

        for enabled in ("", "1", "True", "on"):
            with self.subTest(enabled=enabled), self.assertRaisesRegex(
                fleetctl.FleetError, "pod_status_forward_enabled"
            ):
                fleetctl.deployment_settings(
                    "profile.ini", profile(f"pod_status_forward_enabled = {enabled}\n"), {local_ip}
                )

        invalid_urls = (
            "",
            "udp://simulator:9000",
            "udp://0.1.2.3:9000",
            "udp://127.0.0.1:9000",
            "udp://224.0.0.1:9000",
            "udp://192.168.1.56:0",
            "udp://192.168.1.56:65536",
            "serial://dev/ttyS7:230400",
            "serial:///dev/tty?S7:230400",
            "serial:///dev/ttyS7:12345",
            "tcp://192.168.1.56:9000",
        )
        for url in invalid_urls:
            with self.subTest(url=url), self.assertRaisesRegex(fleetctl.FleetError, "pod_status_forward_url"):
                fleetctl.deployment_settings(
                    "profile.ini",
                    profile(f"pod_status_forward_enabled = true\npod_status_forward_url = {url}\n"),
                    {local_ip},
                )

        unselected_invalid = profile("pod_status_forward_enabled = false\n") + (
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = serial:///dev/ttyS0:115200\n"
            "pod_status_forward_enabled = true\npod_status_forward_url = udp://simulator:9001\n"
        )
        with self.assertRaisesRegex(fleetctl.FleetError, "pod_status_forward_url"):
            fleetctl.deployment_settings("profile.ini", unselected_invalid, {local_ip})

    def test_optional_pod_local_ip_never_blocks_deployment(self):
        local_ip = "192.168.1.100"
        base = (
            "[groundstation]\nip = 192.168.1.200, 192.168.1.220\n"
            f"[uav1]\nboard_ip = {local_ip}\nfc_url = serial:///dev/ttyS0:115200\n"
            "{pod_local_ip}"
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = serial:///dev/ttyS0:115200\n"
            "{peer_pod_local_ip}"
        )
        cases = (
            ("missing", "", "", {local_ip}, ""),
            ("invalid", "pod_local_ip = invalid\n", "", {local_ip}, ""),
            ("not-local", "pod_local_ip = 192.168.2.100\n", "", {local_ip}, ""),
            ("board-conflict", f"pod_local_ip = {local_ip}\n", "", {local_ip}, ""),
            ("groundstation-conflict", "pod_local_ip = 192.168.1.220\n", "", {local_ip, "192.168.1.220"}, ""),
            (
                "duplicate",
                "pod_local_ip = 192.168.2.100\n",
                "pod_local_ip = 192.168.2.100\n",
                {local_ip, "192.168.2.100"},
                "",
            ),
        )
        for name, pod_local_ip, peer_pod_local_ip, addresses, expected in cases:
            with self.subTest(name=name):
                settings = fleetctl.deployment_settings(
                    "profile.ini",
                    base.format(pod_local_ip=pod_local_ip, peer_pod_local_ip=peer_pod_local_ip),
                    addresses,
                )
                self.assertIn(("camera", "pod_local_ip", expected), settings)

    def test_full_deployment_overwrites_all_configuration_and_removes_old_files_preserving_logs(self):
        inventory_plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        with tempfile.TemporaryDirectory(prefix="fleet full sync ") as directory:
            root = Path(directory)
            plane = dataclasses.replace(inventory_plane, runtime_dir=str(root / "runtime"))
            runtime = Path(plane.runtime_dir)
            (runtime / "config/profiles").mkdir(parents=True)
            (runtime / "logs/core").mkdir(parents=True)
            (runtime / fleetctl.PLANE_CONFIG).write_text("[system]\nsafe_height_m = 30\n", encoding="utf-8")
            (runtime / "config/profiles/site.ini").write_text("旧当前预置", encoding="utf-8")
            (runtime / "config/profiles/unused.ini").write_text("旧未选中预置", encoding="utf-8")
            old_files = ("config/plane.conf", "config/profiles/obsolete.ini", "old.tmp", "lib/obsolete.so")
            for name in old_files:
                (runtime / name).parent.mkdir(parents=True, exist_ok=True)
                (runtime / name).write_text("旧文件", encoding="utf-8")
            (runtime / "logs/plane.log").write_text("既有日志", encoding="utf-8")
            (runtime / "logs/core/core.keep").write_bytes(b"existing core")
            bundle = self.write_bundle(root, plane)
            (bundle / "logs/core").mkdir(parents=True)
            (bundle / "logs/plane.log").write_text("包内日志不可覆盖板端日志", encoding="utf-8")
            (bundle / "logs/core/from-package").write_bytes(b"must not upload")
            remote = self.local_remote({plane.host})
            run_dir = root / "run"
            run_dir.mkdir()
            deployment = fleetctl.prepare_plane_deployment(plane, bundle, remote, run_dir, "192.168.1.56")
            backup = Path(fleetctl.backup_plane_runtime(plane, remote, "test"))
            fleetctl.deploy_plane_bundle(plane, deployment, remote)
            self.assertEqual((runtime / fleetctl.PLANE_CONFIG).read_text(), (bundle / fleetctl.PLANE_CONFIG).read_text())
            self.assertIn("safe_height_m = 20", (runtime / fleetctl.PLANE_CONFIG).read_text())
            self.assertIn("fc_url = udpout://192.168.1.56:14580", (runtime / "config/profiles/site.ini").read_text())
            self.assertEqual((runtime / "config/profiles/unused.ini").read_text(), "包内未选中预置")
            for preset in (bundle / fleetctl.PROFILE_DIR).glob("*.ini"):
                if preset.name != "site.ini":
                    self.assertEqual((runtime / fleetctl.PROFILE_DIR / preset.name).read_bytes(), preset.read_bytes())
            for name in old_files:
                self.assertFalse((runtime / name).exists(), name)
            self.assertEqual((runtime / "logs/plane.log").read_text(), "既有日志")
            self.assertEqual((runtime / "logs/core/core.keep").read_bytes(), b"existing core")
            self.assertFalse((runtime / "logs/core/from-package").exists())
            self.assertIn("safe_height_m = 30", (backup / fleetctl.PLANE_CONFIG).read_text())
            self.assertEqual((bundle / "config/profiles/site.ini").read_text().count("192.168.1.40"), 1)
            self.assertEqual(remote.rsync_to.call_count, 1)
            self.assertEqual(remote.rsync_to.call_args.kwargs["extra"], ("--delete", "--exclude=/logs/"))

    def test_invalid_bundle_fails_preparation_before_remote_mutation(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        with tempfile.TemporaryDirectory(prefix="fleet invalid ") as directory:
            root = Path(directory)
            profile = f"[another-id]\nboard_ip = {plane.host}\nfc_url = serial:///dev/test:230400\n"
            bundle = self.write_bundle(root, plane, profile=profile)
            remote = self.local_remote({plane.host})
            with self.assertRaisesRegex(fleetctl.FleetError, "与测试清单不一致"):
                fleetctl.prepare_plane_deployment(plane, bundle, remote, root / "run", "192.168.1.56")
            remote.rsync_to.assert_not_called()
            self.assertFalse((root / "run").exists())
            (bundle / "plane").unlink()
            remote.reset_mock()
            with self.assertRaisesRegex(fleetctl.FleetError, "运行包不完整"):
                fleetctl.prepare_plane_deployment(plane, bundle, remote, root / "run", "192.168.1.56")
            remote.run.assert_not_called()

    def test_each_aircraft_gets_complete_isolated_package_directory(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        profile = (
            "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.40:14580\n"
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = udpout://192.168.1.40:14581\n"
        )
        with tempfile.TemporaryDirectory(prefix="fleet staged ") as directory:
            root = Path(directory)
            bundle = self.write_bundle(root, config.planes[0], profile=profile)
            run_dir = root / "run"
            run_dir.mkdir()
            deployments = [fleetctl.prepare_plane_deployment(plane, bundle, self.local_remote({plane.host}), run_dir, config.simulator.host) for plane in config.planes[:2]]
            self.assertNotEqual(deployments[0].directory, deployments[1].directory)
            for plane, deployment in zip(config.planes, deployments):
                self.assertEqual((deployment.directory / "config/profiles/unused.ini").read_text(), "包内未选中预置")
                self.assertEqual((deployment.directory / fleetctl.PLANE_CONFIG).read_bytes(), (bundle / fleetctl.PLANE_CONFIG).read_bytes())
                self.assertEqual(deployment.configuration.get("communication", "plane_id"), plane.plane_id)
                self.assertTrue((deployment.directory / "lib/test.so").is_file())
            self.assertEqual(deployments[0].configuration.get("flight_control", "udp_url"), "udpout://192.168.1.56:14580")
            self.assertEqual(deployments[1].configuration.get("flight_control", "udp_url"), "udpout://192.168.1.56:14581")
            self.assertEqual((bundle / "config/profiles/site.ini").read_text(), profile)

    def test_all_deployment_commands_reject_invalid_package_before_stopping_or_uploading(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        for command, count in (("test", 1), ("test-midcourse", 1), ("test-agent-info", 1), ("test-presence", 2)):
            with self.subTest(command=command), tempfile.TemporaryDirectory(prefix="fleet rejected ") as directory:
                temporary_root = Path(directory)
                (temporary_root / "build").mkdir()
                (temporary_root / "build/gcs_sim").touch()
                (temporary_root / "build/agent_info_test").touch()
                bundle = self.write_bundle(temporary_root, config.planes[0])
                (bundle / fleetctl.PLANE_CONFIG).write_text("[deployment]\nprofile = \n", encoding="utf-8")
                remote = self.local_remote({config.planes[0].host})
                args = fleetctl.build_parser().parse_args([command, "--count", str(count)])
                with patch.object(fleetctl, "ROOT", temporary_root), \
                     patch.object(fleetctl, "BUILD_DIR", temporary_root / "build"), \
                     patch.object(fleetctl, "LOG_DIR", temporary_root / "fleet-logs"), \
                     patch.object(fleetctl, "preflight"), \
                     patch.object(fleetctl, "ensure_bundle", return_value=bundle), \
                     patch.object(fleetctl, "stop_planes") as stop, \
                     patch.object(fleetctl, "backup_plane_runtime") as backup, \
                     patch.object(fleetctl, "deploy_plane_bundle") as upload:
                    function = getattr(fleetctl, "command_" + command.replace("-", "_"))
                    with self.assertRaisesRegex(fleetctl.FleetError, r"deployment\.profile"):
                        function(args, config, remote)
                stop.assert_not_called()
                backup.assert_not_called()
                upload.assert_not_called()
                remote.rsync_to.assert_not_called()
                self.assertFalse((temporary_root / "logs").exists())

    def test_all_deployment_commands_use_same_complete_prepared_package(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        profile = (
            "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.40:14580\n"
            "pod_model = aisheng-d75\npod_control_url = udp://192.168.1.40:8001\n"
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = udpout://192.168.1.40:14581\n"
            "pod_model = aisheng-d75\npod_control_url = udp://192.168.1.40:8002\n"
        )
        for command, count in (("test", 1), ("test-midcourse", 1), ("test-agent-info", 1), ("test-presence", 2)):
            with self.subTest(command=command), tempfile.TemporaryDirectory(prefix="fleet path ") as directory:
                temporary_root = Path(directory)
                (temporary_root / "build").mkdir()
                (temporary_root / "build/gcs_sim").touch()
                (temporary_root / "build/agent_info_test").touch()
                bundle = self.write_bundle(temporary_root, config.planes[0], profile=profile)
                remote = Mock()
                def network_information(plane, script, **kwargs):
                    if script == "ip -j -4 address show up":
                        output = json.dumps([{"flags": ["UP"], "addr_info": [{"family": "inet", "local": plane.host}]}])
                    else:
                        output = ""
                    return subprocess.CompletedProcess([], 0, stdout=output)
                remote.run.side_effect = network_information
                args = fleetctl.build_parser().parse_args([command, "--count", str(count)])
                endpoints = fleetctl.EndpointSet(("udpout://192.168.1.56:14580",), ())
                failure = fleetctl.FleetError("测试终止：已到达统一全量上传")
                log_dir = temporary_root / "fleet-logs"
                observed: list[Path] = []
                def verify_upload(_plane, deployment, _remote):
                    self.assertIsInstance(deployment, fleetctl.PlaneDeployment)
                    self.assertEqual(
                        (deployment.directory / fleetctl.PLANE_CONFIG).read_bytes(),
                        (bundle / fleetctl.PLANE_CONFIG).read_bytes(),
                    )
                    self.assertIn("safe_height_m = 20", deployment.configuration.main)
                    self.assertEqual((deployment.directory / "config/profiles/unused.ini").read_text(), "包内未选中预置")
                    self.assertTrue((deployment.directory / "lib/test.so").is_file())
                    self.assertEqual(len(list(deployment.directory.parent.glob("*.deployment"))), count)
                    self.assertFalse(deployment.directory.resolve().is_relative_to(log_dir.resolve()))
                    self.assertFalse(deployment.directory.resolve().is_relative_to(temporary_root.resolve()))
                    observed.append(deployment.directory)
                    raise failure

                with patch.object(fleetctl, "ROOT", temporary_root), \
                     patch.object(fleetctl, "BUILD_DIR", temporary_root / "build"), \
                     patch.object(fleetctl, "LOG_DIR", log_dir), \
                     patch.object(fleetctl, "preflight"), \
                     patch.object(fleetctl, "ensure_bundle", return_value=bundle), \
                     patch.object(fleetctl, "check_sitl_profile_listeners"), \
                     patch.object(fleetctl, "select_gcs_loopback_endpoint", return_value="tcp/127.0.0.1:35001"), \
                     patch.object(fleetctl, "backup_plane_runtime", return_value="/tmp/runtime.backup"), \
                     patch.object(fleetctl, "stop_planes") as stop, \
                     patch.object(fleetctl, "install_system_dependencies"), \
                     patch.object(fleetctl, "stop_simulator"), \
                     patch.object(fleetctl, "start_simulator", return_value=endpoints), \
                     patch.object(fleetctl, "deploy_plane_bundle", side_effect=verify_upload) as upload:
                    function = getattr(fleetctl, "command_" + command.replace("-", "_"))
                    with self.assertRaisesRegex(fleetctl.FleetError, "已到达统一全量上传"):
                        function(args, config, remote)
                stop.assert_called_once()
                upload.assert_called_once()
                self.assertEqual(len(observed), 1)
                self.assertFalse(observed[0].exists())
                self.assertFalse(observed[0].parent.exists())
                self.assertEqual(list(log_dir.glob("*/*.deployment")), [])
                self.assertFalse((temporary_root / "logs").exists())

    def test_multi_aircraft_duplicate_package_ports_fail_before_backup_or_stop(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        profile = (
            "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.40:14580\n"
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = udpout://192.168.1.40:14580\n"
        )
        with tempfile.TemporaryDirectory(prefix="fleet duplicate ports ") as directory:
            root = Path(directory)
            bundle = self.write_bundle(root, config.planes[0], profile=profile)
            remote = Mock()
            def network_information(plane, script, **kwargs):
                self.assertEqual(script, "ip -j -4 address show up")
                interfaces = [{"flags": ["UP"], "addr_info": [{"family": "inet", "local": plane.host}]}]
                return subprocess.CompletedProcess([], 0, stdout=json.dumps(interfaces))
            remote.run.side_effect = network_information
            args = fleetctl.build_parser().parse_args(["test", "--count", "2"])
            with patch.object(fleetctl, "ROOT", root), \
                 patch.object(fleetctl, "LOG_DIR", root / "fleet-logs"), \
                 patch.object(fleetctl, "preflight"), \
                 patch.object(fleetctl, "ensure_bundle", return_value=bundle), \
                 patch.object(fleetctl, "backup_plane_runtime") as backup, \
                 patch.object(fleetctl, "stop_planes") as stop, \
                 patch.object(fleetctl, "start_simulator") as simulator, \
                 patch.object(fleetctl, "deploy_plane_bundle") as upload:
                with self.assertRaisesRegex(fleetctl.FleetError, "端口重复"):
                    fleetctl.command_test(args, config, remote)
            backup.assert_not_called()
            stop.assert_not_called()
            simulator.assert_not_called()
            upload.assert_not_called()
            remote.rsync_to.assert_not_called()

    def test_test_command_only_starts_simulator_for_selected_package_sitl_connections(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        for use_sitl in (False, True):
            with self.subTest(use_sitl=use_sitl), tempfile.TemporaryDirectory(prefix="fleet simulator scope ") as directory:
                root = Path(directory)
                second_url = "udpout://192.168.1.40:14581" if use_sitl else "serial:///dev/ttyS0:230400"
                profile = (
                    "[uav1]\nboard_ip = 192.168.1.100\nfc_url = serial:///dev/ttyS0:230400\n"
                    f"[uav2]\nboard_ip = 192.168.1.101\nfc_url = {second_url}\n"
                )
                bundle = self.write_bundle(root, config.planes[0], profile=profile)
                remote = Mock()
                def network_information(plane, script, **kwargs):
                    self.assertEqual(script, "ip -j -4 address show up")
                    interfaces = [{"flags": ["UP"], "addr_info": [{"family": "inet", "local": plane.host}]}]
                    return subprocess.CompletedProcess([], 0, stdout=json.dumps(interfaces))
                remote.run.side_effect = network_information
                args = fleetctl.build_parser().parse_args(["test", "--count", "2"])
                with patch.object(fleetctl, "ROOT", root), \
                     patch.object(fleetctl, "LOG_DIR", root / "fleet-logs"), \
                     patch.object(fleetctl, "preflight"), \
                     patch.object(fleetctl, "ensure_bundle", return_value=bundle), \
                     patch.object(fleetctl, "backup_plane_runtime"), \
                     patch.object(fleetctl, "stop_planes"), \
                     patch.object(fleetctl, "install_system_dependencies"), \
                     patch.object(fleetctl, "stop_simulator") as stop_simulator, \
                     patch.object(fleetctl, "start_simulator") as start_simulator, \
                     patch.object(fleetctl, "deploy_plane_bundle", side_effect=fleetctl.FleetError("结束测试")):
                    with self.assertRaisesRegex(fleetctl.FleetError, "结束测试"):
                        fleetctl.command_test(args, config, remote)
                if use_sitl:
                    stop_simulator.assert_called_once()
                    self.assertEqual(start_simulator.call_args.args[1], [14581])
                    self.assertEqual(start_simulator.call_args.kwargs["aircraft_ids"], (2,))
                else:
                    stop_simulator.assert_not_called()
                    start_simulator.assert_not_called()

    def test_multi_plane_rendering_preserves_each_selected_profile_and_ports(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        profile = (
            "[groundstation]\nip = 192.168.1.41\n"
            "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.40:14580\n"
            "[uav2]\nboard_ip = 192.168.1.101\nfc_url = udpout://192.168.1.40:14581\n"
        )
        for plane, selected, untouched in (
            (config.planes[0], "udpout://192.168.1.40:14580", "udpout://192.168.1.40:14581"),
            (config.planes[1], "udpout://192.168.1.40:14581", "udpout://192.168.1.40:14580"),
        ):
            with self.subTest(plane=plane.plane_id):
                base = self.configuration(plane, "[system]\nsafe_height_m = 23\n", profile=profile)
                result = fleetctl.configure_plane(base, plane, config.simulator.host)
                self.assertEqual(result.profile_text, profile.replace(selected, selected.replace("192.168.1.40", "192.168.1.56")))
                self.assertIn(untouched, result.profile_text)
                self.assertIn("safe_height_m = 23", result.main)
                self.assertIn("profile = config/profiles/site.ini", result.main)
                self.assertEqual(result.get("communication", "plane_id"), plane.plane_id)

    def test_fresh_deployment_reads_bundle_using_actual_network_interfaces(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        remote = self.local_remote({plane.host})
        with tempfile.TemporaryDirectory(prefix="fleet repo bundle ") as directory:
            bundle = Path(directory) / "plane"
            (bundle / "lib").mkdir(parents=True)
            subprocess.run(["cp", "-a", str(ROOT / "config"), str(bundle / "config")], check=True)
            (bundle / fleetctl.SEEKER_DIR).mkdir(parents=True, exist_ok=True)
            for seeker in fleetctl.COMMON_SEEKER_SOURCE_DIR.glob("*.ini"):
                (bundle / fleetctl.SEEKER_DIR / seeker.name).write_text(
                    seeker.read_text(encoding="utf-8"), encoding="utf-8"
                )
            midcourse_ini = ROOT.parent / "algorithm" / "midcourse_alg" / "config" / "midcourse_algorithm.ini"
            (bundle / fleetctl.DEFAULT_MIDCOURSE_CONFIG).write_text(
                midcourse_ini.read_text(encoding="utf-8"), encoding="utf-8"
            )
            terminal_cfg_dir = ROOT.parent / "algorithm" / "terminal_alg" / "config"
            for ini_name in (fleetctl.TERMINAL_STRAPDOWN_INI, fleetctl.TERMINAL_GIMBAL_INI):
                (bundle / fleetctl.DEFAULT_TERMINAL_CONFIG_DIR / ini_name).write_text(
                    (terminal_cfg_dir / ini_name).read_text(encoding="utf-8"), encoding="utf-8"
                )
            e2e_config = ROOT.parent / "algorithm" / "e2e_alg" / "config" / "e2e.ini"
            (bundle / fleetctl.DEFAULT_E2E_CONFIG).parent.mkdir(parents=True)
            (bundle / fleetctl.DEFAULT_E2E_CONFIG).write_text(e2e_config.read_text(encoding="utf-8"), encoding="utf-8")
            configuration = fleetctl.read_bundle_config(plane, remote, bundle)
            remote.run.assert_called_once_with(plane, "ip -j -4 address show up")
            (bundle / fleetctl.DEFAULT_E2E_CONFIG).write_text("{\"seeker\": \"jielian_a2416a\"}\n", encoding="utf-8")
            with self.assertRaisesRegex(fleetctl.FleetError, "读取端到端算法参数文件失败|缺少 \\[e2e\\] 章节"):
                fleetctl.read_bundle_config(plane, remote, bundle)
        self.assertEqual(configuration.get("communication", "plane_id"), "uav1")
        self.assertEqual(configuration.get("system", "board_ip"), plane.host)
        self.assertTrue(configuration.profile_path)
        self.assertIn(f"profile = {configuration.profile_path}", configuration.main)

    def test_sitl_listener_check_uses_flight_pod_and_status_forward_profile_ports(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        def configuration(plane, fc_url, pod_control_url, forward_url):
            profile = (
                f"[{plane.plane_id}]\nboard_ip = {plane.host}\nfc_url = {fc_url}\n"
                f"pod_control_url = {pod_control_url}\n"
                f"pod_status_forward_enabled = true\npod_status_forward_url = {forward_url}\n"
            )
            return self.configuration(plane, profile=profile)

        configurations = (
            configuration(
                config.planes[0],
                "udpout://192.168.1.56:14580",
                "udp://192.168.1.56:8001",
                "udp://192.168.1.56:9000",
            ),
            configuration(
                config.planes[1],
                "udpout://192.168.1.56:14581",
                "udp://192.168.1.56:8002",
                "udp://192.168.1.56:9001",
            ),
        )
        remote = Mock()
        remote.run.return_value.stdout = (
            "UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:8001 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:8002 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:9000 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:9001 0.0.0.0:*\n"
        )
        fleetctl.check_sitl_profile_listeners(config, configurations, remote)
        remote.run.assert_called_once_with(config.simulator, "ss -uln")

        remote.run.return_value.stdout = (
            "UNCONN 0 0 0.0.0.0:8001 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:8002 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:9000 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:9001 0.0.0.0:*\n"
        )
        with self.assertRaisesRegex(fleetctl.FleetError, "未监听预置飞控 UDP 端口"):
            fleetctl.check_sitl_profile_listeners(config, configurations, remote)

        remote.run.return_value.stdout = (
            "UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:9000 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:9001 0.0.0.0:*\n"
        )
        with self.assertRaisesRegex(fleetctl.FleetError, "未监听预置吊舱 UDP 端口"):
            fleetctl.check_sitl_profile_listeners(config, configurations, remote)

        remote.run.return_value.stdout = (
            "UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:8001 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:8002 0.0.0.0:*\n"
        )
        with self.assertRaisesRegex(fleetctl.FleetError, "未监听预置导引头状态转发 UDP 端口"):
            fleetctl.check_sitl_profile_listeners(config, configurations, remote)

        remote.run.return_value.stdout = (
            "UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\n"
            "UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*\n"
        )
        fleetctl.check_sitl_profile_listeners(config, configurations, remote, check_camera=False)

    def test_sitl_listener_check_verifies_tcp_pod_ports(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)

        def configuration(plane, fc_url, pod_control_url, forward_url):
            profile = (
                f"[{plane.plane_id}]\nboard_ip = {plane.host}\nfc_url = {fc_url}\n"
                f"pod_control_url = {pod_control_url}\n"
                f"pod_status_forward_enabled = true\npod_status_forward_url = {forward_url}\n"
            )
            return self.configuration(plane, profile=profile)

        configurations = (
            configuration(
                config.planes[0],
                "udpout://192.168.1.56:14580",
                "tcp://192.168.1.56:8001",
                "udp://192.168.1.56:9000",
            ),
            configuration(
                config.planes[1],
                "udpout://192.168.1.56:14581",
                "tcp://192.168.1.56:8002",
                "udp://192.168.1.56:9001",
            ),
        )
        remote = Mock()

        def run_ss(_sim, command):
            result = Mock()
            if command == "ss -uln":
                result.stdout = (
                    "UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\n"
                    "UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*\n"
                    "UNCONN 0 0 0.0.0.0:9000 0.0.0.0:*\n"
                    "UNCONN 0 0 0.0.0.0:9001 0.0.0.0:*\n"
                )
            elif command == "ss -tln":
                result.stdout = (
                    "LISTEN 0 4 0.0.0.0:8001 0.0.0.0:*\n"
                    "LISTEN 0 4 0.0.0.0:8002 0.0.0.0:*\n"
                )
            else:
                raise AssertionError(f"unexpected command: {command}")
            return result

        remote.run.side_effect = run_ss
        fleetctl.check_sitl_profile_listeners(config, configurations, remote)
        self.assertEqual([call.args[1] for call in remote.run.call_args_list], ["ss -uln", "ss -tln"])

        remote.run.reset_mock()
        def run_missing_tcp(_sim, command):
            result = Mock()
            result.stdout = (
                "UNCONN 0 0 0.0.0.0:14580 0.0.0.0:*\n"
                "UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*\n"
                "UNCONN 0 0 0.0.0.0:9000 0.0.0.0:*\n"
                "UNCONN 0 0 0.0.0.0:9001 0.0.0.0:*\n"
                if command == "ss -uln"
                else "LISTEN 0 4 0.0.0.0:8001 0.0.0.0:*\n"
            )
            return result

        remote.run.side_effect = run_missing_tcp
        with self.assertRaisesRegex(fleetctl.FleetError, "未监听预置吊舱 TCP 端口"):
            fleetctl.check_sitl_profile_listeners(config, configurations, remote)

        remote.run.reset_mock()
        fleetctl.check_sitl_profile_listeners(config, configurations, remote, check_camera=False)
        self.assertEqual([call.args[1] for call in remote.run.call_args_list], ["ss -uln"])

        duplicate_tcp = (
            configurations[0],
            configuration(
                config.planes[1],
                "udpout://192.168.1.56:14581",
                "tcp://192.168.1.56:8001",
                "udp://192.168.1.56:9001",
            ),
        )
        remote.run.reset_mock()
        with self.assertRaisesRegex(fleetctl.FleetError, "吊舱 TCP 端口重复"):
            fleetctl.check_sitl_profile_listeners(config, duplicate_tcp, remote)
        remote.run.assert_not_called()

    def test_sitl_listener_check_skips_serial_and_disabled_status_forward_destination(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        remote = Mock()
        cases = (
            ("", "true", "serial:///dev/ttyS7:230400"),
            ("serial:///dev/ttyS0:230400", "false", "udp://192.168.1.56:9001"),
        )
        for index, (pod_control_url, forward_enabled, forward_url) in enumerate(cases):
            plane = config.planes[index]
            profile = (
                f"[{plane.plane_id}]\nboard_ip = {plane.host}\nfc_url = serial:///dev/test:230400\n"
                f"pod_control_url = {pod_control_url}\n"
                f"pod_status_forward_enabled = {forward_enabled}\n"
                f"pod_status_forward_url = {forward_url}\n"
            )
            configuration = self.configuration(plane, profile=profile)
            fleetctl.check_sitl_profile_listeners(config, (configuration,), remote)
        remote.run.assert_not_called()

    def test_sitl_listener_check_rejects_duplicate_and_conflicting_ports(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        remote = Mock()

        def configuration(plane, flight_port, pod_port, forward_port):
            profile = (
                f"[{plane.plane_id}]\nboard_ip = {plane.host}\n"
                f"fc_url = udpout://192.168.1.56:{flight_port}\n"
                f"pod_control_url = udp://192.168.1.56:{pod_port}\n"
                "pod_status_forward_enabled = true\n"
                f"pod_status_forward_url = udp://192.168.1.56:{forward_port}\n"
            )
            return self.configuration(plane, profile=profile)

        first = configuration(config.planes[0], 14580, 8001, 9000)
        duplicate_flight = configuration(config.planes[1], 14580, 8002, 9001)
        with self.assertRaisesRegex(fleetctl.FleetError, "端口重复"):
            fleetctl.check_sitl_profile_listeners(config, (first, duplicate_flight), remote)

        duplicate_pod = configuration(config.planes[1], 14581, 8001, 9001)
        with self.assertRaisesRegex(fleetctl.FleetError, "吊舱 UDP 端口重复"):
            fleetctl.check_sitl_profile_listeners(config, (first, duplicate_pod), remote)

        conflicting = configuration(config.planes[1], 14581, 14580, 9001)
        with self.assertRaisesRegex(fleetctl.FleetError, "飞控与吊舱 UDP 端口冲突"):
            fleetctl.check_sitl_profile_listeners(config, (first, conflicting), remote)

        duplicate_forward = configuration(config.planes[1], 14581, 8002, 9000)
        with self.assertRaisesRegex(fleetctl.FleetError, "状态转发 UDP 端口重复"):
            fleetctl.check_sitl_profile_listeners(config, (first, duplicate_forward), remote)

        forward_flight_conflict = configuration(config.planes[1], 14581, 8002, 14580)
        with self.assertRaisesRegex(fleetctl.FleetError, "飞控与导引头状态转发 UDP 端口冲突"):
            fleetctl.check_sitl_profile_listeners(config, (first, forward_flight_conflict), remote)

        forward_pod_conflict = configuration(config.planes[1], 14581, 8002, 8001)
        with self.assertRaisesRegex(fleetctl.FleetError, "吊舱与导引头状态转发 UDP 端口冲突"):
            fleetctl.check_sitl_profile_listeners(config, (first, forward_pod_conflict), remote)
        remote.run.assert_not_called()

    def test_auto_discovery_configuration_bypass_is_removed(self):
        with self.assertRaises(SystemExit):
            fleetctl.build_parser().parse_args(["test-presence", "--count", "2", "--auto-discovery"])

    def test_agent_info_rejects_multiple_boards_before_remote_actions(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        remote = Mock()
        with self.assertRaises(fleetctl.FleetError):
            fleetctl.command_test_agent_info(argparse.Namespace(count=2), config, remote)
        remote.run.assert_not_called()
        remote.rsync_to.assert_not_called()

    def test_agent_info_command_and_log_payloads(self):
        args = fleetctl.build_parser().parse_args(["test-agent-info", "--count", "1"])
        self.assertEqual(args.command, "test-agent-info")
        text = (
            '[info] 收到 AgentInfo: {"agentId":"uav1","agentType":"Vehicle"}\n'
            '[info] 收到 AgentInfo: {"agentId":"station-a","agentType":"GroundStation"}\n'
            '[info] AgentInfo 查询成功: {"agentId":"station-b","agentType":"GroundStation"}\n'
        )
        self.assertEqual(fleetctl.agent_info_log_payloads(text, "收到 AgentInfo"), [
            {"agentId": "uav1", "agentType": "Vehicle"},
            {"agentId": "station-a", "agentType": "GroundStation"},
        ])
        self.assertEqual(fleetctl.agent_info_log_payloads(text, "AgentInfo 查询成功"), [
            {"agentId": "station-b", "agentType": "GroundStation"},
        ])

    def test_agent_info_station_connections_use_explicit_ready_station_listener(self):
        plane_endpoint = "tcp/192.168.1.100:7447"
        station_endpoint = "tcp/127.0.0.1:35001"
        self.assertEqual(
            fleetctl.agent_info_transport_options("startup", plane_endpoint, station_endpoint),
            ["--listen", station_endpoint, "--connect", plane_endpoint],
        )
        self.assertEqual(
            fleetctl.agent_info_transport_options("station-online", plane_endpoint, station_endpoint),
            ["--listen", station_endpoint, "--connect", plane_endpoint],
        )
        self.assertEqual(
            fleetctl.agent_info_transport_options("second-station", plane_endpoint, station_endpoint, second_station=True),
            ["--connect", station_endpoint + "," + plane_endpoint],
        )
        self.assertEqual(
            fleetctl.agent_info_transport_options("station-reonline", plane_endpoint, station_endpoint),
            ["--listen", station_endpoint, "--connect", plane_endpoint],
        )
        self.assertEqual(
            fleetctl.midcourse_gcs_connect_options(plane_endpoint, "/home/firefly/plane/config/zenoh.json5"),
            ["--connect", plane_endpoint, "--zenoh-config", "/home/firefly/plane/config/zenoh.json5"],
        )
        self.assertEqual(
            fleetctl.midcourse_gcs_connect_options(plane_endpoint),
            ["--connect", plane_endpoint],
        )

    def test_agent_info_loopback_endpoint_is_chosen_on_selected_board(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        remote = Mock()
        remote.run.return_value.stdout = "35001\n"
        self.assertEqual(fleetctl.select_gcs_loopback_endpoint(plane, remote), "tcp/127.0.0.1:35001")
        self.assertEqual(remote.run.call_args.args[0], plane)
        self.assertIn("python3 -c", remote.run.call_args.args[1])
        for output in ("", "invalid", "0", "65536"):
            with self.subTest(output=output):
                remote.run.return_value.stdout = output
                with self.assertRaises(fleetctl.FleetError):
                    fleetctl.select_gcs_loopback_endpoint(plane, remote)

    def test_midcourse_rejects_multiple_boards_before_remote_actions(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        remote = Mock()
        with self.assertRaises(fleetctl.FleetError):
            fleetctl.command_test_midcourse(argparse.Namespace(count=2), config, remote)
        remote.run.assert_not_called()
        remote.rsync_to.assert_not_called()

    def test_midcourse_command_is_registered(self):
        args = fleetctl.build_parser().parse_args(["test-midcourse", "--count", "1"])
        self.assertEqual(args.command, "test-midcourse")
        self.assertEqual(args.count, 1)
        self.assertEqual(args.target_track_id, "")
        self.assertFalse(args.manual_task)
        self.assertFalse(args.sitl_auto_target)

    def test_midcourse_start_and_stop_use_distinct_control_senders(self):
        run_id = "20261201-120000"
        self.assertEqual(
            fleetctl.midcourse_control_sender(run_id, "start"),
            "fleet-midcourse-start-20261201-120000",
        )
        self.assertEqual(
            fleetctl.midcourse_control_sender(run_id, "stop"),
            "fleet-midcourse-stop-20261201-120000",
        )
        self.assertNotEqual(
            fleetctl.midcourse_control_sender(run_id, "start"),
            fleetctl.midcourse_control_sender(run_id, "stop"),
        )

    def midcourse_update_logs(self, interval_ms=500, count=12, target_updates=True):
        start = fleetctl.dt.datetime(2026, 11, 20, 12, 0, 0)
        lines = []
        for index in range(count):
            timestamp = start + fleetctl.dt.timedelta(milliseconds=index * interval_ms)
            prefix = timestamp.strftime("[%Y-%m-%d %H:%M:%S.%f]")[:-4] + "] [info] [1] "
            lines.append(prefix + "中制导算法 MidcourseAlgorithm::update 输入: vehicle={}\n")
            lines.append(prefix + "中制导算法 MidcourseAlgorithm::update 输出: 返回值=true output={} error=\n")
            if target_updates and index % 2 == 0:
                lines.append(prefix + "中制导算法 MidcourseAlgorithm::updateTarget 输入: measurement={}\n")
        return "".join(lines)

    def test_midcourse_accepts_initially_connected_system_without_connection_event(self):
        attached = "飞控系统已接入: system_id=1 connected=true\n"
        self.assertTrue(fleetctl.flight_system_connected(attached))
        self.assertTrue(fleetctl.flight_system_connected(
            attached.replace("true", "false") + "飞控连接建立\n"))
        for text in (
            "",
            "飞控连接建立\n",
            attached.replace("true", "false"),
            attached + "飞控连接异常\n",
            attached.replace("true", "trueish"),
        ):
            with self.subTest(text=text):
                self.assertFalse(fleetctl.flight_system_connected(text))

    def test_terminal_guidance_ready_matches_three_byte_status_log(self):
        self.assertTrue(fleetctl.terminal_guidance_ready(
            "[info] 末制导状态变化: ready=true ready_msg=0x0F "
            "ready_msg翻译=[目标已识别] state=NotStarted"
        ))
        self.assertTrue(fleetctl.terminal_guidance_ready(
            "[info] 末制导状态变化: ready=false ready_msg=0x08 "
            "ready_msg翻译=[目标未识别，飞机未解锁，高度条件未满足，遥控器打击开关已就绪] state=NotStarted"
        ))
        self.assertFalse(fleetctl.terminal_guidance_ready(
            "[info] 末制导状态变化: ready=true ready_msg=0x0F "
            "ready_msg翻译=[目标已识别] state=Striking"
        ))
        self.assertFalse(fleetctl.terminal_guidance_ready(
            "[info] 末制导状态变化: ready=true state=NotStarted"
        ))

    def test_midcourse_log_evidence_requires_five_seconds_of_pairs_and_target_updates(self):
        evidence = fleetctl.midcourse_log_evidence(self.midcourse_update_logs())
        self.assertEqual(evidence["window_ms"], 5000)
        self.assertEqual(evidence["update_pairs"], 11)
        self.assertEqual(evidence["intervals_ms"], [500] * 10)
        for text in (
            self.midcourse_update_logs(count=10),
            self.midcourse_update_logs(interval_ms=50),
            self.midcourse_update_logs(interval_ms=1000),
            self.midcourse_update_logs(target_updates=False),
        ):
            with self.subTest(text=text[:70]):
                self.assertIsNone(fleetctl.midcourse_log_evidence(text))

    def test_midcourse_log_evidence_rejects_unpaired_or_failed_output(self):
        text = self.midcourse_update_logs()
        for invalid in (
            text.replace("返回值=true", "返回值=false", 1),
            text.replace("MidcourseAlgorithm::update 输入:", "其他日志:", 1),
            text.replace("MidcourseAlgorithm::update 输出:", "其他日志:", 1),
        ):
            with self.subTest(text=invalid[:70]), self.assertRaises(fleetctl.FleetError):
                fleetctl.midcourse_log_evidence(invalid)

    def test_midcourse_timeout_evidence_requires_matching_track_threshold_and_strict_timeout(self):
        text = "中制导目标雷达信息超时: trackId=target 未更新时长=5001毫秒 target_timeout_ms=5000（目标更新中断）"
        self.assertEqual(
            fleetctl.midcourse_timeout_evidence(text, "target", 5000),
            {"track_id": "target", "age_ms": 5001, "target_timeout_ms": 5000},
        )
        self.assertIsNone(fleetctl.midcourse_timeout_evidence("任务正常运行", "target", 5000))
        for invalid in (
            text.replace("trackId=target", "trackId=other"),
            text.replace("target_timeout_ms=5000", "target_timeout_ms=4000"),
            text.replace("5001毫秒", "5000毫秒"),
            text.replace("5001毫秒", "4999毫秒"),
            text.replace("未更新时长=5001毫秒 ", ""),
            text + "\n中制导目标雷达信息超时: trackId=target",
        ):
            with self.subTest(text=invalid), self.assertRaises(fleetctl.FleetError):
                fleetctl.midcourse_timeout_evidence(invalid, "target", 5000)

    def test_midcourse_gimbal_evidence_requires_pairs_and_angle_track_command(self):
        text = "\n".join((
            "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={} gimbal_state={}",
            "中制导算法 MidcourseAlgorithm::updateGimbal 输出: 返回值=true "
            "output={mode=Hold az_rad=0.00 el_rad=0.00} pod_angles=nullopt error=",
            "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={} gimbal_state={}",
            "中制导算法 MidcourseAlgorithm::updateGimbal 输出: 返回值=true "
            "output={mode=AngleTrack az_rad=0.52 el_rad=-0.79} "
            "pod_angles={yaw_deg=30.00 pitch_deg=-45.00} error=",
        ))
        self.assertEqual(fleetctl.midcourse_gimbal_evidence(text), {"pairs": 2, "angle_tracks": 1})
        self.assertIsNone(fleetctl.midcourse_gimbal_evidence(text.splitlines()[0]))
        with self.assertRaisesRegex(fleetctl.FleetError, "未配对输出"):
            fleetctl.midcourse_gimbal_evidence(text.splitlines()[-1])

    def test_midcourse_handover_evidence_requires_order_and_real_pod_state_round_trip(self):
        def build_log(signal: str) -> str:
            return "\n".join((
                "AntiUav 任务已创建: taskId=task-1 targetTrackId=<自动>",
                "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={} gimbal_state={}",
                "中制导算法 MidcourseAlgorithm::updateGimbal 输出: 返回值=true "
                "output={mode=AngleTrack az_rad=0.52 el_rad=-0.79} "
                "pod_angles={yaw_deg=30.00 pitch_deg=-45.00} error=",
                f"MidcourseAlgorithm::update 输出: 返回值=true output={{{signal}=true}}",
                f"中制导已具备交接: handover_signal={signal}",
                "中制导已请求导引头自动锁定",
                "导引头自动锁定触发拍中制导设定值已下发",
                "任务请求吊舱自动锁定状态: pod_model=aisheng-d65 enabled=true",
                f"中末制导交班条件满足: {signal}=true ready=true state=NotStarted",
                "中制导设定值重发已停止，保持飞控当前 Offboard 模式等待末制导接管",
                "末制导 Start 已首次下发",
                "任务吊舱自动锁定状态已确认: pod_model=aisheng-d65 enabled=true",
                "末制导已进入打击状态: state=Striking",
                "末制导 Stop 已下发，等待飞控复位至 NotStarted",
                "任务请求吊舱自动锁定状态: pod_model=aisheng-d65 enabled=false",
                "任务吊舱自动锁定状态已确认: pod_model=aisheng-d65 enabled=false",
            ))

        plane_text = build_log("handover_ready")
        following_text = build_log("following")
        payload = lambda enabled: json.dumps({
            "planeId": "uav1", "connected": True,
            "fields": {"自动锁定已启用": enabled},
        }, ensure_ascii=False)
        gcs_text = f"收到 PodState: {payload(False)}\n收到 PodState: {payload(True)}\n收到 PodState: {payload(False)}\n"
        evidence = fleetctl.midcourse_handover_evidence(plane_text, gcs_text)
        self.assertIsNotNone(evidence)
        self.assertTrue(evidence["locked_pod_state"]["fields"]["自动锁定已启用"])
        self.assertEqual(evidence["gimbal"], {"pairs": 1, "angle_tracks": 1})
        self.assertIsNotNone(fleetctl.midcourse_handover_evidence(following_text, gcs_text, "following"))
        self.assertIsNone(fleetctl.midcourse_handover_evidence(following_text, gcs_text, "handover_ready"))
        self.assertIsNone(fleetctl.midcourse_handover_evidence(plane_text, gcs_text, "following"))
        cleanup = fleetctl.midcourse_cleanup_evidence(plane_text, gcs_text)
        self.assertIsNotNone(cleanup)
        self.assertFalse(cleanup["unlocked_pod_state"]["fields"]["自动锁定已启用"])
        self.assertEqual(fleetctl.anti_uav_task_log("old\n" + plane_text, "task-1"), plane_text)
        self.assertIsNone(fleetctl.midcourse_handover_evidence(
            plane_text.replace("导引头自动锁定触发拍中制导设定值已下发", "其他日志"), gcs_text))
        self.assertIsNone(fleetctl.midcourse_handover_evidence(
            plane_text.replace("中制导已具备交接: handover_signal=handover_ready", "其他日志"), gcs_text))
        late_dispatch_text = plane_text.replace(
            "任务请求吊舱自动锁定状态: pod_model=aisheng-d65 enabled=true\n",
            "").replace(
                "末制导 Start 已首次下发",
                "末制导 Start 已首次下发\n任务请求吊舱自动锁定状态: pod_model=aisheng-d65 enabled=true")
        self.assertIsNotNone(fleetctl.midcourse_handover_evidence(late_dispatch_text, gcs_text))
        self.assertIsNone(fleetctl.midcourse_handover_evidence(
            plane_text.replace(
                "MidcourseAlgorithm::update 输出: 返回值=true output={handover_ready=true}",
                "MidcourseAlgorithm::update 输出: 返回值=true output={handover_ready=true}\n"
                "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={} gimbal_state={}"),
            gcs_text))
        reacquire_text = plane_text.replace(
            "中末制导交班条件满足: handover_ready=true ready=true state=NotStarted",
            "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={} gimbal_state={}\n"
            "中制导算法 MidcourseAlgorithm::updateGimbal 输出: 返回值=true "
            "output={mode=AngleTrack az_rad=0.10 el_rad=-0.20} "
            "pod_angles={yaw_deg=5.73 pitch_deg=-11.46} error=\n"
            "中末制导交班条件满足: handover_ready=true ready=true state=NotStarted")
        reacquire_evidence = fleetctl.midcourse_handover_evidence(reacquire_text, gcs_text)
        self.assertIsNotNone(reacquire_evidence)
        self.assertEqual(reacquire_evidence["gimbal"], {"pairs": 2, "angle_tracks": 2})
        self.assertIsNone(fleetctl.midcourse_handover_evidence(
            plane_text.replace(
                "末制导 Start 已首次下发",
                "末制导 Start 已首次下发\n"
                "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={} gimbal_state={}"),
            gcs_text))

    def test_manual_midcourse_only_observes_user_task_without_control_or_radar_publication(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        plane = config.planes[0]
        args = fleetctl.build_parser().parse_args(["test-midcourse", "--count", "1", "--manual-task"])
        state = {"ready": False, "pause": False}
        base = (
            "Zenoh 已上线\n飞控系统已接入: system_id=1 connected=true\n"
            "收到有效吊舱遥测: pod_model=jielian_a2416a\n"
        )
        running = (
            "行为树结构: currentBehaviorTree=AntiUav\n"
            "AntiUav 任务已创建: taskId=user-task targetTrackId=target\n"
            "中制导会话启动\n中制导初始化完成: trackId=target history_size=30\n"
            "中制导算法 MidcourseAlgorithm::update 输出: 返回值=true "
            "output={command={mode=Velocity value=VelocityCommand{}}} error=\n"
            "中制导算法首次增量量测更新\n"
        ) + self.midcourse_update_logs()
        failure = (
            "中制导目标雷达信息超时: trackId=target 未更新时长=5001毫秒 target_timeout_ms=5000（目标更新中断）\n"
            "Offboard 停止\n行为树结束: currentBehaviorTree=AntiUav status=Failed\n"
        )
        remote = Mock()

        def observe(plane, script, **kwargs):
            if "cat " in script and "plane.stdout.log" in script:
                output = base + (running if state["ready"] else "") + (failure if state["pause"] else "")
            elif "cat " in script and "/gcs.log" in script:
                output = (
                    f"收到飞机状态: planeId={plane.plane_id} fcLinkState=connected inair=true "
                    "flightMode=Offboard voltage_v=24.00 geoPos.latitude=-30.123457 geoPos.longitude=120.000000 "
                    "geoPos.height=20.0 geoPos.altitude=100.0\n"
                )
                if state["pause"]:
                    output += "收到任务状态: taskId=user-task status=Failed currentNode=Midcourse\n"
            else:
                output = ""
            return subprocess.CompletedProcess([], 0, stdout=output)

        def displayed(*values, **kwargs):
            text = " ".join(str(value) for value in values)
            if "环境已就绪，可以开始下发反无任务。" in text:
                state["ready"] = True
            if "正常运行验证完成，请暂停" in text:
                state["pause"] = True

        remote.run.side_effect = observe
        with tempfile.TemporaryDirectory(prefix="fleet manual ") as directory:
            root = Path(directory)
            (root / "build").mkdir()
            (root / "build/gcs_sim").touch()
            deployment = fleetctl.PlaneDeployment(
                root / "prepared",
                self.configuration(plane, "[midcourse]\ntarget_history_size = 30\n"),
            )
            log_dir = root / "fleet-logs"
            with patch.object(fleetctl, "ROOT", root), \
                 patch.object(fleetctl, "BUILD_DIR", root / "build"), \
                 patch.object(fleetctl, "LOG_DIR", log_dir), \
                 patch.object(fleetctl, "preflight") as preflight, \
                 patch.object(fleetctl, "ensure_bundle", return_value=root / "bundle"), \
                 patch.object(fleetctl, "prepare_plane_deployment", return_value=deployment), \
                 patch.object(fleetctl, "check_sitl_profile_listeners") as listener_check, \
                 patch.object(fleetctl, "backup_plane_runtime", return_value="/tmp/backup"), \
                 patch.object(fleetctl, "stop_planes"), \
                 patch.object(fleetctl, "deploy_plane_bundle"), \
                 patch.object(fleetctl, "check_remote_dependencies"), \
                 patch.object(fleetctl, "start_plane"), \
                 patch.object(fleetctl, "stop_simulator") as stop_simulator, \
                 patch.object(fleetctl, "start_simulator") as start_simulator, \
                 patch("builtins.print", side_effect=displayed):
                self.assertEqual(fleetctl.command_test_midcourse(args, config, remote), 0)
            preflight.assert_called_once_with(config, (plane,), remote, include_simulator=False)
            listener_check.assert_called_once_with(config, (deployment.configuration,), remote)
            stop_simulator.assert_not_called()
            start_simulator.assert_not_called()
            report_path, = log_dir.glob("*/midcourse-report.json")
            self.assertFalse((root / "logs").exists())
            report = json.loads(report_path.read_text())
            self.assertEqual(report["status"], "passed")
            self.assertEqual(report["task_id"], "user-task")
            self.assertEqual(report["target_track_id"], "target")
            self.assertEqual(report["target_timeout_ms"], 5000)
            self.assertEqual(report["target_history_size"], 30)
            self.assertEqual(report["timeout_evidence"],
                             {"track_id": "target", "age_ms": 5001, "target_timeout_ms": 5000})
            self.assertFalse(report["flight_or_task_commands_sent"])
        scripts = "\n".join(call.args[1] for call in remote.run.call_args_list)
        for control in ("--anti-uav", "--stop-task", "--command-type", "--arm", "--takeoff", "--self-check"):
            self.assertNotIn(control, scripts)
        observer, = [call.args[1] for call in remote.run.call_args_list if "setsid -f" in call.args[1]]
        self.assertIn("--no-radar-udp", observer)
        self.assertIn("--no-presence", observer)
        self.assertIn(f"tcp/{plane.host}:7447", observer)

    def test_midcourse_verification_uses_aggregate_algorithm_logs(self):
        source = (ROOT / "tools" / "fleetctl.py").read_text(encoding="utf-8")
        self.assertIn("中制导算法 MidcourseAlgorithm::initSeekerFromIni 输入", source)
        self.assertIn("中制导算法 MidcourseAlgorithm::initFromIni 输入", source)
        self.assertIn("中制导算法 MidcourseAlgorithm::update 输入", source)
        self.assertIn("中制导算法首次增量量测更新", source)
        self.assertIn("initFromIni → update → updateTarget", source)
        self.assertNotIn("中制导目标估计器首次增量更新", source)
        self.assertNotIn("setConfig → init → planner.update → estimator.update", source)

    def test_radar_history_uses_reported_size_for_each_frame_log(self):
        for history_size in (1, 2, 19, 20, 21):
            with self.subTest(history_size=history_size):
                text = (
                    "[2026-11-20 12:00:00.000] [info] [1490] target_store.cpp:97 "
                    "GCS 目标更新: trackId=mavlink_rc:1 timestamp_ms=1795076655339 "
                    f"history_size={history_size} revision=21 "
                    "geoPos={latitude=32.0 longitude=119.0 height=10.0 altitude=14.0}\n"
                )
                self.assertEqual(
                    fleetctl.radar_history_ready(text, required_size=20), history_size >= 20
                )
                self.assertEqual(
                    fleetctl.radar_history_ready(text, "mavlink_rc:1", required_size=20),
                    history_size >= 20,
                )
                self.assertTrue(fleetctl.radar_history_ready(text, "mavlink_rc:1", required_size=1))

    def test_radar_history_requires_exact_requested_track(self):
        text = (
            "GCS 目标更新: trackId=target.1 timestamp_ms=1000 history_size=19 revision=19\n"
            "GCS 目标更新: trackId=targetX1 timestamp_ms=2000 history_size=20 revision=39\n"
            "GCS 目标更新: trackId=target.10 timestamp_ms=3000 history_size=20\n"
        )
        self.assertTrue(fleetctl.radar_history_ready(text, required_size=20))
        self.assertTrue(fleetctl.radar_history_ready(text, "targetX1", required_size=20))
        self.assertFalse(fleetctl.radar_history_ready(text, "target.1", required_size=20))
        self.assertFalse(fleetctl.radar_history_ready(text, "target", required_size=20))
        self.assertFalse(fleetctl.radar_history_ready(text, "missing", required_size=20))

    def test_radar_history_does_not_accumulate_log_lines_or_tracks(self):
        text = "".join(
            f"GCS 目标更新: trackId=target-{index % 2} timestamp_ms={1000 + index} history_size=10\n"
            for index in range(40)
        )
        self.assertFalse(fleetctl.radar_history_ready(text, required_size=20))
        self.assertFalse(fleetctl.radar_history_ready(text, "target-0", required_size=20))

    def test_radar_history_ignores_unrelated_and_incomplete_logs(self):
        for text in (
            "",
            "中制导初始化完成: trackId=target timestamp_ms=1000 history_size=20\n",
            "等待所需目标更新: trackId=target 上次接收时间=从未收到 timestamp_ms=<无>\n",
            "GCS 目标更新: trackId=target timestamp_ms=1000\n其他日志 history_size=20\n",
            "GCS 目标更新汇总: trackId=target timestamp_ms=1000 history_size=20 更新数量=20\n",
            "GCS 目标更新汇总: trackId=target timestamp_ms=1000 history_size=20x\n",
            "GCS 目标更新汇总: trackId=target timestamp_ms=1000 history_size=-20\n",
        ):
            with self.subTest(text=text):
                self.assertFalse(fleetctl.radar_history_ready(text, required_size=20))
                self.assertFalse(fleetctl.radar_history_ready(text, "target", required_size=20))

    def test_presence_preflight_only_contacts_selected_boards(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        planes = fleetctl.selected_planes(config, 2)
        remote = Mock()
        remote.run.return_value.stdout = "ok"
        with patch.object(fleetctl, "require_local_commands"):
            fleetctl.preflight(config, planes, remote, include_simulator=False)
        self.assertEqual([call.args[0] for call in remote.run.call_args_list], list(planes))

    def test_simulator_preflight_checks_program_without_arguments(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        simulator = dataclasses.replace(
            config.simulator,
            start_command="./start.sh --aircraft-model rocket_aisheng_d75",
        )
        config = dataclasses.replace(config, simulator=simulator)
        remote = Mock()
        remote.run.return_value.stdout = "ok"
        with patch.object(fleetctl, "require_local_commands"):
            fleetctl.preflight(config, (), remote)
        script = remote.run.call_args.args[1]
        self.assertIn("[ ! -x ./start.sh ]", script)
        self.assertNotIn("[ ! -x './start.sh --aircraft-model", script)

    def test_presence_counts_match_exact_plane_id(self):
        text = "他机上线: uav2\n他机上线: uav20\n他机下线: uav2\n他机上线: uav2\n"
        self.assertEqual(fleetctl.presence_event_counts(text, "uav2"), (2, 1))

    def test_log_dir_defaults_outside_workspace_and_supports_override_and_staging_cleanup(self):
        self.assertEqual(fleetctl.LOG_DIR, Path("/tmp/onboard_logs/fleet"))
        parser = fleetctl.build_parser()
        default_args = parser.parse_args(["test", "--count", "1"])
        self.assertIsNone(default_args.log_dir)
        self.assertEqual(fleetctl.resolve_log_dir(default_args), fleetctl.LOG_DIR)

        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        plane = config.planes[0]
        with tempfile.TemporaryDirectory(prefix="fleet log override ") as directory:
            root = Path(directory)
            custom_logs = root / "custom-logs"
            bundle = self.write_bundle(root, plane)
            remote = self.local_remote({plane.host})
            staged_dirs: list[Path] = []
            cleaned_before_start: list[bool] = []

            def record_upload(_plane, deployment, _remote):
                self.assertTrue(deployment.directory.is_dir())
                staged_dirs.append(deployment.directory)

            def check_cleaned_before_start(_plane, _remote):
                cleaned_before_start.append(all(not path.exists() for path in staged_dirs))

            endpoints = fleetctl.EndpointSet(("udpout://192.168.1.56:14580",), ("udpout://192.168.1.56:14580",))
            ok_result = [fleetctl.PlaneResult(plane_id=plane.plane_id, host=plane.host, process_running=True, flight_connected=True)]

            def fake_start_simulator(
                _config, _ports, _remote, run_dir, start_count=None, aircraft_ids=None, mount_pitch_deg=None
            ):
                (run_dir / "endpoints.json").write_text(
                    json.dumps({"flight_urls": list(endpoints.flight_urls), "all_uris": list(endpoints.all_uris)}),
                    encoding="utf-8",
                )
                return endpoints

            test_args = parser.parse_args(["--log-dir", str(custom_logs), "test", "--count", "1"])
            self.assertEqual(fleetctl.resolve_log_dir(test_args), custom_logs)
            with patch.object(fleetctl, "ROOT", root), \
                 patch.object(fleetctl, "new_run_id", return_value="20261215-999999"), \
                 patch.object(fleetctl, "preflight"), \
                 patch.object(fleetctl, "ensure_bundle", return_value=bundle), \
                 patch.object(fleetctl, "backup_plane_runtime", return_value="/tmp/backup"), \
                 patch.object(fleetctl, "stop_planes"), \
                 patch.object(fleetctl, "install_system_dependencies"), \
                 patch.object(fleetctl, "stop_simulator"), \
                 patch.object(fleetctl, "start_simulator", side_effect=fake_start_simulator), \
                 patch.object(fleetctl, "deploy_plane_bundle", side_effect=record_upload), \
                 patch.object(fleetctl, "check_remote_dependencies"), \
                 patch.object(fleetctl, "start_plane", side_effect=check_cleaned_before_start), \
                 patch.object(fleetctl, "verify_planes", return_value=ok_result):
                self.assertEqual(fleetctl.command_test(test_args, config, remote), 0)

            self.assertEqual(len(staged_dirs), 1)
            self.assertEqual(cleaned_before_start, [True])
            self.assertFalse(staged_dirs[0].exists())
            self.assertFalse(staged_dirs[0].parent.exists())
            self.assertFalse((root / "logs").exists())
            run_dir = custom_logs / "20261215-999999"
            self.assertTrue((run_dir / "report.json").is_file())
            self.assertTrue((run_dir / "report.md").is_file())
            self.assertEqual(list(run_dir.glob("*.deployment")), [])

            verify_args = parser.parse_args(
                ["--log-dir", str(custom_logs), "verify", "--count", "1", "--run-id", "20261215-999999"]
            )
            with patch.object(fleetctl, "verify_planes", return_value=ok_result):
                self.assertEqual(fleetctl.command_verify(verify_args, config, remote), 0)
            report = json.loads((run_dir / "report.json").read_text(encoding="utf-8"))
            self.assertEqual(report["endpoints"]["flight_urls"], ["udpout://192.168.1.56:14580"])

    def test_midcourse_terminal_bundle_validation(self):
        plane = fleetctl.load_config(fleetctl.DEFAULT_CONFIG).planes[0]
        remote = self.local_remote({plane.host})
        main = (
            "[system]\nsafe_height_m = 20\nlog_dir = logs\n"
            "[camera]\npod_state_report_hz = 7\n"
            "[anti-uav]\nguidance_mode = midcourse_onboard_terminal\n"
            "[onboard_terminal]\nconfig_dir = lib\n"
        )
        strapdown_rel = f"{fleetctl.DEFAULT_TERMINAL_CONFIG_DIR}/{fleetctl.TERMINAL_STRAPDOWN_INI}"
        gimbal_rel = f"{fleetctl.DEFAULT_TERMINAL_CONFIG_DIR}/{fleetctl.TERMINAL_GIMBAL_INI}"
        d75_profile = (
            f"[{plane.plane_id}]\nboard_ip = {plane.host}\nfc_url = udpout://192.168.1.56:14580\n"
            "pod_model = aisheng-d75\npod_video_url = rtsp://pod/live\n"
            "pod_control_url = tcp://192.168.1.56:8001\npod_status_forward_enabled = false\n"
        )
        with tempfile.TemporaryDirectory(prefix="fleet terminal bundle ") as directory:
            # 1. 捷联机型路由校验 terminal_strapdown.ini
            bundle = self.write_bundle(directory, plane, main=main)
            self.assertEqual(fleetctl.bundle_problems(bundle), [])
            config = fleetctl.read_bundle_config(plane, remote, bundle)
            self.assertEqual(config.get("anti-uav", "guidance_mode"), "midcourse_onboard_terminal")

            (bundle / strapdown_rel).write_text("[other]\nx = 1\n", encoding="utf-8")
            with self.assertRaisesRegex(fleetctl.FleetError, "缺少 \\[terminal_algorithm\\] 章节"):
                fleetctl.read_bundle_config(plane, remote, bundle)

            # 2. D75 平台机型路由校验 terminal_two_axis_gimbal.ini
            (bundle / strapdown_rel).write_text("[terminal_algorithm]\nseeker_type = strapdown\n", encoding="utf-8")
            (bundle / "config/profiles/site.ini").write_text(d75_profile, encoding="utf-8")
            config = fleetctl.read_bundle_config(plane, remote, bundle)
            self.assertEqual(config.get("camera", "pod_model"), "aisheng-d75")

            (bundle / gimbal_rel).write_text("[other]\nx = 1\n", encoding="utf-8")
            with self.assertRaisesRegex(fleetctl.FleetError, "缺少 \\[terminal_algorithm\\] 章节"):
                fleetctl.read_bundle_config(plane, remote, bundle)

            # 3. 禁止 onboard_terminal.algorithm_config_file 以及非法节/非法 guidance_mode
            plane_cfg_text = (bundle / fleetctl.PLANE_CONFIG).read_text(encoding="utf-8")
            (bundle / fleetctl.PLANE_CONFIG).write_text(
                plane_cfg_text.replace("config_dir = lib", "algorithm_config_file = lib/terminal_two_axis_gimbal.ini"),
                encoding="utf-8",
            )
            with self.assertRaisesRegex(fleetctl.FleetError, "不支持 onboard_terminal.algorithm_config_file"):
                fleetctl.read_bundle_config(plane, remote, bundle)

            (bundle / fleetctl.PLANE_CONFIG).write_text(
                plane_cfg_text.replace("[onboard_terminal]", "[terminal_alg]"),
                encoding="utf-8",
            )
            with self.assertRaisesRegex(fleetctl.FleetError, "不支持 \\[terminal_alg\\] 章节"):
                fleetctl.read_bundle_config(plane, remote, bundle)

            (bundle / fleetctl.PLANE_CONFIG).write_text(
                plane_cfg_text + "\n[terminal_guidance]\nenter_on_handover = false\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(fleetctl.FleetError, "不支持 \\[terminal_guidance\\] 章节"):
                fleetctl.read_bundle_config(plane, remote, bundle)

            (bundle / fleetctl.PLANE_CONFIG).write_text(
                plane_cfg_text.replace("midcourse_onboard_terminal", "midcourse_terminal"),
                encoding="utf-8",
            )
            with self.assertRaisesRegex(fleetctl.FleetError, "anti-uav.guidance_mode 非法"):
                fleetctl.read_bundle_config(plane, remote, bundle)

            # 4. bundle_problems 检查两份分档 INI 缺失
            (bundle / strapdown_rel).unlink()
            (bundle / gimbal_rel).unlink()
            problems = fleetctl.bundle_problems(bundle)
            self.assertIn(strapdown_rel, problems)
            self.assertIn(gimbal_rel, problems)

    def test_sitl_scenario_control_default_target_model_and_speed(self):
        spec = importlib.util.spec_from_file_location(
            "sitl_scenario_control", ROOT / "tools" / "sitl_scenario_control.py"
        )
        assert spec and spec.loader
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)

        args = module.build_parser().parse_args(["start", "--station", "192.168.1.100:7790"])
        self.assertEqual(args.model, "xiaobianfu")
        self.assertEqual(args.speed, 10.0)

    def test_planes_selection_and_sitl_aircraft_ids_start_command(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        parser = fleetctl.build_parser()

        # --planes 支持单机与多机子集，并与 --count 互斥
        single_args = parser.parse_args(["test", "--planes", "uav2"])
        self.assertEqual(
            [plane.plane_id for plane in fleetctl.selected_planes_from_args(config, single_args)],
            ["uav2"],
        )
        subset_args = parser.parse_args(["preflight", "--planes", "uav2,uav4"])
        self.assertEqual(
            [plane.plane_id for plane in fleetctl.selected_planes_from_args(config, subset_args)],
            ["uav2", "uav4"],
        )
        with self.assertRaises(SystemExit):
            parser.parse_args(["test", "--count", "1", "--planes", "uav2"])

        for bad_planes in ("", ",uav2", "uav2,", "uav2,,uav3", "uav2,uav2", "uav9"):
            with self.subTest(bad_planes=bad_planes), self.assertRaises(fleetctl.FleetError):
                args = parser.parse_args(["preflight", "--planes", bad_planes])
                fleetctl.selected_planes_from_args(config, args)

        # 端口到 SITL 编号推导（14580..14589 与 14280..14289）
        self.assertEqual(fleetctl.sitl_aircraft_ids_from_ports((14580,)), (1,))
        self.assertEqual(fleetctl.sitl_aircraft_ids_from_ports((14581,)), (2,))
        self.assertEqual(fleetctl.sitl_aircraft_ids_from_ports((14281,)), (2,))
        self.assertEqual(fleetctl.sitl_aircraft_ids_from_ports((14583, 14581)), (2, 4))
        with self.assertRaisesRegex(fleetctl.FleetError, "重复"):
            fleetctl.sitl_aircraft_ids_from_ports((14581, 14281))
        with self.assertRaisesRegex(fleetctl.FleetError, "推导"):
            fleetctl.sitl_aircraft_ids_from_ports((15000,))

        # 连续 1..k 保留 -n k；非连续/单启 2 号机生成 --aircraft-ids
        base_jielian = "./start.sh --aircraft-model rocket_jielian_a2416a"
        self.assertEqual(
            fleetctl.build_sitl_start_command(base_jielian, aircraft_ids=(1,), mount_pitch_deg=45.0),
            f"{base_jielian} --mount-pitch-deg 45 -n 1",
        )
        self.assertEqual(
            fleetctl.build_sitl_start_command(base_jielian, aircraft_ids=(1, 2), mount_pitch_deg=45.0),
            f"{base_jielian} --mount-pitch-deg 45 -n 2",
        )
        self.assertEqual(
            fleetctl.build_sitl_start_command(base_jielian, aircraft_ids=(2,), mount_pitch_deg=45.0),
            f"{base_jielian} --mount-pitch-deg 45 --aircraft-ids 2",
        )
        self.assertEqual(
            fleetctl.build_sitl_start_command(base_jielian, aircraft_ids=(4, 2), mount_pitch_deg=45.0),
            f"{base_jielian} --mount-pitch-deg 45 --aircraft-ids 2,4",
        )
        with self.assertRaisesRegex(fleetctl.FleetError, "不得预写"):
            fleetctl.build_sitl_start_command(f"{base_jielian} -n 2", aircraft_ids=(2,))

    def test_single_plane_uav2_start_simulator_and_handover_fixture_use_aircraft_2(self):
        config = fleetctl.load_config(fleetctl.DEFAULT_CONFIG)
        jielian_sim = dataclasses.replace(
            config.simulator, start_command="./start.sh --aircraft-model rocket_jielian_a2416a"
        )
        jielian_config = dataclasses.replace(config, simulator=jielian_sim)
        with tempfile.TemporaryDirectory(prefix="fleet uav2 ") as directory:
            sim_remote = Mock()
            sim_remote.stream.return_value = (0, "udpout://192.168.1.56:14581\n")
            sim_remote.run.return_value = Mock(stdout="UNCONN 0 0 0.0.0.0:14581 0.0.0.0:*\n")
            fleetctl.start_simulator(
                jielian_config, (14581,), sim_remote, Path(directory), aircraft_ids=(2,), mount_pitch_deg=45.0
            )
            self.assertIn("--mount-pitch-deg 45 --aircraft-ids 2", sim_remote.stream.call_args.args[1])

            # 复用既有 SITL 时俯仰角报错提示带 --aircraft-ids 2，且探测脚本不再写死 aircraft_1
            reuse_remote = Mock()
            reuse_remote.run.return_value = Mock(
                stdout='{"aircraft_model": "rocket_jielian_a2416a", "mount_pitch_deg": "90"}\n'
            )
            with self.assertRaisesRegex(fleetctl.FleetError, "--aircraft-ids 2"):
                fleetctl.check_sitl_jielian_mount_pitch(jielian_config, 45.0, reuse_remote, aircraft_ids=(2,))
            self.assertIn("generated/aircraft_*/rocket_jielian_a2416a/manifest.json", reuse_remote.run.call_args.args[1])

            # 2 号机交班夹具复用 PX4 原生末制导（不启停 dyt_tg_sim），停止时采集 bridge_2.log
            fixture_remote = Mock()
            fixture_remote.run.side_effect = [
                Mock(stdout=""),  # mkdir
                Mock(stdout="geo_31_992094_118_672531\n/assets\n12345\n"),  # discovery (existing radar)
                Mock(stdout=""),  # stop scenario control
                Mock(stdout=""),  # radar log
                Mock(stdout="bridge2"),  # bridge_2.log
            ]
            fixture = fleetctl.prepare_sitl_handover_fixture(
                jielian_config, fixture_remote, "run-uav2", aircraft_id=2
            )
            self.assertEqual(fixture.aircraft_id, 2)
            fleetctl.stop_sitl_handover_fixture(jielian_config, fixture, fixture_remote, Path(directory))
            executed_commands = [call.args[1] for call in fixture_remote.run.call_args_list]
            self.assertFalse(any("dyt_tg_sim" in cmd for cmd in executed_commands))
            bridge_script = fixture_remote.run.call_args_list[4].args[1]
            self.assertIn("bridge_2.log", bridge_script)


if __name__ == "__main__":
    unittest.main()
