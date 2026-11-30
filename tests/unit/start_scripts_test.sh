#!/usr/bin/env bash
set -euo pipefail

project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source "$project_root/scripts/runplane.sh"

fail() {
    printf '断言失败: %s\n' "$*" >&2
    exit 1
}

assert_contains() {
    local actual=$1 expected=$2
    [[ "$actual" == *"$expected"* ]] || fail "输出中缺少 ${expected}: ${actual}"
}

test_dir=$(mktemp -d "${TMPDIR:-/tmp}/plane-start-scripts-test.XXXXXX")
trap 'rm -rf -- "$test_dir"' EXIT
mock_call_file="$test_dir/timedatectl.call"

timedatectl() {
    case "${1:-}" in
        show)
            if (( mock_show_status != 0 )); then
                printf '%s\n' 'timedatectl 模拟读取失败' >&2
                return "$mock_show_status"
            fi
            printf '%s\n' "$mock_timezone"
            ;;
        set-timezone)
            printf '%s\n' "$*" > "$mock_call_file"
            return "$mock_set_status"
            ;;
        *)
            fail "未预期的 timedatectl 参数: $*"
            ;;
    esac
}

mock_show_status=0
mock_set_status=0
mock_timezone=Asia/Shanghai
output=$(plane_timezone_check 2>&1)
[[ -z "$output" ]] || fail "正确时区不应输出警告: ${output}"

mock_timezone=UTC
output=$(plane_timezone_check 2>&1)
assert_contains "$output" '当前时区为 UTC'
assert_contains "$output" 'sudo timedatectl set-timezone Asia/Shanghai'

mock_show_status=1
output=$(plane_timezone_check 2>&1)
assert_contains "$output" '无法读取当前时区'
assert_contains "$output" 'sudo timedatectl set-timezone Asia/Shanghai'

mock_show_status=0
mock_set_status=0
output=$(plane_timezone_configure 2>&1)
[[ -z "$output" ]] || fail "设置时区成功不应输出警告: ${output}"
[[ "$(<"$mock_call_file")" == 'set-timezone Asia/Shanghai' ]] || fail '设置时区参数错误'

mock_set_status=1
output=$(plane_timezone_configure 2>&1)
assert_contains "$output" '设置时区为 Asia/Shanghai'
assert_contains "$output" '将继续安装服务'
assert_contains "$output" 'sudo timedatectl set-timezone Asia/Shanghai'

timezone_check_file="$test_dir/timezone-check.called"
plane_timezone_check() {
    : > "$timezone_check_file"
}
runplane_main --help >/dev/null
[[ ! -e "$timezone_check_file" ]] || fail '--help 不应检查时区'

test_runtime_dir="$test_dir/runtime"
mkdir -p "$test_runtime_dir/config"
: > "$test_runtime_dir/config/plane.ini"
printf '%s\n' '#!/usr/bin/env bash' 'exit 0' > "$test_runtime_dir/plane"
chmod +x "$test_runtime_dir/plane"
(
    plane_service_status() { return 1; }
    pgrep() { return 1; }
    runplane_main "$test_runtime_dir" >/dev/null
)
[[ -e "$timezone_check_file" ]] || fail '前台启动未检查时区'

service_start_file="$test_dir/service-start.called"
rm -- "$timezone_check_file"
(
    plane_service_status() {
        plane_service_dir=$test_runtime_dir
        plane_service_active=inactive
        plane_service_job=
        return 0
    }
    plane_service_control() {
        [[ "$1" == start ]] || fail "未预期的服务操作: $1"
        : > "$service_start_file"
    }
    pgrep() { return 1; }
    runplane_main --service "$test_runtime_dir"
)
[[ -e "$timezone_check_file" ]] || fail '--service 启动未检查时区'
[[ -e "$service_start_file" ]] || fail '--service 未启动服务'

rm -- "$timezone_check_file"
(
    pgrep() { return 1; }
    INVOCATION_ID=test runplane_main --systemd "$test_runtime_dir" >/dev/null
)
[[ -e "$timezone_check_file" ]] || fail '--systemd 启动未检查时区'
