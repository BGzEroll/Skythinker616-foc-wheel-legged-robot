#!/usr/bin/env bash
# 离线回归。只编译主机测试，不连接主板。
set -euo pipefail
cd "$(dirname "$0")/esp32/bench"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
tables=../../../仿真/matlab/结果

build_test() {
    local test=$1
    shift
    local flags=(-O2 -Wall -Wextra -Werror -Imain -I../main -I../../common)
    local args=() sources=()
    for arg in "$@"; do
        if [[ "$arg" == *.cpp ]]; then sources+=("$arg"); else args+=("$arg"); fi
    done
    "${CC:-cc}" -std=gnu11 "${flags[@]}" "${args[@]}" -c "$test.c" -o "$out/test.o"
    "${CXX:-c++}" -std=gnu++20 -Wno-missing-field-initializers "${flags[@]}" "${args[@]}" \
        "$out/test.o" "${sources[@]}" -lm -o "$out/$(basename "$test")"
}

"${CXX:-c++}" -std=c++17 -I../../common -O2 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover \
    ../../stm32/tests/check_foc.cpp -o "$out/check_foc"
"$out/check_foc"
build_test check_attitude -DATTITUDE_KP=1.f ../main/attitude.cpp
"$out/check_attitude"
build_test check_preview ../main/preview.cpp ../main/fixed_lqr.cpp
"$out/check_preview"
build_test check_fixed ../main/fixed_lqr.cpp
"$out/check_fixed" < "$tables/固定腿/fixed_vectors.csv"
build_test check_lqr ../main/wheel_lqr.cpp
"$out/check_lqr" < "$tables/精调/lqr_vectors.csv"
build_test check_position
sed -n '163p' "$tables/回稳/settle_gains.csv" | cut -d, -f10-15 | tr , ' ' | "$out/check_position"
build_test check_vmc ../main/vmc.cpp
"$out/check_vmc" < "$tables/回稳/vmc_vectors.csv"
"$out/check_vmc" < "$tables/回稳/vmc_replay.csv"
build_test check_stroke ../main/vmc.cpp
"$out/check_stroke" | tail -1
# 仅替换 ESP-IDF 的调度和时钟接口，主控使用正式工程的源文件。
mkdir "$out/freertos"
touch "$out/freertos/FreeRTOS.h"
echo 'extern "C" void vTaskDelay(int);' > "$out/freertos/task.h"
echo 'extern "C" int64_t esp_timer_get_time(void);' > "$out/esp_timer.h"
"${CXX:-c++}" -std=gnu++20 -O2 -Wall -Wextra -Werror -Wno-missing-field-initializers -I../main -I../../common \
    check_rover.cpp ../main/{rover,preview,fixed_lqr,vmc}.cpp -o "$out/check_rover"
"$out/check_rover"
build_test check_drive -I"$out" ../main/{drive,rover,preview,fixed_lqr,vmc}.cpp
"$out/check_drive"
python3 -B check_stand_session.py
