#!/usr/bin/env bash
set -eu

# RDK X5 System 1 全栈真机极限速度与并发实测脚本
# 覆盖：
#   Stage 1: GS130W 双目 + DStereoV2.4_int8 + 硬件 JPU 零拷贝 + YOLOv12n + :8091 MPPI/ZCBF
#   Stage 2: 双 BPU 实载下于 Cortex-A55 Core 2-5 实跑 Recursive Koopman-MPC + UKF 三路消融
#   Stage 3: 双 BPU 实载下于 Core 6 SCHED_FIFO 70 + mlockall 实跑 C++20 RT-Gateway (500Hz + 5Mbps can0)
#   Stage 4: 退出前彻底清理 ROS 2 / BPU 进程并确认 bpu0 归零防过夜发热
# 注意：严禁 set -o pipefail（防 SIGPIPE 误杀），严禁 pkill -f。

ROOT_DIR="/home/sunrise/omni-edge-infra"
CPP_BIN="${ROOT_DIR}/edge-ros2/cpp_gateway/rt_gateway_bench"
RUN_DET_DIR="/tmp/dnn_det_work"
YOLOCFG="/opt/tros/humble/lib/dnn_node_example/config/yolov12workconfig.json"

BRAIN_PID=""
LAUNCH_STEREO_PID=""
LAUNCH_ENC_PID=""
LAUNCH_DEC_PID=""
YOLO_PID=""

kill_pid_safe() {
    local pid="$1"
    if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
        kill -TERM "${pid}" 2>/dev/null || true
    fi
}

cleanup() {
    echo ""
    echo "=== [Stage 4] Cleanup & Thermal/BPU Cooldown Check ==="
    kill_pid_safe "${BRAIN_PID}"
    kill_pid_safe "${YOLO_PID}"
    kill_pid_safe "${LAUNCH_DEC_PID}"
    kill_pid_safe "${LAUNCH_ENC_PID}"
    kill_pid_safe "${LAUNCH_STEREO_PID}"
    sleep 1
    killall -9 stereonet_model_node component_container component_container_isolated \
        hobot_codec hobot_codec_republish example mipi_cam 2>/dev/null || true
    if [ -n "${BRAIN_PID}" ]; then
        kill -9 "${BRAIN_PID}" 2>/dev/null || true
    fi
    sleep 2
    echo "POST_CLEANUP_BPU0_RATIO: $(cat /sys/devices/system/bpu/bpu0/ratio 2>/dev/null || echo NA)"
    echo "POST_CLEANUP_TEMP_MC: $(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo NA)"
    echo "POST_CLEANUP_MEM: $(LC_ALL=C free -m | awk '/Mem:/ {print $3"/"$2"MB"}')"
}
trap cleanup EXIT INT TERM

print_hrut_summary() {
    if command -v hrut_somstatus >/dev/null 2>&1; then
        local out
        out="$(sudo hrut_somstatus 2>/dev/null || true)"
        printf '%s\n' "${out}" | head -n 22
    else
        echo "hrut_somstatus_unavailable"
    fi
}

sample_bpu_temp() {
    local tag="$1"
    local bpu temp mem
    bpu="$(cat /sys/devices/system/bpu/bpu0/ratio 2>/dev/null || echo NA)"
    temp="$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo NA)"
    mem="$(LC_ALL=C free -m | awk '/Mem:/ {print $3"/"$2"MB"}')"
    echo "[${tag}] bpu0=${bpu}% temp_mC=${temp} mem=${mem}"
}

echo "=== [Stage 0] RDK X5 System 1 Full-Stack Pre-check ==="
echo "DATE: $(date -Iseconds)"
sample_bpu_temp "baseline"
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000 sample-point 0.850 dbitrate 5000000 dsample-point 0.750 fd on
sudo ip link set can0 txqueuelen 1024
sudo ip link set can0 up
ip -details -statistics link show can0

# 预先清理可能残留的视觉进程
killall -9 stereonet_model_node component_container component_container_isolated \
    hobot_codec hobot_codec_republish example mipi_cam 2>/dev/null || true
sleep 1

echo ""
echo "=== [Stage 1] Launch GS130W Stereo (v2.4_int8 @ 10fps) + JPU SHM + YOLOv12n + :8091 Brain ==="
mkdir -p "${RUN_DET_DIR}"
ln -sfn /opt/tros/humble/lib/dnn_node_example/config "${RUN_DET_DIR}/config"

launch_stereonet_with_retry() {
    local attempt
    for attempt in 1 2; do
        echo "Starting hobot_stereonet (attempt ${attempt}/2)..."
        : > /tmp/sys1_stereonet.log
        (
            set +u
            source /opt/tros/humble/setup.bash
            set -u
            nohup ros2 launch hobot_stereonet stereonet_model_web_visual_component_v2.4_int8.launch.py \
                stereonet_pub_web:=False \
                mipi_rotation:=90.0 \
                mipi_lpwm_enable:=True \
                mipi_image_width:=640 \
                mipi_image_height:=352 \
                mipi_image_framerate:=10.0 \
                mipi_channel:=0 \
                mipi_channel2:=2 \
                > /tmp/sys1_stereonet.log 2>&1 < /dev/null &
            echo $! > /tmp/sys1_stereo.pid
        )
        LAUNCH_STEREO_PID="$(cat /tmp/sys1_stereo.pid)"
        local w
        for w in $(seq 1 20); do
            if grep -q "publish result" /tmp/sys1_stereonet.log 2>/dev/null; then
                echo "StereoNet publishing after ${w}s (attempt ${attempt})"
                return 0
            fi
            if grep -q "create_and_run_vflow" /tmp/sys1_stereonet.log 2>/dev/null; then
                echo "StereoNet hit vflow cold-boot error on attempt ${attempt}, retrying..."
                kill_pid_safe "${LAUNCH_STEREO_PID}"
                killall -9 stereonet_model_node component_container mipi_cam 2>/dev/null || true
                sleep 2
                break
            fi
            sleep 1
        done
    done
    echo "ERROR: StereoNet failed to publish after 2 attempts"
    tail -n 20 /tmp/sys1_stereonet.log || true
    return 1
}

launch_stereonet_with_retry

(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    nohup ros2 launch hobot_codec hobot_codec_encode.launch.py \
        codec_channel:=0 \
        codec_in_mode:=ros \
        codec_in_format:=nv12 \
        codec_out_mode:=ros \
        codec_out_format:=jpeg \
        codec_sub_topic:=/StereoNetNode/rectify_left_image \
        codec_pub_topic:=/image_rect_jpeg \
        > /tmp/sys1_enc.log 2>&1 < /dev/null &
    echo $! > /tmp/sys1_enc.pid

    nohup ros2 launch hobot_codec hobot_codec_decode.launch.py \
        codec_channel:=1 \
        codec_in_mode:=ros \
        codec_in_format:=jpeg \
        codec_out_mode:=shared_mem \
        codec_out_format:=nv12 \
        codec_sub_topic:=/image_rect_jpeg \
        codec_pub_topic:=/hbmem_img \
        codec_input_framerate:=10 \
        > /tmp/sys1_dec.log 2>&1 < /dev/null &
    echo $! > /tmp/sys1_dec.pid
)
LAUNCH_ENC_PID="$(cat /tmp/sys1_enc.pid)"
LAUNCH_DEC_PID="$(cat /tmp/sys1_dec.pid)"
sleep 3

(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    cd "${RUN_DET_DIR}"
    nohup ros2 run dnn_node_example example \
        --ros-args \
        -p feed_type:=1 \
        -p is_shared_mem_sub:=1 \
        -p config_file:="${YOLOCFG}" \
        -p msg_pub_topic_name:=/omni_yolo_det \
        -p dump_render_img:=0 \
        > /tmp/sys1_yolo.log 2>&1 < /dev/null &
    echo $! > /tmp/sys1_yolo.pid
)
YOLO_PID="$(cat /tmp/sys1_yolo.pid)"
sleep 4

(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    nohup python3 -B "${ROOT_DIR}/experiments/m2_continuous_brain/rdkx5_continuous_brain_node.py" \
        --host 0.0.0.0 --port 8091 --det-topic /omni_yolo_det \
        > /tmp/sys1_brain_8091.log 2>&1 < /dev/null &
    echo $! > /tmp/sys1_brain_8091.pid
)
BRAIN_PID="$(cat /tmp/sys1_brain_8091.pid)"

for _ in $(seq 1 24); do
    if curl --noproxy '*' -sf http://127.0.0.1:8091/health | grep -q '"status": "ok"'; then
        break
    fi
    sleep 0.5
done
# 额外等 2s 让 YOLO detections 进入连续大脑并稳定 BPU 占用
sleep 2

echo "--- ROS2 Topic Rates (Depth & YOLO) ---"
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    DEPTH_HZ="$(timeout 5 ros2 topic hz /StereoNetNode/stereonet_depth 2>&1 || true)"
    echo "DEPTH_HZ:"
    printf '%s\n' "${DEPTH_HZ}" | head -n 6
    YOLO_HZ="$(timeout 5 ros2 topic hz /omni_yolo_det 2>&1 || true)"
    echo "YOLO_HZ:"
    printf '%s\n' "${YOLO_HZ}" | head -n 6
)

sample_bpu_temp "dual_bpu_active"
echo "BRAIN_HEALTH:"
curl --noproxy '*' -sf http://127.0.0.1:8091/health || echo "HEALTH_FAIL"
echo ""
echo "BRAIN_CHUNK:"
curl --noproxy '*' -sf http://127.0.0.1:8091/chunk || echo "CHUNK_FAIL"
echo ""
echo "HRUT_DUAL_BPU:"
print_hrut_summary

echo ""
echo "=== [Stage 2] Recursive Koopman-MPC + UKF Ablation on Cortex-A55 (Core 2-5, under live Dual-BPU) ==="
PYTHONPATH="${ROOT_DIR}" taskset -c 2-5 python3 -m experiments.m3_tentacle_koopman.run_ablation
sample_bpu_temp "post_koopman"

echo ""
echo "=== [Stage 3] C++20 RT-Gateway (Core 6, SCHED_FIFO 70, mlockall) under LIVE Dual-BPU + JPU + :8091 ==="
echo "S3_CPP_500HZ_LOOPBACK_UNDER_BPU:"
sudo taskset -c 6 "${CPP_BIN}" \
    --transport loopback --frames 5000 --rate-hz 500 --rtc on --inject-delay-ms 200 --rt-fifo 70 --mlock
sample_bpu_temp "post_cpp_500hz"

echo "S3_CAN0_BEFORE:"
ip -details -statistics link show can0
echo "S3_CPP_100HZ_CAN0_UNDER_BPU:"
sudo taskset -c 6 "${CPP_BIN}" \
    --transport socketcan --iface can0 --frames 1000 --rate-hz 100 --rtc on --inject-delay-ms 200 --rt-fifo 70 --mlock
echo "S3_CAN0_AFTER:"
ip -details -statistics link show can0
sample_bpu_temp "post_cpp_can0"
echo "HRUT_PEAK:"
print_hrut_summary

echo ""
echo "=== [Stage 3B] Brain Health Post-Run & Log Tail ==="
echo "BRAIN_HEALTH_FINAL:"
curl --noproxy '*' -sf http://127.0.0.1:8091/health || echo "HEALTH_FAIL"
echo ""
echo "BRAIN_CHUNK_FINAL:"
curl --noproxy '*' -sf http://127.0.0.1:8091/chunk || echo "CHUNK_FAIL"
echo ""
echo "YOLO_PERF_SAMPLE:"
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    YOLO_MSG="$(timeout 4 ros2 topic echo --once /omni_yolo_det 2>&1 || true)"
    printf '%s\n' "${YOLO_MSG}" | head -n 45
)
if [ -f /tmp/sys1_brain_8091.log ]; then
    tail -n 20 /tmp/sys1_brain_8091.log || true
fi
echo "=== SYSTEM 1 FULL-STACK BENCH COMPLETE ==="
