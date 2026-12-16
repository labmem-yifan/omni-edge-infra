#!/usr/bin/env bash
set -euo pipefail

# M2 实机 BPU 并发 + 3D 占用网络 (dstereo_occnet) 实测脚本（RDK X5 端执行）
# 目标：
#   1. 切换 DStereoV2.4_int8 @ 10fps（带 GS130W mipi_rotation:=90.0 等正确参数），实测 BPU/温度/depth_hz；
#   2. 通过硬件 JPU (hobot_codec_encode + hobot_codec_decode) 将 /StereoNetNode/rectify_left_image
#      注入 /hbmem_img 共享内存，实测 BPU 双模型并发：DStereoV2.4_int8 + YOLOv12n 与 DOSOD；
#   3. 短测 dstereo_occnet (32x64x96 3D Occupancy) 带 640x352 旋转参数在实机上的真实 BPU 负载与主题/输出速率；
#   4. 恢复干净的 DStereoV2.4_int8 + YOLOv12n 双 BPU 管线 + :8090 桥接待命。

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
LOG_DIR="${SCRIPT_DIR}/logs"
OUT_FILE="${LOG_DIR}/2026-12-16-bpu-concurrency-occnet-live.txt"
mkdir -p "${LOG_DIR}"

echo "=== M2 RDK X5 Real-Silicon BPU Concurrency & OccNet Probe ===" | tee "${OUT_FILE}"
date -Is | tee -a "${OUT_FILE}"

sample_stats() {
    local tag="$1"
    local bpu temp mem
    bpu="$(cat /sys/devices/system/bpu/bpu0/ratio 2>/dev/null || echo NA)"
    temp="$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo NA)"
    mem="$(LC_ALL=C free -m | awk '/Mem:/ {print $3"/"$2"MB"}')"
    echo "[${tag}] bpu=${bpu}% temp_mC=${temp} mem=${mem}" | tee -a "${OUT_FILE}"
}

stop_stereo_stack() {
    pkill -f 'rdkx5_stereo_bridge.py' 2>/dev/null || true
    pkill -f 'stereonet_model_node' 2>/dev/null || true
    pkill -f 'component_container' 2>/dev/null || true
    pkill -f 'mipi_cam' 2>/dev/null || true
    pkill -f 'hobot_codec' 2>/dev/null || true
    pkill -f 'dnn_node_example' 2>/dev/null || true
    pkill -f 'hobot_dosod' 2>/dev/null || true
    pkill -f 'dstereo_occnet_node' 2>/dev/null || true
    pkill -f 'ros2 launch' 2>/dev/null || true
    sleep 2
}

start_stereonet_int8() {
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
            > /tmp/stereonet_int8.log 2>&1 < /dev/null &
    )
    sleep 7
}

start_shm_bridge() {
    # 硬件 JPU 管线：/StereoNetNode/rectify_left_image (nv12) -> /image_rect_jpeg -> /hbmem_img (shared_mem nv12)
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
            > /tmp/hobot_codec_enc.log 2>&1 < /dev/null &
        nohup ros2 launch hobot_codec hobot_codec_decode.launch.py \
            codec_channel:=1 \
            codec_in_mode:=ros \
            codec_in_format:=jpeg \
            codec_out_mode:=shared_mem \
            codec_out_format:=nv12 \
            codec_sub_topic:=/image_rect_jpeg \
            codec_pub_topic:=/hbmem_img \
            codec_input_framerate:=10 \
            > /tmp/hobot_codec_dec.log 2>&1 < /dev/null &
    )
    sleep 3
}

# 1. 启动 DStereoV2.4_int8 @ 10fps (带正确 GS130W 标定参数)
echo "--- [1] DStereoV2.4_int8 @ 10fps ---" | tee -a "${OUT_FILE}"
stop_stereo_stack
start_stereonet_int8
grep -E "Load model|sub rectified|baseline" /tmp/stereonet_int8.log | head -n 10 | tee -a "${OUT_FILE}" || true
sample_stats "stereonet_v24_int8_1"
sleep 1.5
sample_stats "stereonet_v24_int8_2"
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    timeout 6 ros2 topic hz /StereoNetNode/stereonet_depth 2>&1 | head -n 6 | tee -a "${OUT_FILE}" || true
)

# 2. 双 BPU 并发：DStereoV2.4_int8 + YOLOv12n
echo "--- [2] Dual-BPU Concurrency: DStereoV2.4_int8 + YOLOv12n ---" | tee -a "${OUT_FILE}"
start_shm_bridge
YOLOCFG="/opt/tros/humble/lib/dnn_node_example/config/yolov12workconfig.json"
RUN_DET_DIR="/tmp/dnn_det_work"
mkdir -p "${RUN_DET_DIR}"
ln -sfn /opt/tros/humble/lib/dnn_node_example/config "${RUN_DET_DIR}/config"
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
        > /tmp/dnn_yolo_live.log 2>&1 < /dev/null &
)
sleep 4
sample_stats "dual_bpu_v24_int8_plus_yolov12n_1"
sleep 1.5
sample_stats "dual_bpu_v24_int8_plus_yolov12n_2"
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    echo "Depth & YOLO Hz:" | tee -a "${OUT_FILE}"
    timeout 5 ros2 topic hz /StereoNetNode/stereonet_depth 2>&1 | head -n 5 | tee -a "${OUT_FILE}" || true
    timeout 5 ros2 topic hz /omni_yolo_det 2>&1 | head -n 5 | tee -a "${OUT_FILE}" || true
    timeout 4 ros2 topic echo --once /omni_yolo_det 2>&1 | head -n 35 | tee -a "${OUT_FILE}" || true
)
pkill -f 'dnn_node_example' 2>/dev/null || true
sleep 1

# 3. 双 BPU 并发探针：DStereoV2.4_int8 + DOSOD
echo "--- [3] Dual-BPU Concurrency Probe: DStereoV2.4_int8 + DOSOD ---" | tee -a "${OUT_FILE}"
RUN_DOSOD_DIR="/tmp/dosod_work"
mkdir -p "${RUN_DOSOD_DIR}"
ln -sfn /opt/tros/humble/lib/hobot_dosod/config "${RUN_DOSOD_DIR}/config"
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    cd "${RUN_DOSOD_DIR}"
    nohup ros2 run hobot_dosod hobot_dosod \
        --ros-args \
        -p feed_type:=1 \
        -p is_shared_mem_sub:=1 \
        -p msg_pub_topic_name:=/perception/detection/dosod \
        -p model_file_name:=config/dosod_mlp3x_l_rep-int8.bin \
        -p vocabulary_file_name:=config/offline_vocabulary.json \
        -p score_threshold:=0.25 \
        -p trigger_mode:=0 \
        -p class_mode:=0 \
        -p dump_raw_img:=0 \
        -p dump_render_img:=0 \
        > /tmp/dosod_live.log 2>&1 < /dev/null &
)
sleep 4
sample_stats "dual_bpu_v24_int8_plus_dosod_1"
sleep 1.5
sample_stats "dual_bpu_v24_int8_plus_dosod_2"
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    echo "DOSOD Hz:" | tee -a "${OUT_FILE}"
    timeout 5 ros2 topic hz /perception/detection/dosod 2>&1 | head -n 5 | tee -a "${OUT_FILE}" || true
    timeout 4 ros2 topic echo --once /perception/detection/dosod 2>&1 | head -n 30 | tee -a "${OUT_FILE}" || true
)
pkill -f 'hobot_dosod' 2>/dev/null || true
sleep 1

# 4. 实测 dstereo_occnet (32x64x96 3D Occupancy) 传递正确 640x352 参数
echo "--- [4] Real-Silicon dstereo_occnet (32x64x96 3D Occupancy) Probe ---" | tee -a "${OUT_FILE}"
stop_stereo_stack
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    nohup ros2 launch dstereo_occnet mipi_occ_node.launch.py \
        web_pub:=false \
        mipi_image_width:=640 \
        mipi_image_height:=352 \
        mipi_image_framerate:=10.0 \
        mipi_rotation:=90.0 \
        mipi_lpwm_enable:=True \
        mipi_channel:=0 \
        mipi_channel2:=2 \
        log_level:=warn \
        > /tmp/occnet_live.log 2>&1 < /dev/null &
)
sleep 7
sample_stats "dstereo_occnet_live_1"
sleep 1.5
sample_stats "dstereo_occnet_live_2"
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    echo "Active OccNet topics:" | tee -a "${OUT_FILE}"
    ros2 topic list | tee -a "${OUT_FILE}"
    timeout 6 ros2 topic hz /occ 2>&1 | head -n 5 | tee -a "${OUT_FILE}" || true
)
tail -n 20 /tmp/occnet_live.log | tee -a "${OUT_FILE}" || true

# 5. 恢复干净的 DStereoV2.4_int8 + YOLOv12n 双 BPU 管线 + :8090 桥接
echo "--- [5] Restoring DStereoV2.4_int8 + YOLOv12n Dual-BPU + :8090 bridge ---" | tee -a "${OUT_FILE}"
stop_stereo_stack
start_stereonet_int8
start_shm_bridge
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
        > /tmp/dnn_yolo_live.log 2>&1 < /dev/null &
    nohup python3 -B "${REPO_ROOT}/experiments/m2_world_brain/rdkx5_stereo_bridge.py" \
        --host 0.0.0.0 --port 8090 --depth-interval-ms 90 \
        > /tmp/rdkx5_stereo_bridge.log 2>&1 < /dev/null &
)
sleep 4
sample_stats "restored_dual_bpu_v24_int8_yolov12n"
curl --noproxy '*' -sf http://127.0.0.1:8090/health | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"
echo "=== DONE BPU Concurrency & OccNet Probe ===" | tee -a "${OUT_FILE}"
