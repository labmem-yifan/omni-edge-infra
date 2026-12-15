#!/usr/bin/env bash
set -e

# RDK X5 原生 BPU 量化对比 + 满载隔离压测 + 策略 X 故障断流实测脚本
# 覆盖：
#   Stage 1: 25fps BPU 98%+ 满载 + Core 0-1 20MB 同步黑匣子写盘 + Core 2-5 4核 CPU 压测下的 Core 6 cyclictest
#   Stage 2: 策略 X (SIGKILL 击杀双目感知进程) -> 校验 :8090 网关保活与 LocalSafetyShield PERCEPTION_STALE 锁零
#   Stage 3: hrt_model_exec BPU 量化基准 (DStereoV2.5_int16 vs V2.5_int16_96 vs V2.4_int8)
#   Stage 4: 切回更低功耗/降温的 10fps 双目实流并验活 :8090 桥接服务

REPORT="/tmp/m2_bpu_bench_report.txt"
: > "${REPORT}"

log() {
    echo "$*" | tee -a "${REPORT}"
}

log "=== M2 RDK X5 BPU & ISOLATION BENCHMARK ($(date '+%Y-%m-%d %H:%M:%S')) ==="
log ""

log "--- [Stage 0] Pre-Stress Thermal & Bridge Health ---"
sudo hrut_somstatus | head -n 22 | tee -a "${REPORT}"
log "Bridge pre-health: $(curl -s http://127.0.0.1:8090/health || echo UNREACHABLE)"
log ""

log "--- [Stage 1] 15s Concurrent Stress: BPU 98% + Core0-1 20MB Sync IO + Core2-5 4xCPU + Core6 cyclictest ---"
T_IO_START="$(date +%s%N)"
taskset -c 0,1 bash -c 'dd if=/dev/urandom of=/tmp/blackbox_burst.mcap.tmp bs=1M count=20 oflag=sync status=none && mv /tmp/blackbox_burst.mcap.tmp /tmp/blackbox_burst.mcap' &
IO_PID=$!

taskset -c 2,3,4,5 stress-ng --cpu 4 --timeout 15s --quiet &
STRESS_PID=$!

CYC_OUT="$(sudo cyclictest -t1 -p80 -a 6 -i 1000 -D 15s -q 2>&1 || true)"
wait "${IO_PID}" || true
T_IO_END="$(date +%s%N)"
IO_MS="$(( (T_IO_END - T_IO_START) / 1000000 ))"
wait "${STRESS_PID}" || true

log "Core 0-1 20MB atomic oflag=sync blackbox write elapsed: ${IO_MS} ms"
log "Core 6 cyclictest (prio=80, 1ms interval, 15s under BPU+IO+4CPU stress):"
echo "${CYC_OUT}" | tee -a "${REPORT}"
log "Post-stress SoC status:"
sudo hrut_somstatus | head -n 14 | tee -a "${REPORT}"
log ""

log "--- [Stage 2] Policy X: SIGKILL Stereo Perception while :8090 Bridge Survives ---"
PRE_RES="$(curl -s -X POST http://127.0.0.1:8090/action -H 'Content-Type: application/json' -d '{"action_primitive":"approach","target_vx_m_s":0.45,"target_wz_rad_s":0.0,"model":"policy-x-pre"}' || echo FAILED)"
log "Pre-kill POST /action (approach 0.45m/s): ${PRE_RES}"

sudo killall -9 stereonet_model_node mipi_cam hobot_codec_republish websocket component_container component_container_mt component_container_isolated nginx 2>/dev/null || true
sleep 0.7

POST_RES="$(curl -s -X POST http://127.0.0.1:8090/action -H 'Content-Type: application/json' -d '{"action_primitive":"approach","target_vx_m_s":0.45,"target_wz_rad_s":0.0,"model":"policy-x-post"}' || echo FAILED)"
POST_HEALTH="$(curl -s http://127.0.0.1:8090/health || echo FAILED)"
log "Post-kill +700ms POST /action (approach 0.45m/s): ${POST_RES}"
log "Bridge post-kill /health (must remain alive): ${POST_HEALTH}"
log ""

log "--- [Stage 3] BPU Model Quantization Benchmark (hrt_model_exec perf) ---"
MODEL_DIR="/opt/tros/humble/share/hobot_stereonet/config"
for MODEL_NAME in DStereoV2.5_int16.bin DStereoV2.5_int16_96.bin DStereoV2.4_int8.bin; do
    MODEL_PATH="${MODEL_DIR}/${MODEL_NAME}"
    if [[ ! -f "${MODEL_PATH}" ]]; then
        log "[SKIP] Missing ${MODEL_PATH}"
        continue
    fi
    for TH in 1 4; do
        CNT=40
        if [[ "${TH}" -eq 4 ]]; then
            CNT=80
        fi
        log "[BPU-PERF] model=${MODEL_NAME} threads=${TH} frames=${CNT}"
        PERF_RAW="$(sudo hrt_model_exec perf --model_file "${MODEL_PATH}" --thread_num "${TH}" --frame_count "${CNT}" 2>&1 || true)"
        echo "${PERF_RAW}" | grep -i -e "fps" -e "latency" -e "average" -e "thread" -e "frame" -e "error" | tail -n 12 | tee -a "${REPORT}"
    done
done
log ""

log "--- [Stage 4] Restore Cooler 10fps Stereo Pipeline + Verify :8090 Bridge ---"
rm -f /tmp/blackbox_burst.mcap /tmp/blackbox_burst.mcap.tmp
set +u
source /opt/tros/humble/setup.bash
nohup ros2 launch hobot_stereonet stereonet_model_web_visual_component.launch.py \
  stereonet_model_file_path:=/opt/tros/humble/share/hobot_stereonet/config/DStereoV2.5_int16.bin \
  mipi_rotation:=90.0 mipi_lpwm_enable:=True \
  mipi_image_width:=640 mipi_image_height:=352 mipi_image_framerate:=10.0 \
  mipi_channel:=0 mipi_channel2:=2 > /tmp/stereonet.log 2>&1 < /dev/null &
sleep 11

log "Restored 10fps bridge health: $(curl -s http://127.0.0.1:8090/health || echo FAILED)"
log "Restored 10fps SoC thermal & BPU status:"
sudo hrut_somstatus | head -n 22 | tee -a "${REPORT}"
log ""
log "=== BENCHMARK COMPLETE ==="
