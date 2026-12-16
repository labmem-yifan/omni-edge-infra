#!/usr/bin/env bash
set -euo pipefail

# RDK X5 (Ubuntu 22.04 aarch64) Docker CE + Compose 插件可复现安装与隔离基线配置脚本
# 功能：
#   1. 校验 Ubuntu 22.04 (jammy) 与 aarch64 架构，检查宿主机 cgroup v2 统一层级；
#   2. 配置 Docker 官方 APT 源并安装 docker-ce / containerd.io / docker-compose-plugin；
#   3. 写入 /etc/docker/daemon.json（开启 json-file 日志轮转上限，防写爆板载存储）；
#   4. 将目标用户（默认 sunrise）加入 docker 用户组；
#   5. 支持 --dry-run 离线打印完整命令序列而不改动宿主机。

TARGET_USER="sunrise"
DRY_RUN=0
APT_MIRROR="official"

usage() {
    cat <<'EOF'
用法: install_docker_rdkx5.sh [选项]

选项:
  --user <username>            加入 docker 组的非 root 用户名 (默认: sunrise)
  --mirror <official|tuna>     Docker APT 镜像源 (默认: official)
  --dry-run                    仅检查环境并打印将执行的安装与配置步骤，不做实际修改
  -h, --help                   显示帮助信息
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --user)
            TARGET_USER="${2:-}"
            if [[ -z "${TARGET_USER}" ]]; then
                echo "[ERROR] --user 不能为空" >&2
                exit 2
            fi
            shift 2
            ;;
        --mirror)
            APT_MIRROR="${2:-}"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] 未知参数: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

case "${APT_MIRROR}" in
    official)
        DOCKER_REPO_BASE="https://download.docker.com/linux/ubuntu"
        ;;
    tuna)
        DOCKER_REPO_BASE="https://mirrors.tuna.tsinghua.edu.cn/docker-ce/linux/ubuntu"
        ;;
    *)
        echo "[ERROR] 无效 --mirror=${APT_MIRROR}，仅支持 official | tuna" >&2
        exit 2
        ;;
esac

HOST_ARCH="$(uname -m)"
OS_CODENAME="jammy"
if [[ -r /etc/os-release ]]; then
    # shellcheck disable=SC1091
    source /etc/os-release
    OS_CODENAME="${VERSION_CODENAME:-jammy}"
fi

# 检查宿主机 cgroup v2 状态：M2 三容器硬隔离依赖 cgroup v2 (memory.max/cpuset.cpus/cpu.weight)
check_cgroup_v2() {
    if [[ -f /sys/fs/cgroup/cgroup.controllers ]]; then
        echo "[CGROUP-V2][OK] 检测到 unified cgroup v2 (/sys/fs/cgroup/cgroup.controllers 存在)"
        return 0
    fi
    local fstype="unknown"
    if command -v stat >/dev/null 2>&1 && [[ -d /sys/fs/cgroup ]]; then
        fstype="$(stat -fc %T /sys/fs/cgroup 2>/dev/null || echo unknown)"
    fi
    echo "[CGROUP-V2][WARN] 当前 /sys/fs/cgroup 文件系统类型为 '${fstype}'，未检测到 unified cgroup v2！" >&2
    echo "[CGROUP-V2][HINT] 请在 RDK X5 内核启动参数追加 systemd.unified_cgroup_hierarchy=1 后重启。" >&2
    return 1
}

DAEMON_JSON_CONTENT='{
  "log-driver": "json-file",
  "log-opts": {
    "max-size": "50m",
    "max-file": "3"
  },
  "exec-opts": ["native.cgroupdriver=systemd"]
}'

echo "[RDK-X5-DOCKER] arch=${HOST_ARCH}, codename=${OS_CODENAME}, target_user=${TARGET_USER}, mirror=${APT_MIRROR}, dry_run=${DRY_RUN}"

if [[ "${DRY_RUN}" -eq 1 ]]; then
    check_cgroup_v2 || true
    echo "[DRY-RUN] 1. 校验架构为 aarch64 / arm64 且系统为 Ubuntu 22.04 (jammy)"
    echo "[DRY-RUN] 2. 安装前置依赖: sudo apt-get update && sudo apt-get install -y ca-certificates curl gnupg"
    echo "[DRY-RUN] 3. 配置 Docker GPG 与源 (${DOCKER_REPO_BASE}, codename=${OS_CODENAME}, arch=arm64)"
    echo "           sudo install -m 0755 -d /etc/apt/keyrings"
    echo "           curl -fsSL ${DOCKER_REPO_BASE}/gpg | sudo tee /etc/apt/keyrings/docker.asc >/dev/null"
    echo "           echo \"deb [arch=arm64 signed-by=/etc/apt/keyrings/docker.asc] ${DOCKER_REPO_BASE} ${OS_CODENAME} stable\" | sudo tee /etc/apt/sources.list.d/docker.list"
    echo "[DRY-RUN] 4. 安装 Docker CE 与 Compose 插件:"
    echo "           sudo apt-get update && sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin"
    echo "[DRY-RUN] 5. 写入 /etc/docker/daemon.json（开启 json-file 日志轮转防写满 eMMC/TF 卡）:"
    echo "${DAEMON_JSON_CONTENT}"
    echo "[DRY-RUN] 6. 启动服务并授权用户组:"
    echo "           sudo systemctl enable --now docker && sudo systemctl restart docker"
    echo "           sudo usermod -aG docker ${TARGET_USER}"
    echo "[DRY-RUN] 7. 验收命令:"
    echo "           docker --version && docker compose version && docker info --format '{{.CgroupDriver}} {{.CgroupVersion}} {{.LoggingDriver}}'"
    exit 0
fi

# ---- 真机安装路径 ----
if [[ "${HOST_ARCH}" != "aarch64" && "${HOST_ARCH}" != "arm64" ]]; then
    echo "[ERROR] 本脚本面向 RDK X5 (aarch64)，当前架构为: ${HOST_ARCH}" >&2
    exit 2
fi

if [[ "${OS_CODENAME}" != "jammy" ]]; then
    echo "[WARN] 预期 Ubuntu 22.04 (jammy)，当前检测到 VERSION_CODENAME=${OS_CODENAME}" >&2
fi

if ! check_cgroup_v2; then
    echo "[ERROR] 宿主机未启用 cgroup v2，拒绝继续部署容器隔离基线。" >&2
    exit 3
fi

SUDO=""
if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
    if ! command -v sudo >/dev/null 2>&1; then
        echo "[ERROR] 非 root 执行且缺少 sudo 命令" >&2
        exit 2
    fi
    SUDO="sudo"
fi

echo "[STEP 1/5] 安装 APT HTTPS 与 GPG 依赖..."
${SUDO} apt-get update
${SUDO} apt-get install -y ca-certificates curl gnupg

echo "[STEP 2/5] 添加 Docker 官方 GPG 密钥与 Ubuntu ${OS_CODENAME} arm64 源..."
${SUDO} install -m 0755 -d /etc/apt/keyrings
curl -fsSL "${DOCKER_REPO_BASE}/gpg" | ${SUDO} tee /etc/apt/keyrings/docker.asc >/dev/null
${SUDO} chmod a+r /etc/apt/keyrings/docker.asc

ARCH_DPKG="$(dpkg --print-architecture)"
echo "deb [arch=${ARCH_DPKG} signed-by=/etc/apt/keyrings/docker.asc] ${DOCKER_REPO_BASE} ${OS_CODENAME} stable" \
    | ${SUDO} tee /etc/apt/sources.list.d/docker.list >/dev/null

echo "[STEP 3/5] 安装 docker-ce 与 docker-compose-plugin..."
${SUDO} apt-get update
${SUDO} apt-get install -y \
    docker-ce \
    docker-ce-cli \
    containerd.io \
    docker-buildx-plugin \
    docker-compose-plugin

echo "[STEP 4/5] 配置 /etc/docker/daemon.json（json-file 日志轮转上限 max-size=50m, max-file=3）..."
${SUDO} mkdir -p /etc/docker
TMP_DAEMON_JSON="$(mktemp)"
printf '%s\n' "${DAEMON_JSON_CONTENT}" > "${TMP_DAEMON_JSON}"
${SUDO} install -m 0644 "${TMP_DAEMON_JSON}" /etc/docker/daemon.json
rm -f "${TMP_DAEMON_JSON}"

${SUDO} systemctl enable --now docker
${SUDO} systemctl restart docker

echo "[STEP 5/5] 将用户 ${TARGET_USER} 加入 docker 组..."
if ! id "${TARGET_USER}" >/dev/null 2>&1; then
    echo "[ERROR] 系统用户不存在: ${TARGET_USER}" >&2
    exit 2
fi
${SUDO} usermod -aG docker "${TARGET_USER}"

echo "[VERIFY] Docker 与 cgroup v2 状态:"
${SUDO} docker --version
${SUDO} docker compose version
${SUDO} docker info --format 'CgroupDriver={{.CgroupDriver}} CgroupVersion={{.CgroupVersion}} LoggingDriver={{.LoggingDriver}}'
echo "[DONE] 安装完成，请重新登录或执行 'newgrp docker' 使 ${TARGET_USER} 组权限生效。"
