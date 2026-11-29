#!/usr/bin/env bash
#
# 为 Ubuntu 24.04 (noble) 安装 Intel RealSense 驱动 / SDK (librealsense2)
# 适用机型: D435 / D435i / D455 / D405 / L515 等
#
# 用法:
#   sudo ./install_realsense.sh              # 安装 SDK + udev 规则 (推荐)
#   sudo ./install_realsense.sh --with-dkms  # 额外安装内核补丁模块 (见下方警告)
#
# 说明:
#   * 官方 apt 源: https://librealsense.intel.com/Debian/apt-repo  (支持 noble)
#   * 关键: 该源自 2026 年起改用新签名密钥 FB0B24895113F120,
#     但官网仍挂着 2023 年的旧公钥 (C8B3A55A6F3EFCDE), 直接照官网装会报
#     "NO_PUBKEY FB0B24895113F120 / 仓库未签名"。
#     本脚本内置新公钥, 不依赖那个失效文件。
#   * 不装 dkms 也能正常出图; dkms 只额外提供硬件时间戳 / HDR / 多机同步等特性,
#     且它需要给当前内核打补丁, 内核版本太新时会编译失败。
#
set -euo pipefail

REPO_URL="https://librealsense.intel.com/Debian/apt-repo"
KEYFILE="/etc/apt/keyrings/realsense-archive-key.asc"
LISTFILE="/etc/apt/sources.list.d/librealsense.list"
KEY_FPR="5381 411D 24E6 59FB 1819  5FA5 FB0B 2489 5113 F120"

WITH_DKMS=0
for arg in "$@"; do
    case "$arg" in
        --with-dkms) WITH_DKMS=1 ;;
        -h|--help) sed -n '2,18p' "$0"; exit 0 ;;
        *) echo "未知参数: $arg (可用: --with-dkms)"; exit 1 ;;
    esac
done

info()  { printf '\033[1;32m[+] %s\033[0m\n' "$*"; }
warn()  { printf '\033[1;33m[!] %s\033[0m\n' "$*"; }
step()  { printf '\n\033[1;36m== %s ==\033[0m\n' "$*"; }
die()   { printf '\033[1;31m[x] %s\033[0m\n' "$*" >&2; exit 1; }

# ---------- 0. 前置检查 ----------
[[ $EUID -eq 0 ]] || die "请用 root 运行: sudo ./install_realsense.sh"

# shellcheck disable=SC1091
. /etc/os-release
[[ "${ID:-}" == "ubuntu" ]] || die "此脚本仅针对 Ubuntu, 当前: ${PRETTY_NAME:-unknown}"
CODENAME="${VERSION_CODENAME:-}"
info "系统: ${PRETTY_NAME}  内核: $(uname -r)  架构: $(dpkg --print-architecture)"

case "$CODENAME" in
    noble|jammy|focal) ;;
    *) die "Intel 源不支持 '${CODENAME}', 支持 noble(24.04)/jammy(22.04)/focal(20.04)" ;;
esac

if lsusb 2>/dev/null | grep -q "8086:0b07"; then
    info "检测到 Intel RealSense D435 (8086:0b07)"
else
    warn "当前没有检测到 8086:0b07, 可先安装, 之后再插相机"
fi

# ---------- 1. 基础依赖 ----------
step "1/5 安装基础依赖"
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq || warn "apt update 有报错, 继续尝试"
apt-get install -y -qq --no-install-recommends \
    curl gnupg ca-certificates lsb-release \
    libusb-1.0-0 libudev1 v4l-utils rsync at || die "基础依赖安装失败"
info "完成"

# ---------- 2. 写入正确的签名公钥 ----------
step "2/5 配置 apt 源与签名公钥"
mkdir -p /etc/apt/keyrings
cat > "$KEYFILE" <<'PGPKEY'
-----BEGIN PGP PUBLIC KEY BLOCK-----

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
G86fpQCEaXVpIYeTGfKs/1Yaw2GN6Q3VpAs=
=TOPL
-----END PGP PUBLIC KEY BLOCK-----
PGPKEY
chmod 0644 "$KEYFILE"

# 校验公钥确实是指纹对应的那一把
if command -v gpg >/dev/null; then
    TMPG=$(mktemp -d)
    got=$(GNUPGHOME="$TMPG" gpg --with-colons --show-keys "$KEYFILE" 2>/dev/null \
          | awk -F: '/^fpr:/{print $10; exit}')
    rm -rf "$TMPG"
    if [[ -n "$got" && "$got" != "5381411D24E659FB18195FA5FB0B24895113F120" ]]; then
        die "公钥文件损坏 (实际指纹 ${got})"
    fi
fi
info "签名公钥已写入: $KEYFILE"
info "指纹: $KEY_FPR"

echo "deb [signed-by=${KEYFILE}] ${REPO_URL} ${CODENAME} main" > "$LISTFILE"
cat "$LISTFILE"

# ---------- 3. 更新索引 (只对 RealSense 源报错时中止) ----------
step "3/5 更新软件源索引"
set +e
UPD_OUT=$(apt-get update 2>&1)
UPD_RC=$?
set -e
if [[ $UPD_RC -ne 0 ]]; then
    echo "$UPD_OUT" | grep -E "^(E:|Err:|W: GPG)" | sed 's/^/    /' || true
    if echo "$UPD_OUT" | grep -qi "librealsense\|realsense"; then
        die "RealSense 源更新失败 (见上方报错)。常见原因: 网络不通 / 代理设置 / 公钥问题"
    fi
    warn "其它软件源更新失败, 但 RealSense 源正常, 继续"
fi
if ! ls /var/lib/apt/lists/*realsense* >/dev/null 2>&1; then
    die "RealSense 源索引未生成, 请检查 ${LISTFILE} 与网络"
fi
info "索引正常"

# ---------- 4. 安装 ----------
step "4/5 安装 librealsense2 (运行库 + 工具 + 头文件 + udev 规则)"
PKGS=(librealsense2 librealsense2-utils librealsense2-dev librealsense2-udev-rules)
if [[ $WITH_DKMS -eq 1 ]]; then
    warn "追加 librealsense2-dkms: 需要为内核 $(uname -r) 编译 uvcvideo 补丁, 新内核大概率失败"
    PKGS+=(librealsense2-dkms)
fi

if ! apt-get install -y --no-install-recommends "${PKGS[@]}"; then
    die "安装失败 (见上方 apt 报错)"
fi

# ---------- 5. 权限 / udev ----------
step "5/5 刷新 udev 规则并授权"
udevadm control --reload-rules || true
udevadm trigger || true

TARGET_USER="${SUDO_USER:-$USER}"
if id -nG "$TARGET_USER" | grep -qw video; then
    info "用户 ${TARGET_USER} 已在 video 组"
else
    usermod -aG video "$TARGET_USER" && info "已把 ${TARGET_USER} 加入 video 组 (需重新登录生效)"
fi
if getent group plugdev >/dev/null; then
    usermod -aG plugdev "$TARGET_USER" || true
fi

echo
info "安装版本: $(dpkg-query -W -f='${Version}' librealsense2)"
echo
info "设备枚举 (rs-enumerate-devices):"
if command -v rs-enumerate-devices >/dev/null; then
    rs-enumerate-devices -s || warn "枚举失败: 请拔插相机、确认已重新登录(组权限)、并检查是否用了 USB3 接口"
else
    warn "未找到 rs-enumerate-devices 命令"
fi
echo
info "下一步:"
echo "  1) 重新登录(注销再登录) 或执行 newgrp video, 让 video 组生效"
echo "  2) 运行图形界面:  realsense-viewer"
echo "  3) 运行检测脚本:  ./check_d435.sh"
echo
warn "重要: 请在终端里确认相机接在 USB 3.0 口上 (本机当前是 2.0 链路!), 详见 README_zh.md"
