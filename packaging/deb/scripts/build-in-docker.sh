#!/bin/bash
# SPDX-FileCopyrightText: 2026 ArcheBase
# SPDX-License-Identifier: MulanPSL-2.0

set -e

# =============================================================================
# Axon Docker Package Build Script
# =============================================================================
# Builds Debian packages inside Docker containers for reproducible builds.
# Usage:
#   build-in-docker.sh [standalone|ros2|ros1|udp|all]
#   build-in-docker.sh --distro <humble|jazzy|noetic>
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$(dirname "${SCRIPT_DIR}")/../.." && pwd)"
DOCKER_DIR="${PROJECT_ROOT}/docker"
OUTPUT_DIR="${PROJECT_ROOT}/packaging/deb/output"

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

log_info() {
    echo -e "${GREEN}[INFO]${NC} $1"
}

log_warn() {
    echo -e "${YELLOW}[WARN]${NC} $1"
}

log_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

log_section() {
    echo -e "${BLUE}=== $1 ===${NC}"
}

first_non_empty_env() {
    local var_name=""
    local value=""

    for var_name in "$@"; do
        value="${!var_name:-}"
        if [ -n "$value" ]; then
            printf "%s" "$value"
            return 0
        fi
    done

    return 1
}

docker_info_proxy_field() {
    local field="$1"
    local value=""

    value="$(docker info --format "{{.${field}}}" 2>/dev/null || true)"
    if [ "$value" = "<no value>" ]; then
        value=""
    fi
    printf "%s" "$value"
}

use_docker_info_proxy_fallback() {
    local mode="${AXON_PACKAGE_USE_DOCKER_INFO_PROXY:-auto}"
    local host_os=""

    case "$mode" in
        1|true|TRUE|yes|YES|on|ON) return 0 ;;
        0|false|FALSE|no|NO|off|OFF) return 1 ;;
    esac

    host_os="$(uname -s 2>/dev/null || true)"
    [ "$host_os" != "Darwin" ]
}

proxy_for_container() {
    local proxy="$1"

    if [ -n "$proxy" ]; then
        case "$proxy" in
            *://*) ;;
            *) proxy="http://${proxy}" ;;
        esac
    fi
    proxy="${proxy//\/\/127.0.0.1/\/\/host.docker.internal}"
    proxy="${proxy//\/\/localhost/\/\/host.docker.internal}"
    proxy="${proxy//\/\/\[::1\]/\/\/host.docker.internal}"
    printf "%s" "$proxy"
}

detect_host_country_code() {
    local country="${AXON_PACKAGE_COUNTRY:-}"

    if [ -z "$country" ] && command -v curl &> /dev/null; then
        country="$(curl -fsSL --max-time 8 https://ipinfo.io/country 2>/dev/null || true)"
    fi
    if [ -z "$country" ] && command -v curl &> /dev/null; then
        country="$(curl -fsSL --max-time 8 https://ifconfig.co/country-iso 2>/dev/null || true)"
    fi

    country="$(printf "%s" "$country" | tr -d '[:space:]' | tr '[:lower:]' '[:upper:]')"
    printf "%.2s" "$country"
}

configure_package_apt_mirror_args() {
    local requested="${AXON_PACKAGE_APT_MIRROR:-auto}"
    local country=""

    case "$requested" in
        ""|auto)
            country="$(detect_host_country_code)"
            if [ "$country" = "CN" ]; then
                AXON_PACKAGE_APT_MIRROR="tsinghua"
            else
                AXON_PACKAGE_APT_MIRROR="default"
            fi
            ;;
        cn|CN|china|China|tsinghua|tuna)
            AXON_PACKAGE_APT_MIRROR="tsinghua"
            ;;
        default|none|off|http://*|https://*)
            AXON_PACKAGE_APT_MIRROR="$requested"
            ;;
        *)
            log_warn "Unsupported AXON_PACKAGE_APT_MIRROR='${requested}', using default Ubuntu apt mirror"
            AXON_PACKAGE_APT_MIRROR="default"
            ;;
    esac

    export AXON_PACKAGE_APT_MIRROR
    DOCKER_APT_MIRROR_BUILD_ARGS=(--build-arg "AXON_APT_MIRROR=${AXON_PACKAGE_APT_MIRROR}")
}

configure_docker_proxy_args() {
    local host_http_proxy="${AXON_PACKAGE_HTTP_PROXY:-}"
    local host_https_proxy="${AXON_PACKAGE_HTTPS_PROXY:-}"
    local host_all_proxy="${AXON_PACKAGE_ALL_PROXY:-}"
    local host_no_proxy="${AXON_PACKAGE_NO_PROXY:-}"
    local http_proxy_value=""
    local https_proxy_value=""
    local all_proxy_value=""
    local no_proxy_value=""

    if [ -z "$host_http_proxy" ]; then
        host_http_proxy="$(first_non_empty_env HTTP_PROXY http_proxy HTTPPROXY || true)"
    fi
    if [ -z "$host_https_proxy" ]; then
        host_https_proxy="$(first_non_empty_env HTTPS_PROXY https_proxy HTTPSPROXY || true)"
    fi
    if [ -z "$host_all_proxy" ]; then
        host_all_proxy="$(first_non_empty_env ALL_PROXY all_proxy ALLPROXY || true)"
    fi
    if [ -z "$host_no_proxy" ]; then
        host_no_proxy="$(first_non_empty_env NO_PROXY no_proxy NOPROXY || true)"
    fi

    if [ -z "$host_http_proxy" ] && [ -z "$host_https_proxy" ] && [ -z "$host_all_proxy" ] && use_docker_info_proxy_fallback; then
        host_http_proxy="$(docker_info_proxy_field HTTPProxy)"
        host_https_proxy="$(docker_info_proxy_field HTTPSProxy)"
        if [ -z "$host_no_proxy" ]; then
            host_no_proxy="$(docker_info_proxy_field NoProxy)"
        fi
    fi

    http_proxy_value="$(proxy_for_container "${host_http_proxy:-${host_https_proxy:-$host_all_proxy}}")"
    https_proxy_value="$(proxy_for_container "${host_https_proxy:-${host_http_proxy:-$host_all_proxy}}")"
    all_proxy_value="$(proxy_for_container "$host_all_proxy")"
    no_proxy_value="${host_no_proxy:-localhost,127.0.0.1,::1}"

    if [ -z "$http_proxy_value" ] && [ -z "$https_proxy_value" ] && [ -z "$all_proxy_value" ]; then
        AXON_PACKAGE_PROXY_INHERITED=0
        return
    fi

    AXON_PACKAGE_PROXY_INHERITED=1
    DOCKER_HOST_GATEWAY_ARGS=(--add-host=host.docker.internal:host-gateway)

    if [ -n "$http_proxy_value" ]; then
        DOCKER_PROXY_BUILD_ARGS+=(--build-arg "HTTP_PROXY=${http_proxy_value}" --build-arg "http_proxy=${http_proxy_value}")
        DOCKER_PROXY_RUN_ARGS+=(-e "HTTP_PROXY=${http_proxy_value}" -e "http_proxy=${http_proxy_value}")
    fi
    if [ -n "$https_proxy_value" ]; then
        DOCKER_PROXY_BUILD_ARGS+=(--build-arg "HTTPS_PROXY=${https_proxy_value}" --build-arg "https_proxy=${https_proxy_value}")
        DOCKER_PROXY_RUN_ARGS+=(-e "HTTPS_PROXY=${https_proxy_value}" -e "https_proxy=${https_proxy_value}")
    fi
    if [ -n "$all_proxy_value" ]; then
        DOCKER_PROXY_BUILD_ARGS+=(--build-arg "ALL_PROXY=${all_proxy_value}" --build-arg "all_proxy=${all_proxy_value}")
        DOCKER_PROXY_RUN_ARGS+=(-e "ALL_PROXY=${all_proxy_value}" -e "all_proxy=${all_proxy_value}")
    fi
    if [ -n "$no_proxy_value" ]; then
        DOCKER_PROXY_BUILD_ARGS+=(--build-arg "NO_PROXY=${no_proxy_value}" --build-arg "no_proxy=${no_proxy_value}")
        DOCKER_PROXY_RUN_ARGS+=(-e "NO_PROXY=${no_proxy_value}" -e "no_proxy=${no_proxy_value}")
    fi
}

prefetch_docker_sources_if_needed() {
    case "$DOCKERFILE" in
        Dockerfile.package-standalone-*)
            log_section "Prefetching Docker Package Sources"
            AXON_PACKAGE_SOURCE_CACHE_DIR="${PROJECT_ROOT}/packaging/deb/source-cache" \
                "${SCRIPT_DIR}/prefetch-docker-sources.sh"
            ;;
    esac
}

# Check if Docker is available
if ! command -v docker &> /dev/null; then
    log_error "Docker not found. Please install Docker first."
    exit 1
fi

DOCKER_PROXY_BUILD_ARGS=()
DOCKER_PROXY_RUN_ARGS=()
DOCKER_HOST_GATEWAY_ARGS=()
DOCKER_APT_MIRROR_BUILD_ARGS=()
AXON_PACKAGE_PROXY_INHERITED="${AXON_PACKAGE_PROXY_INHERITED:-0}"
configure_package_apt_mirror_args
configure_docker_proxy_args

# Create output directory
mkdir -p "${OUTPUT_DIR}"

# Parse arguments
BUILD_TYPE="${1:-standalone}"
ROS_DISTRO="${ROS_DISTRO:-humble}"
UBUNTU_DISTRO="${UBUNTU_DISTRO:-jammy}"  # focal|jammy|noble

case "$BUILD_TYPE" in
    standalone)
        # Build for all Ubuntu versions or specific one
        if [ -n "$UBUNTU_DISTRO_OVERRIDE" ]; then
            UBUNTU_DISTRO="$UBUNTU_DISTRO_OVERRIDE"
        fi
        DOCKERFILE="Dockerfile.package-standalone-${UBUNTU_DISTRO}"
        BUILD_SCRIPT="build-standalone.sh"
        IMAGE_NAME="axon-package-standalone-${UBUNTU_DISTRO}"
        ;;
    standalone-focal|standalone-jammy|standalone-noble)
        UBUNTU_DISTRO="${BUILD_TYPE#standalone-}"
        DOCKERFILE="Dockerfile.package-standalone-${UBUNTU_DISTRO}"
        BUILD_SCRIPT="build-standalone.sh"
        IMAGE_NAME="axon-package-standalone-${UBUNTU_DISTRO}"
        ;;
    ros2)
        DOCKERFILE="Dockerfile.package-ros2.${ROS_DISTRO}"
        BUILD_SCRIPT="build-ros2.sh"
        IMAGE_NAME="axon-package-ros2-${ROS_DISTRO}"
        # Map ROS2 distro to Ubuntu distro
        case "$ROS_DISTRO" in
            humble) UBUNTU_DISTRO="jammy" ;;
            jazzy) UBUNTU_DISTRO="noble" ;;
            rolling) UBUNTU_DISTRO="noble" ;;
            *) UBUNTU_DISTRO="jammy" ;;
        esac
        ;;
    ros1)
        DOCKERFILE="Dockerfile.package-ros1"
        BUILD_SCRIPT="build-ros1.sh"
        IMAGE_NAME="axon-package-ros1"
        ROS_DISTRO="noetic"
        UBUNTU_DISTRO="focal"
        ;;
    udp)
        # UDP plugin uses standalone image (no ROS required)
        UBUNTU_DISTRO="${UBUNTU_DISTRO:-jammy}"
        DOCKERFILE="Dockerfile.package-standalone-${UBUNTU_DISTRO}"
        BUILD_SCRIPT="build-udp.sh"
        IMAGE_NAME="axon-package-standalone-${UBUNTU_DISTRO}"
        ;;
    udp-focal|udp-jammy|udp-noble)
        UBUNTU_DISTRO="${BUILD_TYPE#udp-}"
        DOCKERFILE="Dockerfile.package-standalone-${UBUNTU_DISTRO}"
        BUILD_SCRIPT="build-udp.sh"
        IMAGE_NAME="axon-package-standalone-${UBUNTU_DISTRO}"
        ;;
    all)
        log_section "Building All Packages in Docker"
        overall_status=0

        # Build standalone packages for all Ubuntu versions
        for ubuntu_distro in focal jammy noble; do
            if [ -f "${DOCKER_DIR}/Dockerfile.package-standalone-${ubuntu_distro}" ]; then
                log_section "Building Standalone Packages for Ubuntu ${ubuntu_distro}"
                if ! "$0" "standalone-${ubuntu_distro}"; then
                    log_warn "Failed to build standalone for ${ubuntu_distro}"
                    overall_status=1
                fi
            fi
        done

        # Build ROS2 packages if Dockerfile exists
        for distro in humble jazzy; do
            if [ -f "${DOCKER_DIR}/Dockerfile.package-ros2.${distro}" ]; then
                log_section "Building ROS2 ${distro} Packages"
                if ! "$0" --distro "$distro"; then
                    log_warn "Failed to build ROS2 ${distro}"
                    overall_status=1
                fi
            fi
        done

        # Build ROS1 packages if Dockerfile exists
        if [ -f "${DOCKER_DIR}/Dockerfile.package-ros1" ]; then
            log_section "Building ROS1 Noetic Packages"
            if ! "$0" ros1; then
                log_warn "Failed to build ROS1 packages"
                overall_status=1
            fi
        fi

        # Build UDP plugin for all Ubuntu versions
        for ubuntu_distro in focal jammy noble; do
            if [ -f "${DOCKER_DIR}/Dockerfile.package-standalone-${ubuntu_distro}" ]; then
                log_section "Building UDP Plugin for Ubuntu ${ubuntu_distro}"
                if ! "$0" "udp-${ubuntu_distro}"; then
                    log_warn "Failed to build UDP plugin for ${ubuntu_distro}"
                    overall_status=1
                fi
            fi
        done

        log_section "All Docker Builds Complete"
        exit "$overall_status"
        ;;
    --distro)
        # Allow specifying distro directly
        ROS_DISTRO="$2"
        DOCKERFILE="Dockerfile.package-ros2.${ROS_DISTRO}"
        BUILD_SCRIPT="build-ros2.sh"
        IMAGE_NAME="axon-package-ros2-${ROS_DISTRO}"
        ;;
    *)
        log_error "Unknown build type: $BUILD_TYPE"
        echo "Usage: $0 [standalone[-focal|-jammy|-noble]|ros2|ros1|udp[-focal|-jammy|-noble]|all|--distro <name>]"
        exit 1
        ;;
esac

# Verify Dockerfile exists
DOCKERFILE_PATH="${DOCKER_DIR}/${DOCKERFILE}"
if [ ! -f "$DOCKERFILE_PATH" ]; then
    log_error "Dockerfile not found: $DOCKERFILE_PATH"
    exit 1
fi

prefetch_docker_sources_if_needed

log_section "Building ${IMAGE_NAME} Image"
if [ "${AXON_PACKAGE_PROXY_INHERITED}" -eq 1 ]; then
    log_info "Host proxy inherited for Docker package builds."
fi
if [ "${AXON_PACKAGE_APT_MIRROR}" != "default" ] && [ "${AXON_PACKAGE_APT_MIRROR}" != "none" ] && [ "${AXON_PACKAGE_APT_MIRROR}" != "off" ]; then
    log_info "Using ${AXON_PACKAGE_APT_MIRROR} Ubuntu apt mirror for Docker package builds."
fi

# Build Docker image
if docker build "${DOCKER_HOST_GATEWAY_ARGS[@]}" "${DOCKER_APT_MIRROR_BUILD_ARGS[@]}" "${DOCKER_PROXY_BUILD_ARGS[@]}" -t "$IMAGE_NAME" -f "$DOCKERFILE_PATH" "${PROJECT_ROOT}"; then
    log_info "Docker image built successfully"
else
    log_error "Failed to build Docker image"
    exit 1
fi

# Create a container to build the packages
log_section "Building Packages in Container"

# Run build in container
docker run --rm \
    "${DOCKER_HOST_GATEWAY_ARGS[@]}" \
    "${DOCKER_PROXY_RUN_ARGS[@]}" \
    -v "${PROJECT_ROOT}:/axon:rw" \
    -e ROS_DISTRO="${ROS_DISTRO}" \
    -e DISTRO="${UBUNTU_DISTRO}" \
    -e OUTPUT_SUFFIX="${OUTPUT_SUFFIX:-}" \
    -e VERSION="${VERSION}" \
    -w /axon \
    "$IMAGE_NAME" \
    "/usr/local/bin/${BUILD_SCRIPT}" || {
        log_error "Build failed in container"
        exit 1
    }

# Ensure output directory has correct permissions
docker run --rm \
    "${DOCKER_HOST_GATEWAY_ARGS[@]}" \
    -v "${PROJECT_ROOT}:/axon:rw" \
    -w /axon \
    "$IMAGE_NAME" \
    chown -R "$(id -u):$(id -g)" packaging/deb/output 2>/dev/null || true

log_section "Docker Build Complete"

# Show built packages (check subdirectories too)
if [ -d "$OUTPUT_DIR" ]; then
    log_info "Packages created:"
    found=$(find "${OUTPUT_DIR}" -name "*.deb" -type f 2>/dev/null | wc -l)
    if [ "$found" -gt 0 ]; then
        find "${OUTPUT_DIR}" -name "*.deb" -type f -exec ls -lh {} \;
    else
        log_warn "No packages found in ${OUTPUT_DIR}"
    fi
else
    log_warn "Output directory not found: ${OUTPUT_DIR}"
fi

log_info "==================================================================="
