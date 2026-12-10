#!/bin/bash
# Build the camera driver for one platform, on the board itself.
#
#   tools/build.sh <platform> [options] [-- build-script options]
#   tools/build.sh --list
#
#   tools/build.sh jetson                     build
#   tools/build.sh jetson --board CS          build for the CS camera board
#   tools/build.sh jetson --install --reboot  build, install, reboot
#   tools/build.sh jetson -- --ko-only        pass options to the platform's
#                                             own build script (build_camera.sh)
#
# To add a platform: add its name to PLATFORMS and a case to build_platform
# below. Each case runs the BSP's own build script; the output lands where
# that script puts it, as when it runs by hand.

set -euo pipefail

die() { echo "Error: $*" >&2; exit 1; }

TOOLS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DRIVER="$(cd "${TOOLS}/.." && pwd)"
REPO="$(git -C "${DRIVER}" rev-parse --show-toplevel 2>/dev/null || true)"

PLATFORMS=(jetson)

# Jetson (L4T R36/R39, JetPack 6/7)
JETSON_DIR="${DRIVER}/platform/Jetson/cndcam_jetson_bsp"

usage() {
	cat <<EOF
Usage: $(basename "$0") <platform> [OPTIONS] [-- BUILD_SCRIPT_OPTIONS]
       $(basename "$0") --list

Platforms: ${PLATFORMS[*]}

  --install         After the build, install it on this board
  --reboot          With --install: reboot afterwards
  --jetpack 6|7     Select the JetPack version for the Jetson build
                    (default: detect on board)
  --board ES|CS     Select the S5K3LUSX camera board revision (default ES)
  --list            List the platforms
  -h, --help        Show this help
  --                Everything after it goes to the platform's build script

jetson:
  Runs build_camera.sh on the Jetson.
  build_camera.sh options (after --): --ko-only --dtbo-only --board
  --install packages out/ with package.sh into a .deb (cndcam-camera),
  installs it with dpkg -i, and installs the udev rule that lets the video
  group write the calibration EEPROMs (${EEPROM_RULE}), and adds the
  camera overlay to the default boot entry of ${EXTLINUX}.
  sudo asks for the password once. Reboot to apply.
  The package's Maintainer is \$MAINTAINER, else the answer saved in
  ~/.config/cndcam/maintainer, else git's user.name <user.email>, else it asks
  before the build and saves the answer there.
EOF
}

# The BSP is a git submodule; say how to fetch it when it is not there.
need_script() {
	[ -x "$1/$2" ] || die "$1/$2 is missing.
  The BSP is a git submodule; fetch it with:
    git -C ${REPO:-.} submodule update --init ${1#${REPO}/}"
}

# The udev rule that lets the video group write the s5k3lu calibration
# EEPROMs (nvmem) without sudo; from apps/calib_flash/udev in the BSP's
# development repository. Written when missing or different, kept as is when
# it already matches.
EEPROM_RULE=/etc/udev/rules.d/99-s5k3lu-eeprom.rules

eeprom_rule() {
	cat <<'EOF'
# SPDX-License-Identifier: GPL-2.0-only
#
# Let a non-root factory tool write the 3LU calibration EEPROMs -- both the
# board 24AA128 (s5k3lu-<bus>-<addr>) and the module GT24P64H
# (s5k3lu-<bus>-<addr>-module); KERNEL=="s5k3lu-*" matches both.
#
# The driver registers the part as an nvmem device with root_only = false, so
# the core already publishes 0644 -- any user can READ the calibration without
# this file. This rule exists only so that writing does not need root either.
#
# nvmem exposes a sysfs attribute rather than a node in /dev, and udev's
# MODE=/GROUP= only apply to device nodes, so the permissions have to be set by
# running chgrp/chmod on the attribute.
#
# Remove this file if writes should stay root-only -- that is the safer default
# for a shipped unit. Installed by libcndcam resource/driver/tools/build.sh.
SUBSYSTEM=="nvmem", KERNEL=="s5k3lu-*", ACTION=="add|change", \
    RUN+="/bin/sh -c 'chgrp video /sys%p/nvmem && chmod 0664 /sys%p/nvmem'"
EOF
}

install_eeprom_rule() {
	if [ -f "${EEPROM_RULE}" ] && eeprom_rule | cmp -s - "${EEPROM_RULE}"; then
		echo "  ${EEPROM_RULE}: up to date"
	else
		if [ -e "${EEPROM_RULE}" ]; then
			# .bak does not end in .rules, so udev ignores it.
			sudo cp -a "${EEPROM_RULE}" "${EEPROM_RULE}.bak"
			echo "  ${EEPROM_RULE}: differed, replaced (old one kept as ${EEPROM_RULE}.bak)"
		else
			echo "  ${EEPROM_RULE}: installed"
		fi
		eeprom_rule | sudo tee "${EEPROM_RULE}" >/dev/null
		sudo chmod 0644 "${EEPROM_RULE}"
		sudo udevadm control --reload
	fi
	id -nG | tr ' ' '\n' | grep -qx video \
		|| echo "  WARNING: $(id -un) is not in group video; run: sudo usermod -aG video $(id -un)"
}

# The camera overlay the package installs, and the boot config whose DEFAULT
# entry has to list it for the overlay to be applied.
EXTLINUX=/boot/extlinux/extlinux.conf
DTBO=/boot/tegra234-p3767-camera-p3768-s5k3lusx-gmsl.dtbo

# Print extlinux.conf with the DEFAULT entry set up to apply ${DTBO}:
#  - OVERLAYS: ${DTBO} appended to the entry's OVERLAYS line, or a new
#    OVERLAYS line after its APPEND line.
#  - FDT: when the entry has no FDT line, "FDT <fdt>" after its LINUX line.
#    UEFI applies OVERLAYS only to a DTB named by FDT; without one it boots the
#    DTB in flash and ignores the overlays. An existing FDT line is kept.
# Exit 2 when nothing needs changing, 3 when there is no DEFAULT entry.
extlinux_with_overlay() {
	awk -v dtbo="${DTBO}" -v fdt="$1" '
		{ line[NR] = $0; lab[NR] = cur }
		$1 == "DEFAULT" { def = $2 }
		$1 == "LABEL"   { cur = $2; lab[NR] = cur }
		END {
			if (def == "") exit 3
			for (i = 1; i <= NR; i++) {
				if (lab[i] != def) continue
				first = first ? first : i
				split(line[i], f)
				if (f[1] == "OVERLAYS") ov = i
				if (f[1] == "APPEND") ap = i
				if (f[1] == "LINUX") lx = i
				if (f[1] == "FDT") fd = i
				if (line[i] ~ /[^ \t]/) last = i
			}
			if (!first) exit 3
			if (ov) {
				split(line[ov], f)
				n = split(f[2], o, ",")
				for (k = 1; k <= n; k++) if (o[k] == dtbo) has = 1
			}
			need_fdt = !fd && fdt != ""
			if (has && !need_fdt) exit 2
			match(line[ap ? ap : last], /^[ \t]*/)
			ind = substr(line[ap ? ap : last], 1, RLENGTH)
			if (!has && ov) {
				sub(/[ \t]+$/, "", line[ov])
				line[ov] = line[ov] (f[2] == "" ? " " : ",") dtbo
			} else if (!has) {
				at = ap ? ap : last
				add = ind "OVERLAYS " dtbo
			}
			if (need_fdt) {
				fat = lx ? lx : first
				fadd = ind "FDT " fdt
			}
			for (i = 1; i <= NR; i++) {
				print line[i]
				if (i == fat) print fadd
				if (i == at) print add
			}
		}' "${EXTLINUX}"
}

# The kernel DTB that FDT names: the one /boot/dtb holds (the kernel package
# installs this board's DTB there). Prints nothing unless there is exactly one.
kernel_dtb() {
	local d=(/boot/dtb/kernel_*.dtb)
	[ "${#d[@]}" -eq 1 ] && [ -f "${d[0]}" ] && echo "${d[0]}"
	return 0
}

# Make the DEFAULT boot entry apply the camera overlay. The old file is kept as
# extlinux.conf.bak when it changes.
install_extlinux_overlay() {
	local new rc=0 def fdt
	if [ ! -f "${EXTLINUX}" ]; then
		echo "  WARNING: no ${EXTLINUX}; add \"OVERLAYS ${DTBO}\" to the boot entry by hand."
		return 0
	fi
	[ -f "${DTBO}" ] || echo "  WARNING: ${DTBO} is missing; the package should have installed it."
	def="$(awk '$1 == "DEFAULT" { print $2; exit }' "${EXTLINUX}")"
	fdt="$(kernel_dtb)"
	new="$(mktemp)"
	extlinux_with_overlay "${fdt}" > "${new}" || rc=$?
	case "${rc}" in
	0)
		[ -s "${new}" ] || { rm -f "${new}"; die "editing ${EXTLINUX} gave an empty file; left it as is."; }
		echo "  ${EXTLINUX}: entry '${def}' updated (old one kept as ${EXTLINUX}.bak):"
		# diff exits 1 when the files differ; that is the expected case here.
		diff "${EXTLINUX}" "${new}" | sed -n 's/^> /    + /p; s/^< /    - /p' || true
		sudo cp -a "${EXTLINUX}" "${EXTLINUX}.bak"
		sudo tee "${EXTLINUX}" < "${new}" >/dev/null
		;;
	2)
		echo "  ${EXTLINUX}: entry '${def}' already applies the overlay"
		;;
	*)
		echo "  WARNING: ${EXTLINUX} has no DEFAULT entry to edit; add \"OVERLAYS ${DTBO}\" to the boot entry by hand."
		;;
	esac
	if ! awk -v def="${def}" '$1 == "LABEL" { l = $2 } $1 == "FDT" && l == def { f = 1 } END { exit !f }' "${EXTLINUX}"; then
		echo "  WARNING: entry '${def}' has no FDT line and /boot/dtb does not hold exactly one kernel DTB;"
		echo "           UEFI ignores OVERLAYS without FDT. Add \"FDT /boot/dtb/<board>.dtb\" by hand."
	fi
	rm -f "${new}"
}

# The package's Maintainer, "Name <email>", from the first of:
#   $MAINTAINER, the answer saved in $MAINTAINER_FILE,
#   git's user.name and user.email, or a question on the terminal (the answer
#   is saved for the next run).
# Run before the build, so that a missing one does not stop the run after it.
MAINTAINER_FILE="${XDG_CONFIG_HOME:-${HOME}/.config}/cndcam/maintainer"

resolve_maintainer() {
	local name email from
	if [ -n "${MAINTAINER:-}" ]; then
		from="MAINTAINER"
	elif [ -s "${MAINTAINER_FILE}" ]; then
		MAINTAINER="$(head -n1 "${MAINTAINER_FILE}")"
		from="${MAINTAINER_FILE}; delete it to be asked again"
	else
		name="$(git -C "${JETSON_DIR}" config user.name || true)"
		email="$(git -C "${JETSON_DIR}" config user.email || true)"
		if [ -n "${name}" ] && [ -n "${email}" ]; then
			from="git config"
		else
			[ -t 0 ] || die "set MAINTAINER=\"Name <email>\" (git has no user.name/user.email)."
			echo "Package Maintainer (git has no user.name/user.email):"
			while [ -z "${name}" ]; do read -r -p "  Name:  " name; done
			while [[ "${email}" != *@* ]]; do read -r -p "  Email: " email; done
			mkdir -p "$(dirname "${MAINTAINER_FILE}")"
			echo "${name} <${email}>" > "${MAINTAINER_FILE}"
			from="saved to ${MAINTAINER_FILE}"
		fi
		MAINTAINER="${name} <${email}>"
	fi
	export MAINTAINER
	echo "Maintainer: ${MAINTAINER} (${from})"
}

# Package out/ into a .deb and install it on this Jetson, with the EEPROM
# udev rule and the boot overlay, then reboot if asked.
jetson_install() {
	local log deb
	echo "Install: package and install on this Jetson"
	log="$(mktemp)"
	(cd "${JETSON_DIR}" && ./package.sh) | tee "${log}"
	deb="$(sed -n 's|^  \(out/[^ ]*\.deb\) (.*|\1|p' "${log}" | tail -1)"
	rm -f "${log}"
	[ -n "${deb}" ] && [ -f "${JETSON_DIR}/${deb}" ] || die "package.sh did not report the .deb it made."
	sudo dpkg -i "${JETSON_DIR}/${deb}"
	install_eeprom_rule
	install_extlinux_overlay
	if [ "${REBOOT}" -eq 1 ]; then
		echo "  Rebooting..."
		sudo systemctl reboot
	else
		echo "  Reboot to apply, or add --reboot."
	fi
}

build_platform() {
	local platform="$1"; shift

	case "${platform}" in
	jetson)
		[ "$(uname -m)" = aarch64 ] || die "jetson builds run on the Jetson itself."
		need_script "${JETSON_DIR}" build_camera.sh
		[ "${DO_INSTALL}" -eq 0 ] || resolve_maintainer
		(cd "${JETSON_DIR}" && ./build_camera.sh "$@")
		[ "${DO_INSTALL}" -eq 0 ] || jetson_install
		;;
	*)
		die "unknown platform: ${platform} (have: ${PLATFORMS[*]})"
		;;
	esac
}

PLATFORM=
DO_INSTALL=0
REBOOT=0
PASS=()
while [ $# -gt 0 ]; do
	case "$1" in
		--install)   DO_INSTALL=1 ;;
		--reboot)    REBOOT=1 ;;
		--jetpack)
			case "${2:-}" in
				6|7) PASS+=(--jetpack "$2"); shift ;;
				*) die "--jetpack requires 6 or 7." ;;
			esac
			;;
		--board)
			case "${2:-}" in
				ES|CS) PASS+=(--board "$2"); shift ;;
				*) die "--board requires ES or CS." ;;
			esac
			;;
		--list)      printf '%s\n' "${PLATFORMS[@]}"; exit 0 ;;
		-h|--help)   usage; exit 0 ;;
		--)          shift; PASS+=("$@"); break ;;
		-*)          die "unknown option: $1 (see --help)" ;;
		*)           [ -z "${PLATFORM}" ] || die "one platform at a time (got ${PLATFORM} and $1)"
		             PLATFORM="$1" ;;
	esac
	shift
done

[ -n "${PLATFORM}" ] || { usage >&2; exit 1; }
[ "${REBOOT}" -eq 0 ] || [ "${DO_INSTALL}" -eq 1 ] || die "--reboot needs --install."

PLATFORM="${PLATFORM,,}"
echo "Platform: ${PLATFORM}"
build_platform "${PLATFORM}" "${PASS[@]}"
