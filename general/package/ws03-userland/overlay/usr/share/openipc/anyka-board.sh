# Yoton WS03: what OpenIPC's load_anyka (anyka-osdrv-ak3918av130) does not know.
# Sourced by load_anyka; defines board_ak_isp, board_sensor and board_modules.
#
# The WS03's sensor is a SmartSens SC4336 (ipcinfo says "sc4336"; chip id
# 0xdc42 at I2C 0x30). OpenIPC ships no driver for it. This image carries the
# project's GPL-2.0 module in /lib/modules/<kver>/anyka, next to the package
# modules; /local_only is only a fallback. Order of choice:
#   1. $PKG/sensor_sc4336.ko       the GPL-2.0 module of this project
#   2. $LOCAL_ONLY/sensor_sc4336.ko  a test copy dropped there by hand
#   3. $LOCAL_ONLY/sensor_sc3b2aq.ko the camera's own module, local test only
# With none, board_sensor fails and load_anyka stops before the video modules,
# as it does for any unknown sensor.
PKG=/lib/modules/$(uname -r)/anyka
LOCAL_ONLY=/local_only

board_load_file() {
	f=$1
	shift
	n=$(basename "$f" .ko)
	grep -q "^$n " /proc/modules && return 0
	insmod "$f" "$@" || {
		log_vendor "insmod $f failed"
		return 1
	}
	log_vendor "ws03: loaded $n from $(dirname "$f")"
}

# ak_isp 1.0.16 stores the sensor's line count at subdev probe; the block the
# streamer sends at run time runs 1296 lines, so the frame length monitor is
# off whenever the GPL module is the one that will load (camera-proven order,
# sensor_s7). The factory module keeps its exact old ak_isp line.
board_ak_isp() {
	if [ -f "$PKG/sensor_sc4336.ko" ] || [ -f "$LOCAL_ONLY/sensor_sc4336.ko" ]; then
		load ak_isp mipi0_frame_length_monitor=0
	else
		load ak_isp
	fi
}

board_sensor() {
	case "$1" in
		sc4336|sc3b2aq)
			if [ -f "$PKG/sensor_sc4336.ko" ]; then
				board_load_file "$PKG/sensor_sc4336.ko" check_id=1
			elif [ -f "$LOCAL_ONLY/sensor_sc4336.ko" ]; then
				board_load_file "$LOCAL_ONLY/sensor_sc4336.ko" check_id=1
			elif [ -f "$LOCAL_ONLY/sensor_sc3b2aq.ko" ]; then
				board_load_file "$LOCAL_ONLY/sensor_sc3b2aq.ko" \
					check_id=1 SENSOR_I2C_ADDR=0x30 MAX_FPS=30 IS_3MP=1
			else
				return 1
			fi
			;;
		*)
			return 1
			;;
	esac
}

# SAR-ADC and PWM character device modules: no open module exists for
# either (PLACEHOLDERS.md), so only a local test file is loaded.
board_modules() {
	[ -f "$LOCAL_ONLY/ak_saradc.ko" ] && board_load_file "$LOCAL_ONLY/ak_saradc.ko"
	[ -f "$LOCAL_ONLY/ak_pwm_char.ko" ] && board_load_file "$LOCAL_ONLY/ak_pwm_char.ko"
	return 0
}
