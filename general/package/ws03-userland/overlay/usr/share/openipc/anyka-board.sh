# Yoton WS03: what OpenIPC's load_anyka (anyka-osdrv-ak3918av130) does not know.
# Sourced by load_anyka; defines board_sensor and board_modules.
#
# The WS03's sensor is a SmartSens SC4336 (ipcinfo says "sc4336"; chip id
# 0xdc42 at I2C 0x30). OpenIPC ships no driver for it. This image does not
# ship one either: a module is looked for in /local_only, where a test image
# or an owner puts it (nothing there is part of this image). Order of choice:
#   1. sensor_sc4336.ko  the GPL-2.0 module of this project (src/ws03_sensor)
#   2. sensor_sc3b2aq.ko the camera's own module, a local test file only
# With neither, board_sensor fails and load_anyka stops before the video
# modules, as it does for any unknown sensor.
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
	log_vendor "ws03: loaded $n from $LOCAL_ONLY"
}

board_sensor() {
	case "$1" in
		sc4336|sc3b2aq)
			if [ -f "$LOCAL_ONLY/sensor_sc4336.ko" ]; then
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
