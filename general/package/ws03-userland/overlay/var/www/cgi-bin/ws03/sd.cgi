#!/bin/sh
# /cgi-bin/ws03/sd.cgi?op=snap|stop|status | start[&mode=snap|rtsp][&iv=2..3600]
# snap/start/stop change the SD card: POST + the csrf token from token.cgi, else 405/403 (see
# cgi.sh). status stays GET.
. ${WS03_LIB:-/usr/lib/ws03}/cgi.sh
R=/usr/bin/ws03-sdrec
param op; case "$P" in
snap) require_post; run_json $R snap ;;
stop) require_post; run_json $R stop ;;
status) json_hdr; exec $R status ;;
start)
	require_post
	param mode; m=$P; param iv; iv=$P
	[ -n "$m" ] || m=snap
	[ -n "$iv" ] || iv=10
	case "$m" in snap|rtsp) ;; *) fail "mode must be snap|rtsp" ;; esac
	isint "$iv" 2 3600 || fail "iv must be 2..3600"
	run_json $R start "$m" "$iv" ;;
*) fail "unknown op" ;;
esac
