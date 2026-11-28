#!/bin/sh
# /cgi-bin/ws03/set.cgi?k=<key>&v=<value>[&save=1]   (value validation is done again by ws03ctl)
# Always changes state: POST + the csrf token from token.cgi, else 405/403 (see cgi.sh).
. ${WS03_LIB:-/usr/lib/ws03}/cgi.sh
require_post
param k; k=$P; param v; v=$P; param save; s=$P
[ -n "$k" ] && [ -n "$v" ] || fail "k and v required"
if [ "$s" = 1 ]; then run_json /usr/bin/ws03ctl set "$k" "$v" --save; fi
run_json /usr/bin/ws03ctl set "$k" "$v"
