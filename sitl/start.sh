#!/bin/sh
# Start 4S (tcp:5760) and 6S (tcp:5770) SITL instances side by side. Stop: ./stop.sh
cd "$(dirname "$0")"
D=$PWD; AP=${ARDUPILOT:-$D/ardupilot}; BIN=$AP/build/sitl/bin/arducopter; DP=$AP/Tools/autotest/default_params
HOME_LOC=-35.363261,149.165230,584,353   # ArduPilot default test field
for s in 4s 6s; do
  i=0; [ $s = 6s ] && i=1
  mkdir -p run$s && cp models/$s.json run$s/model.json
  # viewer output on UDP (never blocks the sim; TCP to a slow reader froze SITL): 4S 14060, 6S 14160
  (cd run$s && exec $BIN -w --model octa-quad:model.json --speedup 1 -I$i --home $HOME_LOC --serial1 udpclient:127.0.0.1:14${i}60 \
     --defaults $DP/copter.parm,$DP/copter-octaquad.parm,$D/params/common.parm,$D/params/$s.parm > sitl.log 2>&1) &
done
echo "4S -> tcp:127.0.0.1:5760 (viewer udp 14060)   6S -> tcp:127.0.0.1:5770 (viewer udp 14160)"; wait
