# client goes away while a G-code is running, then an ordinary command arrives
cd /tmp/rev2-scratch; B=${1:-/home/torbjorn/repos/hp-sim5/RRF/build/rrf_simulator}; PORT=$((18720 + RANDOM % 200))
bash serve.sh $B $PORT config_hp4.g cold >srv.log 2>&1 & S=$!; sleep 1.5
c(){ curl -s -H 'Content-Type: text/plain' "$@" http://127.0.0.1:$PORT/machine/code -o /dev/null -w "curl=%{exitcode} http=%{http_code}\n"; }
c -d 'G92 X0 Y0 Z0'; echo abort; c --max-time $2 -d "$3"; sleep 1; echo next; c -d 'M115'; c -d 'G1 X10 F6000'
kill -0 $S 2>/dev/null && echo alive || echo "server dead"; pkill -P $S; kill $S 2>/dev/null; wait $S; echo exit $?
