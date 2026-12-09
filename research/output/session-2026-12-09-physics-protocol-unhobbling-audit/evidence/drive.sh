#!/usr/bin/env bash
cd /home/torbjorn/unhobble-audit
xargs -P 2 -L 1 ./run_one.sh < queue.txt >> driver.log 2>&1
echo ALLDONE >> driver.log
