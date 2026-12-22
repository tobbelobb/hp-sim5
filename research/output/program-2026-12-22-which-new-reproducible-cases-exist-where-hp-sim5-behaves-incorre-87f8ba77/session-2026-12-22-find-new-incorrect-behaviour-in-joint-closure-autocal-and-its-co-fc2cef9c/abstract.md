# New incorrect behaviour in joint-closure Autocal and its application path

Two new defects are in applying results: a replay with the wrong `--machine-type` writes another machine's anchors, and "saved" anchors are not loaded after a restart with every shipped RRF config. The estimator itself produced no wrong accepted fit in these tests. See the [report](report.md).
