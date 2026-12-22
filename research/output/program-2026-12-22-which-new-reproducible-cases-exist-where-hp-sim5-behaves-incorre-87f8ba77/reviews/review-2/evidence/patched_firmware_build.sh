R=/home/torbjorn/repos/hp-sim5; W=/tmp/scratch; G=$R/RRF/build/generated_sources/src
set -e
sed 's/GetStackPointer()/__builtin_frame_address(0)/' $G/GCodes/GCodeBuffer/ExpressionParser.cpp > /tmp/scratch/ExpressionParser.cpp
sed 's/GetStackPointer()/__builtin_frame_address(0)/' $G/ObjectModel/ObjectModel.cpp > /tmp/scratch/ObjectModel.cpp
sed 's/OUTPUT_BUFFER_COUNT/4000/g' $G/Platform/OutputMemory.cpp > /tmp/scratch/OutputMemory.cpp
sed 's/kMaxMemoryBufferSize = 10000/kMaxMemoryBufferSize = 1000000/' $R/RRF/host/can/CanCapture.cpp > /tmp/scratch/CanCapture.cpp
cd $R/RRF/build
FL="-DDUET3=1 -DRRF_HOST_BUILD=1 -DRTOS=1 -DSAME70=1 -DSRC_MOVEMENT_STEPTIMER_H_=1 -DUSE_SBC=0 -I$G -O2 -g1 -DNDEBUG -std=gnu++20 -fno-omit-frame-pointer -w"
c++ $FL -iquote $G/Platform -c /tmp/scratch/OutputMemory.cpp -o $W/OutputMemory.o
c++ $FL -iquote $R/RRF/host/can -c /tmp/scratch/CanCapture.cpp -o $W/CanCapture.o
c++ $FL -iquote $G/GCodes/GCodeBuffer -c /tmp/scratch/ExpressionParser.cpp -o $W/ExpressionParser.o
c++ $FL -iquote $G/ObjectModel -c /tmp/scratch/ObjectModel.cpp -o $W/ObjectModel.o
L="$(sed 's/-Wl,--dependency-file=[^ ]*//; s/ -o rrf_simulator.*//' CMakeFiles/rrf_simulator.dir/link.txt)"
E="$(echo "$L" | sed "s#[^ ]*/ExpressionParser.cpp.o#/tmp/scratch/ExpressionParser.o#; s#[^ ]*/ObjectModel.cpp.o#$W/ObjectModel.o#")"
$E -o /tmp/scratch/rrf_expr
B="$(echo "$L" | sed "s#[^ ]*/OutputMemory.cpp.o#/tmp/scratch/OutputMemory.o#")"
$B -o /tmp/scratch/rrf_buf
C="$(echo "$B" | sed "s#[^ ]*/CanCapture.cpp.o#/tmp/scratch/CanCapture.o#")"
$C -o /tmp/scratch/rrf_bufcap
echo built
