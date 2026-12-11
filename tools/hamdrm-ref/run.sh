#!/bin/bash
# Makes tests/hfdig/data/hamdrm/*.wav with QSSTV's own transmitter (Linux; needs Qt5Core, fftw3). Run from a copy of this folder:
# it downloads the QSSTV source, checks it, builds ./gen and leaves the files in ./out.
set -euxo pipefail
curl -fsSLo q.tar.xz http://deb.debian.org/debian/pool/main/q/qsstv/qsstv_9.5.8.orig.tar.xz
echo "125d5032fd470ddfa2b76b2c8b3da6ca25eeddf02282f1f6378379c7a8d777e5  q.tar.xz" | sha256sum -c
mkdir src && tar xf q.tar.xz -C src
Q=$(echo src/*)
C=$Q/drmtx/common
FILES="$(find $C -name '*.cpp' ! -name csoundout.cpp) $Q/drmtx/drmtransmitter.cpp $Q/utils/reedsolomoncoder.cpp $Q/utils/rs.cpp main.cpp"
g++ -std=gnu++14 -O1 -fPIC -fpermissive -w -Istub -I$Q -I$C -I$Q/drmtx -I$Q/utils -I$C/util -I$C/mlc -I$C/datadecoding $(pkg-config --cflags Qt5Core fftw3) $FILES $(pkg-config --libs Qt5Core fftw3) -o gen
mkdir out && cd out
#           name mode occ qam prot il rs bytes frames
../gen a23q4n_s  0 0 0 1 1 0 400 18
../gen a25q64h_s 0 1 2 0 1 0 700 18
../gen b23q16h_l 1 0 1 0 0 0 400 24
../gen b25q64n_s 1 1 2 1 1 0 700 18
../gen e23q4h_l  2 0 0 0 0 0 150 28
../gen e25q16n_s 2 1 1 1 1 0 250 18
../gen b25q16n_rs 1 1 1 1 1 1 600 22
ls -l
