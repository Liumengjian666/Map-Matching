set -euo pipefail
b=../../run/build
cp ~/m4_corridor_ws/run/build/mix.o "$b/old.o"
sed -n '/mix.o$/s@build/mix.o@build/old.o@p' /home/jian/m4_corridor_ws/docs/m4_corridor/BUILD.sha256|sha256sum -c -
objcopy --redefine-sym _Z6align8PKfiiS0_Pf=_Z8alignRefPKfiiS0_Pf --redefine-sym _Z6build8PKfiibPKc=_Z8buildRefPKfiibPKc --redefine-sym _Z6check8v=_Z8checkRefv "$b/old.o" "$b/ref.o"
g++ -O2 -I/usr/include/eigen3 -std=c++17 -fopenmp -I"$b" test.cpp "$b/ref.o" -o "$b/test"
"$b/test"
"$b/test" on
