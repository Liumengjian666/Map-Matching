set -euo pipefail
b=../../run/build
cp ~/m4_corridor_ws/run/build/mix.o "$b/old.o"
sed -n '/mix.o$/s@build/mix.o@build/old.o@p' ../m4_corridor/BUILD.sha256|sha256sum -c -
objcopy --redefine-sym _Z6align8PKfiiS0_Pf=_Z8alignRefPKfiiS0_Pf --redefine-sym _Z6build8PKfiibPKc=_Z8buildRefPKfiibPKc --redefine-sym _Z6check8v=_Z8checkRefv "$b/old.o" "$b/ref.o"
g++ -std=c++17 -fopenmp -I"$b" test.cpp "$b/mix.o" "$b/ref.o" -o "$b/test"
"$b/test"
"$b/test" on
cat ../../run/unit/step.csv
awk -F, 'NR==2{if($2!=1||$4>=$3)exit 1}NR==3{if($2||$5)exit 1}END{if(NR!=3)exit 1}' ../../run/unit/step.csv
