set -euo pipefail
b=../../run/build
mkdir -p ../../run/unit
g++ -O3 -fopenmp -std=c++17 -I/usr/include/eigen3 -I"$b" test.cpp "$b/guide.o" -o "$b/unit"
"$b/unit" |tee TEST.txt
