set -euo pipefail
b=../../run/build
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -I"$b" test.cpp "$b/ref.o" -o "$b/unit"
"$b/unit"
"$b/unit" on
