set -eo pipefail
b=../../run/build
mkdir -p "$b"
g++ -std=c++17 -O3 -I/usr/include/eigen3 bind.cpp -o "$b/bind"
export OPENBLAS_NUM_THREADS=1
for k in east west;do
 x=$HOME/m3_tangent_rt_ws/run/$k.bin
 if test "$k" = east;then hash=f071350d978ff216e3df927ad1dd7b78a0cfa69b5b8912e9b03b25b6ad0cd219;n=12922640;else hash=fbd47f9c6bb1fdaca43b4e80ce327a0ded8b9842e8eb169d9b192d776a7a0f08;n=8992807;fi
 echo "$hash  $x"|sha256sum -c -
 python3 -B raw.py "$k"|"$b/bind" "$x" "../../run/$k.cells" "$n"
 sha256sum "../../run/$k.cells"
done
