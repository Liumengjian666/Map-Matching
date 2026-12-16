set -eu
b=../../run
mkdir -p "$b/build"
for f in causal causal.cpp driver.o mix.o compile link; do ln -s "$HOME/m4_deskew_ws/run/build/$f" "$b/build/$f"; done
sha256sum -c ../m4_deskew/BUILD.sha256
sed "s/'14-28','14-38',2390/'14-38','14-28',2744/;s/'14-44','14-34',1770/'14-34','14-44',1627/" ../m4_rt/prepare_rt.py >"$b/prepare_rt.py"
sed "s|^base=.*|base=Path('../../run').resolve()|" ../m4_deskew/times.py >"$b/times.py"
sed -e "/^sys.path.insert/d" -e "/^old=/d" -e "/ if not (root.t).exists/d" -e '/   orig=pd.read_csv/d' -e '/x.points,orig.points/d' -e '/==.*old.*states/d' ../m4_deskew/execute.py >"$b/execute.py"
cp ../m4_rt/{launch,evaluate_rt,evidence}.py "$b/"
OPENBLAS_NUM_THREADS=1 python3 -Bu "$b/prepare_rt.py" inputs
