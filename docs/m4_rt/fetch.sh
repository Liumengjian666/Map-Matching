set -eu
b=../../run
python3 -Bu inventory.py
for t in 14-28 14-38 14-44 14-34; do
 step=1
 if [[ "$t" == 14-28 || "$t" == 14-44 ]];then step=10;fi
 awk -v t="$t" -v step=$step '(NR-1)%step==0{print t "\t" $0}' "$b/$t/objects.tsv"
done >"$b/objects.tsv"
test "$(wc -l <"$b/objects.tsv")" = 4598
python3 -Bu ~/m8_full_ws/docs/m8_full/fetch_ranges.py "$b" --workers 32
