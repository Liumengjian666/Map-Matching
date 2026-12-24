set -eu
mkdir -p archive
for mode in smoke full;do
 for k in east west;do
  d=../../run/$mode/$k
  dest=archive/$mode/$k
  mkdir -p "$dest"
  grep -q 'Exit status: 0' "$d.time"
  cp "$d.time" "$d.log" "archive/$mode/"
  cp "$d/fixes.csv" "$dest/"
  gzip -nc "$d/frames.csv" >"$dest/frames.csv.gz"
  gzip -dc "$dest/frames.csv.gz"|cmp - "$d/frames.csv"
 done
done
