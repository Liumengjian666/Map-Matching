set -eu
(cd ../../run
tar -czf ../docs/m4_balance/archive/receipts.tar.gz build.log serial.log score.log {smoke,full}/*/{receipt,states} {smoke,full}/*.{time,log} smoke/*/{frames.csv,budget.csv} full/*/stats)
