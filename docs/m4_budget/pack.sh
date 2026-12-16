set -eu
(cd ../../run
tar -czf ../docs/m4_budget/archive/receipts.tar.gz build.log serial.log resume.log score.log {smoke,full}/*/{receipt,states} {smoke,full}/*.{time,log} smoke/*/{frames.csv,budget.csv} full/*/stats)
