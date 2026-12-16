set -eu
( cd ../../run
tar -czf ../docs/m4_deskew/archive/receipts.tar.gz serial.log build.log times.log {east,west}/{gyro,identity.csv} {smoke,full}/*/{receipt,states} {smoke,full}/*.{time,log} smoke/*/{frames.csv,desk.csv} full/*/stats )
