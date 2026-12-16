set -eu
python3 -B evidence.py
( cd ../../run
 sha256sum */map.pcd */scans.tsv */anchor.tsv */imu.tsv */*.pcd |sort -u > inputs.sha256
 tar -czf ../docs/m4_rt/archive/receipts.tar.gz objects.tsv inputs.sha256 progress.log east/{contract.json,integrity.csv,map_receipt.json,anchor.tsv} west/{contract.json,integrity.csv,map_receipt.json,anchor.tsv} {smoke,full}/*/{receipt,states} {smoke,full}/*.{time,log} smoke/*/frames.csv full/*/stats )
