#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
runner=$1
out=$2
group=$3
replay() {
  local arm=$1 shift=$2 region=$3
  "$here/replay.sh" "$runner" "$out/$region/$arm/$shift" "$region" "$arm" "$shift"
}
case "$group" in
 baseline)
   for arm in A B C6 D0; do for shift in 0 1.9 -1.9; do replay "$arm" "$shift" development; done; done;;
 trigger)
   for arm in E0 C1 C2; do for shift in 0 1.9 -1.9; do replay "$arm" "$shift" development; done; done;;
 profiles)
   for arm in E4 E5; do for shift in 0 1.9 -1.9; do replay "$arm" "$shift" development; done; done;;
 screen)
   for arm in B1 B2; do for shift in 0 1.9 -1.9; do replay "$arm" "$shift" development; done; done
   for arm in A E0 B1 B2 C2; do replay "$arm" 0 normal; done
   for arm in E0 B2; do
     T10_AUDIT=1 "$here/replay.sh" "$runner" "$out/audit_development/$arm/1.9" development "$arm" 1.9
     T10_AUDIT=1 "$here/replay.sh" "$runner" "$out/audit_normal/$arm/0" normal "$arm" 0
   done;;
 *) exit 2;;
esac
