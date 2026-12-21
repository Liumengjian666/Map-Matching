source config.sh
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
cp ~/m4_deskew_ws/run/build/{bridge.h,driver.o,causal.cpp,motion.hpp,compile,link} "$b/"
grep -vE 'causal$|mix.o$' ~/m4_deskew_ws/docs/m4_deskew/BUILD.sha256|sha256sum -c -
grep -E 'ls_optimizer.cpp|libbievr_lio.so' ~/m4_tangent_ws/docs/m4_tangent/BUILD.sha256|sha256sum -c -
sed '1i int outer_iterations=0;
 /if (!stepLm/i\    ++outer_iterations;
' ~/shield1_mechanism_ws/run/BIEVR/BIEVR/src/ls_optimizer.cpp > "$b/ls.cpp"
g++ -I"$b" adapter.cpp "${opts[@]}" -c -o "$b/mix.o"
g++ "$b/ls.cpp" "${opts[@]}" -c -o "$b/ls.o"
sed -i 's@-lcrypto@-lcrypto "$out/ls.o" -L/home/jian/shield1_mechanism_ws/run/install/lib -Wl,-rpath,/home/jian/shield1_mechanism_ws/run/install/lib -Wl,-rpath,/home/jian/m3_r2_ws/run/ceres_install/lib -Wl,-rpath-link,/home/jian/m3_r2_ws/run/ceres_install/lib -lbievr_lio -ltbb -lglog@' "$b/link"
bash "$b/link" "$b"
