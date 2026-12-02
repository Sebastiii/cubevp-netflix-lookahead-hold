#!/system/bin/sh
# usage: nf-sampler.sh <seconds>  -> /data/local/tmp/nf-trace.txt ; also arms vtrace
P=/sys/module/cubevp/parameters
O=/data/local/tmp/nf-trace.txt
N=$(( ${1:-120} * 10 ))
echo -1 > $P/vtrace; echo 8192 > $P/vtrace
echo "t vf_secure vd2feed vd2la vd2_top vd2_total vd2_reads vd2_size vd3_bar_top vd3_bar_bottom vd3_bar_rows vd3_bar_seq feed_published feed_resets helper_hides tagged_hits tagged_misses hold_used" > $O
i=0
while [ $i -lt $N ]; do
  l="$(date +%s.%N | cut -c1-14)"
  for p in vf_secure vd2feed vd2la vd2_top vd2_total vd2_reads vd2_size vd3_bar_top vd3_bar_bottom vd3_bar_rows vd3_bar_seq feed_published feed_resets helper_hides tagged_hits tagged_misses hold_used; do
    read v < $P/$p; l="$l $v"
  done
  echo "$l" >> $O
  sleep 0.1
  i=$((i+1))
done
cp /sys/kernel/debug/cubevp/vtrace /data/local/tmp/nf-vtrace.bin
echo done >> $O
