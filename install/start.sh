#! /bin/sh

/root/stop.sh

cat /root/sdr_transceiver_hpsdr_122_88.bit > /dev/xdevcfg

/root/sdr-transceiver-hpsdr 1 2 2 2 1 2 & 
