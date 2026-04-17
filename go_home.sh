#!/bin/bash

cd ./src/openarm_can/setup
./set_zero.sh can0 -all
./set_zero.sh can1 -all

cd ../python/examples
python3 ./gohome_calibration.py

cd ../../setup
./set_zero.sh can0 -all
./set_zero.sh can1 -all
