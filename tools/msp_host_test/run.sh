#!/bin/sh
# Host test for the MSP parser and FC board name (needs only g++).
set -e
cd "$(dirname "$0")"
g++ -std=gnu++11 -Wall -fsanitize=address,undefined -I../cfglink_host_test/stub -I../../src msp_test.cpp ../../src/msp_protocol.cpp ../../src/fc_status.cpp -o /tmp/msp_test
/tmp/msp_test
