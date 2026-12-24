#!/bin/sh
# Host test for the Wireless Configurator link (needs only g++).
set -e
cd "$(dirname "$0")"
g++ -std=gnu++11 -Wall -Istub -I../../src link_test.cpp ../../src/configurator_link.cpp -o /tmp/cfglink_test
/tmp/cfglink_test
